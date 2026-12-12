#!/usr/bin/env python3
"""Voice adapter (stage 14, Pi side, docs/voice-api.md): the HTTP API the Waveshare ESP32-S3 voice remote calls.

    ~/venvs/robot/bin/python pi/voice_adapter.py            # 0.0.0.0:8080, tmux session "car", ~/robot_state

A task becomes a line typed into the robot's strategist Claude Code session, a tmux session named `car` that is
separate from any development session: "[voice run=<id>] <text>". The strategist closes each run with the MCP
tool complete_run(run_id, status, output), which posts to /v1/runs/<id>/complete here. POST /stop sends STOP to
robotd at once through its control socket, marks active runs interrupted and interrupts the strategist's turn.

Every endpoint needs the shared bearer token (~/robot_state/voice_token, made on first start, mode 0600, never
committed). Request bodies are JSON with a known Content-Length, 64 KB at most (POST /stop is exempt: it takes no
body, and a stop is never refused for a missing header). Run IDs are 1 to 128 letters,
digits, _ and -. Runs are kept in ~/robot_state/voice_runs.json (the newest RUNS_KEEP), so a restart loses none.

Status labels (2026-12-01): a run carries activity ({actor, label} while running) and result ({label, reason} once
final) for the remote's screen, from robot/runlabels.py's tables. The MCP server posts each activity tool's start and
end to POST /v1/activity; robotd's op activity gives find_ball's phase and a mid-run latch. The remote polls
GET /v1/runs/<id> once a second: a poll is logged only when what it shows changes, there is no rate limit, the lock is
held only to copy the run, and robotd is asked at most once per ROBOTD_POLL_S, outside the lock.
"""

import argparse
import asyncio
import hashlib
import hmac
import json
import os
import re
import secrets
import subprocess
import sys
import threading
import time
from datetime import datetime
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import uvicorn  # noqa: E402
from fastapi import FastAPI, Request  # noqa: E402
from fastapi.responses import JSONResponse  # noqa: E402

from robot import runlabels  # noqa: E402
from robot.control import SOCKET_NAME, Client  # noqa: E402
from robot.worldmap import STATE_DIR, write_atomic  # noqa: E402

RUN_ID_RE = re.compile(r"^[A-Za-z0-9_-]{1,128}$")
BODY_MAX = 65536
INPUT_MAX = 4000
OUTPUT_MAX = 4000
RUNS_KEEP = 500
RUN_TIMEOUT_S = 600             # a run nobody completed within this fails with TIMEOUT_ERROR
TIMEOUT_ERROR = "Timed out after 10 minutes"
TOKEN_FILE = "voice_token"
RUNS_FILE = "voice_runs.json"
ENTER_DELAY_S = 0.3             # between typing the line and Enter, so the TUI takes it as one message
CONTROL_CHARS = re.compile(r"[\x00-\x1f\x7f]+")
ROBOTD_POLL_S = 0.5             # robotd's op activity is asked at most this often for the status labels
ROBOTD_POLL_TIMEOUT_S = 0.5     # and never waited on longer: a poll answers with the last reading instead
FINISHED_KEEP = 50              # finished activity tools kept per run (for its result label)
OUTCOME_KEYS = {"ok": bool, "error": str, "why": str, "kind": str, "arrived": bool, "complete": bool}
# GET /v1/runs/{id} reason (demo2, 2026-10-25): why a run's movement ended, for the remote's eyes. From the
# planner/1 records the MCP server wrote into the robotd run's planner.jsonl during the run (t_wall at or after the
# run's start): the outcome of the last tool call that moved the car. null for a run that did not move.
# why (2026-10-27): the raw cause next to it (off_path, obstacle, blocked, tier0, tag_lost, ...), since reason folds
# several causes together for the remote (obstacle and blocked are tier0). The remote reads only reason.
UNREADABLE = "unreadable_result"  # why, with reason null, for an accepted move whose result could not be read (2026-12-02)
REASONS = ("arrived", "tier0", "stall", "tag_lost", "stopped", "timeout", "no_target", "error")
MOVES = ("go_home", "go_to_landmark", "follow_path", "turn", "arc", "drive")
WHY_REASON = {"arrived": "arrived", "too_close": "arrived", "tier0": "tier0", "obstacle": "tier0", "blocked": "tier0",
              "stall": "stall", "tag_lost": "tag_lost", "stopped": "stopped", "timeout": "timeout",
              "esp32_timeout": "timeout"}           # anything else (no_face, off_path, latched, link_error, ...): error
KIND_REASON = {"DONE": "arrived", "TIER0": "tier0", "STALL": "stall", "TIMEOUT": "timeout", "CANCELLED": "stopped"}
REFUSAL_REASON = {"no_target_in_view": "no_target", "not_safe_to_move": "error", "motion_latched": "error",
                  "wrong_mode": "error",
                  "link_error": "error", "rejected": "error", "robotd_down": "error", "robotd_timeout": "error"}


def reason_from(records):
    """(reason, why) for a finished run from its planner/1 records (oldest first): reason for the remote, why the raw
    cause (a move's why, a turn / arc / drive EVT kind in lower case, or the refusal's error code). (None, None) when
    nothing moved and nothing was refused; a refusal that moved nothing gives (None, its code). A move whose result
    cannot be read gives (None, UNREADABLE), never "error": nothing says the move failed (the caller logs it)."""
    refused, refused_why, newest_refusal = None, None, None
    for r in reversed(records):
        call = r.get("response", {}).get("tool_call", {})
        if call.get("name") not in MOVES:
            continue
        if not r.get("validation", {}).get("accepted"):
            code = r["validation"].get("reason")
            newest_refusal = newest_refusal or code
            if refused is None and REFUSAL_REASON.get(code):
                refused, refused_why = REFUSAL_REASON[code], code
            continue
        res = move_fields(r.get("result"))
        if res.get("why"):
            return WHY_REASON.get(res["why"], "error"), str(res["why"])
        if res.get("kind"):
            return KIND_REASON.get(res["kind"], "error"), str(res["kind"]).lower()
        return None, UNREADABLE          # neutral: the remote reads null as nothing to report, never as a failure
    return refused, refused_why or newest_refusal


def move_fields(result):
    """why and kind of an accepted move's planner record result: from its structured outcome (the MCP server writes
    it from the whole result, 2026-12-02), else by parsing detail (older records; detail is cut to 2000 characters,
    so a long result does not parse). {} when neither can be read."""
    if not isinstance(result, dict):
        return {}
    out = result.get("outcome")
    if isinstance(out, dict) and (isinstance(out.get("why"), str) or isinstance(out.get("kind"), str)):
        return {k: out[k] for k in ("why", "kind") if isinstance(out.get(k), str)}
    try:
        res = json.loads(result["detail"])
    except (KeyError, TypeError, ValueError):
        return {}
    if not isinstance(res, dict):
        return {}
    return {k: res[k] for k in ("why", "kind") if isinstance(res.get(k), str)}


def now_iso():
    return datetime.now().astimezone().isoformat(timespec="seconds")


def error(status, code, message, headers=None):
    return JSONResponse({"error": {"code": code, "message": message}}, status_code=status, headers=headers)


def load_token(state_dir):
    p = Path(state_dir) / TOKEN_FILE
    if not p.exists():
        p.parent.mkdir(parents=True, exist_ok=True)
        fd = os.open(p, os.O_WRONLY | os.O_CREAT | os.O_EXCL, 0o600)
        with os.fdopen(fd, "w") as f:
            f.write(secrets.token_urlsafe(32) + "\n")
    tok = p.read_text().strip()
    if len(tok) < 16:
        raise SystemExit(f"{p}: token shorter than 16 characters")
    return tok


class Tmux:
    """The strategist's tmux session. socket: a tmux -L server name (tests), or None for the default server."""

    def __init__(self, session, binary="tmux", socket=None):
        self.session, self.binary, self.socket = session, binary, socket

    def _run(self, *args, timeout=5):
        cmd = [self.binary] + (["-L", self.socket] if self.socket else []) + list(args)
        try:
            return subprocess.run(cmd, capture_output=True, text=True, timeout=timeout)
        except (OSError, subprocess.SubprocessError) as e:
            return subprocess.CompletedProcess(cmd, 127, "", str(e))

    def exists(self):
        return self._run("has-session", "-t", f"={self.session}").returncode == 0

    def send_line(self, text):
        """Type text literally into the session's active pane, then Enter. Returns an error string or None."""
        target = f"={self.session}:"
        r = self._run("send-keys", "-t", target, "-l", "--", text)
        if r.returncode:
            return (r.stderr or r.stdout).strip() or f"tmux exit {r.returncode}"
        time.sleep(ENTER_DELAY_S)
        r = self._run("send-keys", "-t", target, "Enter")
        return ((r.stderr or r.stdout).strip() or f"tmux exit {r.returncode}") if r.returncode else None

    def interrupt(self):
        """Escape: Claude Code stops its current turn."""
        return self._run("send-keys", "-t", f"={self.session}:", "Escape").returncode == 0


class Runs:
    """voice_runs.json: runs and Idempotency-Keys. All changes under one lock, written at once."""

    def __init__(self, path, timeout_s=RUN_TIMEOUT_S):
        self.path = Path(path)
        self.timeout_s = timeout_s
        self.lock = threading.Lock()
        if self.path.exists():
            d = json.loads(self.path.read_text())
            if d.get("schema") != "voice-runs/1":
                raise SystemExit(f"{self.path}: schema {d.get('schema')!r}, this adapter reads 'voice-runs/1'")
            self.d = d
            for run in d["runs"].values():      # older files had a timed_out status; the remote knows only failed
                if run["status"] == "timed_out":
                    run.update(status="failed", error=TIMEOUT_ERROR)
        else:
            self.d = {"schema": "voice-runs/1", "version": 0, "runs": {}, "keys": {}}

    def save(self):
        runs = self.d["runs"]
        if len(runs) > RUNS_KEEP:
            for rid in sorted(runs, key=lambda r: runs[r]["created_t"])[:len(runs) - RUNS_KEEP]:
                del runs[rid]
            live = set(runs)
            self.d["keys"] = {k: v for k, v in self.d["keys"].items() if v["run_id"] in live}
        self.d["version"] += 1
        write_atomic(self.path, self.d)

    def expire(self, run):
        """A running run past the timeout becomes failed, so the remote's final-status list covers it."""
        if run["status"] == "running" and time.time() - run["created_t"] > self.timeout_s:
            run.update(status="failed", error=TIMEOUT_ERROR, updated=now_iso(), reason="timeout", why="run_timeout",
                       act_tool=None, result=runlabels.result_for("failed", run.get("finished", [])))
            return True
        return False

    @staticmethod
    def public(run, robotd=None):
        """The run as the remote sees it. robotd: the newest op activity reading (find_ball's phase), or None."""
        out = {k: run[k] for k in ("run_id", "status", "input", "created", "updated", "output", "error")}
        out["reason"] = run.get("reason")
        out["why"] = run.get("why")
        out["activity"] = None
        out["result"] = None
        if run["status"] == "running":
            beh = robotd or {}
            out["activity"] = runlabels.activity_for(run.get("act_tool"), beh.get("behavior"), beh.get("phase"))
        elif run.get("result"):
            out["result"] = dict(run["result"])
        else:                                   # saved before status labels: from the status alone
            reason = {"interrupted": "user_stop", "failed": "other"}.get(run["status"])
            out["result"] = {"label": runlabels.REASON_LABEL[reason] if reason else runlabels.DONE, "reason": reason}
        return out


def make_app(state_dir, tmux, token, robotd_socket=None, log=None, run_timeout_s=RUN_TIMEOUT_S, robotd_client=None):
    app = FastAPI(title="robot voice adapter", docs_url=None, redoc_url=None, openapi_url=None)
    runs = Runs(Path(state_dir) / RUNS_FILE, run_timeout_s)
    robotd = robotd_client or Client(robotd_socket or Path(state_dir) / SOCKET_NAME, timeout_s=2.0)
    # the label polls get a connection of their own: Client serialises its calls, and /stop must never wait behind one
    robotd_poll = robotd_client or Client(robotd_socket or Path(state_dir) / SOCKET_NAME, timeout_s=ROBOTD_POLL_TIMEOUT_S)
    logf = open(log or Path(state_dir) / "voice_adapter.log", "a", buffering=1)
    live = {"t": 0.0, "value": None, "lock": threading.Lock()}     # robotd's op activity, cached
    shown = {}                                  # run_id -> what its last logged poll showed

    def robotd_activity(fresh=False):
        """robotd's op activity ({behavior, phase, latched}) or None when robotd is down. Cached for ROBOTD_POLL_S;
        while another request is asking, the last reading is returned at once instead of waiting."""
        if not fresh and time.monotonic() - live["t"] < ROBOTD_POLL_S:
            return live["value"]
        if not live["lock"].acquire(blocking=fresh):
            return live["value"]
        try:
            try:
                r = robotd_poll.call("activity", timeout_s=ROBOTD_POLL_TIMEOUT_S)
            except Exception:                   # noqa: BLE001
                r = {"ok": False}
            live["value"] = r["result"] if r.get("ok") else None
            live["t"] = time.monotonic()
            return live["value"]
        finally:
            live["lock"].release()

    def latched_mid_run(run, act):
        """robotd latched motion off since the run started (watchdog, ESP32 reset, serial lost)."""
        return bool(act and act.get("latched")) and not run.get("latched_start")

    def note(**kw):
        logf.write(now_iso() + " " + " ".join(f"{k}={json.dumps(v) if isinstance(v, str) and ' ' in v else v}"
                                              for k, v in kw.items()) + "\n")

    def film(run_id, on):
        """robotd --film saves frames for the whole voice run (from the request to complete_run or stop); a robotd
        without --film answers film false. Never fails the run: robotd may be down or older."""
        try:
            r = robotd.call("film", run_id=run_id, on=bool(on))
        except Exception as e:              # noqa: BLE001
            r = {"ok": False, "error": type(e).__name__}
        if (r.get("result") or {}).get("film"):
            note(event="film", run_id=run_id, on=int(bool(on)))
        return r

    def planner_since(t0):
        """planner/1 records with t_wall >= t0 from the robotd run's planner.jsonl ([] when robotd is down)."""
        st = robotd.call("status")
        if not st.get("ok"):
            return []
        out = []
        try:
            with open(Path(st["result"]["run_dir"]) / "planner.jsonl") as f:
                for line in f:
                    try:
                        r = json.loads(line)
                    except ValueError:
                        continue
                    if r.get("t_wall", 0) >= t0:
                        out.append(r)
        except OSError:
            pass
        return out

    @app.middleware("http")
    async def auth_and_body(request: Request, call_next):
        """Bearer token on every endpoint; JSON bodies with a known Content-Length up to BODY_MAX."""
        h = request.headers.get("authorization", "")
        if not (h.startswith("Bearer ") and hmac.compare_digest(h[7:].strip().encode(), token.encode())):
            note(method=request.method, path=request.url.path, status=401)
            return error(401, "unauthorized", "missing or wrong bearer token", {"WWW-Authenticate": "Bearer"})
        if request.method == "POST" and request.url.path != "/stop":     # a stop is never refused on body rules
            if "chunked" in request.headers.get("transfer-encoding", "").lower():
                return error(411, "length_required", "send the body with a Content-Length, not chunked")
            cl = request.headers.get("content-length")
            if cl is None or not cl.isdigit():
                return error(411, "length_required", "Content-Length is required")
            if int(cl) > BODY_MAX:
                return error(413, "too_large", f"body over {BODY_MAX} bytes")
            if int(cl) and request.headers.get("content-type", "").split(";")[0].strip() != "application/json":
                return error(415, "unsupported_media_type", "Content-Type must be application/json")
        resp = await call_next(request)
        if not (request.method == "GET" and resp.status_code == 200 and request.url.path.startswith("/v1/runs/")):
            note(method=request.method, path=request.url.path, status=resp.status_code)   # polls: get_run logs
        return resp

    async def json_body(request, required=True):
        raw = await request.body()
        if not raw:
            if required:
                raise ValueError("a JSON body is required")
            return {}
        try:
            d = json.loads(raw)
        except ValueError:
            raise ValueError("body is not valid JSON") from None
        if not isinstance(d, dict):
            raise ValueError("body must be a JSON object")
        return d

    def replay(key, digest):
        """Under runs.lock: the response for a repeated Idempotency-Key, or None if the key is new."""
        k = runs.d["keys"].get(key) if key is not None else None
        if k is None:
            return None
        if k["sha256"] != digest:
            return error(409, "idempotency_conflict", "this Idempotency-Key was used with a different input")
        run = runs.d["runs"].get(k["run_id"])
        if run is None:
            return None
        return JSONResponse(Runs.public(run), status_code=202,
                            headers={"Idempotent-Replayed": "true", "Location": f"/v1/runs/{run['run_id']}"})

    @app.get("/v1/models")
    def models():
        if not tmux.exists():
            return error(503, "strategist_down", f"no tmux session named {tmux.session}: start the strategist "
                         "(pi/tools/start_car_session.sh)")
        return {"object": "list", "data": [{"id": tmux.session, "object": "model", "owned_by": "llm-robot-car"}]}

    @app.post("/v1/runs", status_code=202)
    async def create_run(request: Request):
        key = request.headers.get("idempotency-key")
        if key is not None and not RUN_ID_RE.match(key):
            return error(400, "bad_idempotency_key", "Idempotency-Key must be 1 to 128 letters, digits, _ or -")
        try:
            body = await json_body(request)
        except ValueError as e:
            return error(400, "bad_body", str(e))
        text = body.get("input")
        extra = set(body) - {"input"}
        if extra:
            return error(400, "bad_body", f"unknown fields: {sorted(extra)}; send {{\"input\": \"<text>\"}}")
        if not isinstance(text, str):
            return error(400, "bad_body", 'send {"input": "<text>"}')
        text = " ".join(CONTROL_CHARS.sub(" ", text).split())
        if not text:
            return error(400, "bad_body", "input is empty")
        if len(text) > INPUT_MAX:
            return error(400, "bad_body", f"input longer than {INPUT_MAX} characters")
        digest = hashlib.sha256(text.encode()).hexdigest()
        with runs.lock:
            r = replay(key, digest)
        if r is not None:
            return r
        # tmux calls run on worker threads: the event loop must stay free for /stop
        if not await asyncio.to_thread(tmux.exists):
            return error(503, "strategist_down", f"no tmux session named {tmux.session}")
        act = await asyncio.to_thread(robotd_activity, True)
        with runs.lock:
            r = replay(key, digest)                 # the same key may have arrived meanwhile
            if r is not None:
                return r
            rid = "run_" + secrets.token_hex(8)
            t = now_iso()
            run = {"run_id": rid, "status": "running", "input": text, "created": t, "updated": t,
                   "created_t": time.time(), "output": None, "error": None, "idempotency_key": key,
                   "act_tool": None, "finished": [], "latched_start": (act or {}).get("latched"), "result": None}
            runs.d["runs"][rid] = run
            if key is not None:
                runs.d["keys"][key] = {"run_id": rid, "sha256": digest}
            runs.save()
        await asyncio.to_thread(film, rid, True)           # before the strategist sees it: the take starts here
        fail = await asyncio.to_thread(tmux.send_line, f"[voice run={rid}] {text}")
        if fail:
            with runs.lock:
                run.update(status="failed", error=f"could not type into tmux session {tmux.session}: {fail}",
                           updated=now_iso(), result=runlabels.result_for("failed", []))
                runs.save()
            await asyncio.to_thread(film, rid, False)
        note(event="run", run_id=rid, status=run["status"], key=key or "none", input=text)
        if fail:
            return error(503, "send_failed", run["error"])
        return JSONResponse(Runs.public(run), status_code=202, headers={"Location": f"/v1/runs/{rid}"})

    @app.get("/v1/runs/{run_id}")
    def get_run(run_id: str):
        if not RUN_ID_RE.match(run_id):
            return error(400, "bad_run_id", "run IDs are 1 to 128 letters, digits, _ or -")
        with runs.lock:
            run = runs.d["runs"].get(run_id)
            running = run is not None and run["status"] == "running"
        if run is None:
            return error(404, "unknown_run", f"no run {run_id}")
        act = robotd_activity() if running else None        # outside the lock: robotd never holds up a run
        with runs.lock:
            changed = runs.expire(run)
            if run["status"] == "running" and latched_mid_run(run, act):
                run.update(status="interrupted", updated=now_iso(), reason="error", why="latched", act_tool=None,
                           error=f"motion latched off ({act['latched']}): restart robotd",
                           result=runlabels.result_for("interrupted", run.get("finished", []), latched=True))
                changed = True
                note(event="latched", run_id=run_id, latched=act["latched"])
            if changed:
                runs.save()
            out = Runs.public(run, act)
        seen = (out["status"], (out["activity"] or out["result"] or {}).get("label"))
        if shown.get(run_id) != seen:               # one log line per change of what the remote shows, not per poll
            shown[run_id] = seen
            note(method="GET", path=f"/v1/runs/{run_id}", status=200, run_status=out["status"], label=seen[1])
            if len(shown) > RUNS_KEEP:
                shown.pop(next(iter(shown)))
        return out

    @app.post("/v1/activity")
    async def post_activity(request: Request):
        """Called by the MCP server when an activity-table tool starts or ends (robot/runlabels.py), not by the
        remote. Applies to every running run (the remote sends one task at a time). Only a tool name is taken, never
        a label: the label comes from the table."""
        try:
            body = await json_body(request)
        except ValueError as e:
            return error(400, "bad_body", str(e))
        tool, phase, outcome = body.get("tool"), body.get("phase"), body.get("outcome")
        if tool not in runlabels.TOOL_ACTIVITY or phase not in ("start", "end") or set(body) - {"tool", "phase",
                                                                                                 "outcome"}:
            return error(400, "bad_body", 'send {"tool": "<a tool of the activity table>", "phase": "start"|"end", '
                         '"outcome": {...}}')
        if phase == "end":
            if not isinstance(outcome, dict):
                return error(400, "bad_body", "an end needs an outcome object")
            outcome = {k: v for k, v in outcome.items() if k in OUTCOME_KEYS and isinstance(v, OUTCOME_KEYS[k])}
            outcome = {k: v[:64] if isinstance(v, str) else v for k, v in outcome.items()}
            outcome.setdefault("ok", False)
        with runs.lock:
            hit, expired = [], False
            for run in runs.d["runs"].values():
                if runs.expire(run):
                    expired = True
                if run["status"] != "running":
                    continue
                if phase == "start":
                    run["act_tool"] = tool
                else:
                    run["act_tool"] = None
                    run.setdefault("finished", []).append({"tool": tool, "outcome": outcome})
                    del run["finished"][:-FINISHED_KEEP]
                hit.append(run["run_id"])
            if hit or expired:
                runs.save()
        return {"runs": hit}

    @app.post("/v1/runs/{run_id}/complete")
    async def complete_run(run_id: str, request: Request):
        """Called by the MCP tool complete_run (the strategist), not by the remote."""
        if not RUN_ID_RE.match(run_id):
            return error(400, "bad_run_id", "run IDs are 1 to 128 letters, digits, _ or -")
        try:
            body = await json_body(request)
        except ValueError as e:
            return error(400, "bad_body", str(e))
        status, output = body.get("status"), body.get("output")
        if status not in ("completed", "failed") or not isinstance(output, str) or len(output) > OUTPUT_MAX:
            return error(400, "bad_body", f'send {{"status": "completed"|"failed", "output": "<up to {OUTPUT_MAX} '
                         'characters>"}')
        with runs.lock:
            run = runs.d["runs"].get(run_id)
            t0 = run["created_t"] if run else None
        reason, why = reason_from(await asyncio.to_thread(planner_since, t0)) if t0 is not None else (None, None)
        act = await asyncio.to_thread(robotd_activity, True)
        with runs.lock:
            run = runs.d["runs"].get(run_id)
            if run is None:
                return error(404, "unknown_run", f"no run {run_id}")
            runs.expire(run)
            if run["status"] != "running":
                runs.save()
                return error(409, "not_running", f"run {run_id} is {run['status']}, not running; nothing changed")
            result = runlabels.result_for(status, run.get("finished", []), latched=latched_mid_run(run, act))
            run.update(status=status, output=output, updated=now_iso(), reason=reason, why=why, act_tool=None,
                       result=result)
            runs.save()
        if why == UNREADABLE:
            note(event="reason_unreadable", run_id=run_id,
                 note="the last move's planner result had no outcome and its detail did not parse; reason left null")
        note(event="complete", run_id=run_id, status=status, reason=reason or "null", why=why or "null",
             label=result["label"])
        await asyncio.to_thread(film, run_id, False)
        return Runs.public(run)

    @app.post("/stop")
    async def stop(request: Request):
        r = await asyncio.to_thread(robotd.call, "stop", why="voice")     # first, before anything else
        stopped = bool(r.get("ok") and r["result"].get("acked"))
        with runs.lock:
            hit = []
            for run in runs.d["runs"].values():
                if not runs.expire(run) and run["status"] == "running":
                    run.update(status="interrupted", updated=now_iso(), error="stopped from the voice remote",
                               reason="stopped", why="stopped", act_tool=None,
                               result=runlabels.result_for("interrupted", run.get("finished", [])))
                    hit.append(run["run_id"])
            runs.save()
        esc = await asyncio.to_thread(lambda: tmux.interrupt() if tmux.exists() else False)
        note(event="stop", stopped=int(stopped), robotd=r.get("error", "ok"), interrupted=",".join(hit) or "none",
             escape=int(esc))
        for rid in hit:                                     # the take ends with the stop (the stop itself is in it)
            await asyncio.to_thread(film, rid, False)
        body = {"stopped": stopped, "robotd": r, "interrupted": hit, "strategist_interrupted": esc}
        return JSONResponse(body, status_code=200 if stopped else 502)

    return app


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--host", default="0.0.0.0", help="0.0.0.0 so the remote on WiFi can reach it")
    ap.add_argument("--port", type=int, default=8080)
    ap.add_argument("--state-dir", default=str(STATE_DIR))
    ap.add_argument("--session", default="car", help="the strategist's tmux session (never the development one)")
    ap.add_argument("--tmux", default=os.environ.get("TMUX_BIN", "tmux"), help="tmux binary")
    ap.add_argument("--tmux-socket", default=None, help="tmux -L server name (tests)")
    ap.add_argument("--run-timeout", type=float, default=RUN_TIMEOUT_S, help="seconds before a run fails (tests)")
    a = ap.parse_args(argv)
    token = load_token(a.state_dir)
    tmux = Tmux(a.session, a.tmux, a.tmux_socket)
    print(f"voice adapter on {a.host}:{a.port}, strategist tmux session {a.session!r} "
          f"({'up' if tmux.exists() else 'NOT running'}), token in {Path(a.state_dir) / TOKEN_FILE}", flush=True)
    uvicorn.run(make_app(a.state_dir, tmux, token, run_timeout_s=a.run_timeout), host=a.host, port=a.port, log_level="warning")


if __name__ == "__main__":
    main()
