#!/usr/bin/env python3
"""Tests for the voice remote's status labels (robot/runlabels.py, docs/voice-api.md, Status labels). No hardware.

  labels     every label meets the rules (uppercase, 12 characters at most, letters, digits, space, ' and -)
  table      every MCP tool has a row (activity or THINKING); the rows; find_ball's robotd phases
  results    the result mapping: completed labels, every existing failure code, interrupted, Tier 0 and latch
  runs       fake runs through the real adapter (uvicorn on a free port), the real MCP tool functions and a fake
             robotd socket: drive, think, arrive, completed (ARRIVED); a failed go_home (PATH BLOCKED); a stopped
             go_home (STOPPED); find_ball's phases; a mid-run latch (SAFETY STOP); a drive ended on Tier 0
  polling    GET once every 50 ms for 3 s: never refused, one log line per change only, and /stop answers fast while
             robotd is slow to answer the label poll

Run: ~/venvs/robot/bin/python pi/test_run_labels.py   (about 15 s)
"""

import asyncio
import json
import os
import socket
import socketserver
import sys
import tempfile
import threading
import time
import urllib.error
import urllib.request
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import uvicorn  # noqa: E402

import mcp_server  # noqa: E402
import voice_adapter  # noqa: E402
from robot import runlabels as rl  # noqa: E402

failures = []


def check(label, ok, detail=""):
    print(f"[{'ok' if ok else 'WRONG'}] {label}" + (f": {detail}" if detail else ""))
    if not ok:
        failures.append(label)


# ---------------- unit ----------------
def test_labels():
    every = set(rl.ALL_LABELS) | {r[1] for r in rl.TOOL_ACTIVITY.values()} | {r[2] for r in rl.TOOL_ACTIVITY.values()} \
        | {r[1] for r in rl.BEHAVIOUR_ACTIVITY.values()} | set(rl.REASON_LABEL.values())
    bad = sorted(lab for lab in every if not rl.LABEL_RE.match(lab) or lab != lab.upper() or len(lab) > 12)
    check(f"all {len(every)} labels meet the rules", not bad, f"bad: {bad}")
    stray = every - set(rl.ALL_LABELS)
    check("every label used is in the one list", not stray, f"{sorted(stray)}")
    for lab in ("thinking", "TOO LONG A LABEL", "BAD!", "TAB\tX", ""):
        check(f"rule refuses {lab!r}", not rl.LABEL_RE.match(lab))


def test_table():
    tools = set(mcp_server.TOOLS)
    missing = tools - set(rl.TOOL_ACTIVITY) - set(rl.NON_MOTION_TOOLS)
    check("every MCP tool has a row", not missing, f"missing: {sorted(missing)}")
    want = {"go_to_landmark": ("car", "DRIVING"), "follow_path": ("car", "DRIVING"), "drive": ("car", "DRIVING"),
            "turn": ("car", "DRIVING"), "arc": ("car", "DRIVING"), "go_home": ("car", "GOING HOME"),
            "scan_360": ("car", "SEARCHING"), "find_ball": ("car", "SEARCHING"), "capture_image": ("car", "LOOKING"),
            "approach_object": ("car", "DOCKING"), "dock": ("car", "DOCKING"), "scan_scene": ("arm", "SCANNING"),
            "pick": ("arm", "PICKING UP"), "place": ("arm", "PUTTING AWAY"), "handover": ("arm", "HANDING OVER"),
            "stow": ("arm", "TUCKING")}
    for tool, (actor, label) in want.items():
        got = rl.activity_for(tool)
        check(f"activity {tool}", got == {"actor": actor, "label": label}, f"{got}")
    for tool in rl.NON_MOTION_TOOLS + (None, "something_new"):
        check(f"activity {tool} is THINKING", rl.activity_for(tool) == {"actor": "robot", "label": "THINKING"})
    for phase, label in (("drive", "DRIVING"), ("search", "SEARCHING"), ("dock", "DOCKING"), (None, "SEARCHING"),
                         ("odd", "SEARCHING")):
        check(f"find_ball phase {phase}", rl.activity_for("find_ball", "find_ball", phase)["label"] == label)
    check("a phase of another behaviour is ignored", rl.activity_for("go_home", "find_ball", "dock")["label"]
          == "GOING HOME")


def fin(tool, **outcome):
    outcome.setdefault("ok", True)
    return {"tool": tool, "outcome": outcome}


def test_results():
    cases = [
        ("completed, no motion", "completed", [], ("DONE", None)),
        ("completed, only a look", "completed", [fin("capture_image")], ("DONE", None)),
        ("go_to_landmark arrived", "completed", [fin("go_to_landmark", why="arrived", arrived=True)], ("ARRIVED", None)),
        ("follow_path arrived", "completed", [fin("follow_path", why="arrived", arrived=True)], ("ARRIVED", None)),
        ("go_home arrived", "completed", [fin("go_home", why="arrived", arrived=True)], ("HOME", None)),
        ("approach_object arrived", "completed", [fin("approach_object", why="arrived", arrived=True)],
         ("FOUND IT", None)),
        ("find_ball docked", "completed", [fin("find_ball", why="docked")], ("FOUND IT", None)),
        ("drive DONE", "completed", [fin("drive", kind="DONE")], ("DONE", None)),
        ("scan_360 done", "completed", [fin("scan_360", why="done", complete=True)], ("DONE", None)),
        ("pick", "completed", [fin("pick")], ("GOT IT", None)),
        ("place", "completed", [fin("place")], ("PUT AWAY", None)),
        ("handover", "completed", [fin("handover")], ("HANDED OVER", None)),
        ("the last move decides", "completed", [fin("go_home", why="arrived", arrived=True),
                                                fin("go_to_landmark", why="arrived", arrived=True)], ("ARRIVED", None)),
        ("completed after a failed move: its reason", "completed", [fin("go_home", why="dead_end", arrived=False)],
         ("PATH BLOCKED", "path_blocked")),
        ("completed after a refused move", "completed", [fin("go_to_landmark", ok=False, error="unknown_landmark")],
         ("NOT FOUND", "not_found")),
        ("completed after a lost approach", "completed", [fin("approach_object", why="lost", arrived=False)],
         ("LOST", "lost")),
        ("completed: a failed move then a good one", "completed", [fin("go_home", why="dead_end", arrived=False),
                                                                   fin("go_home", why="arrived", arrived=True)],
         ("HOME", None)),
        ("completed: a good move then a look that failed", "completed",
         [fin("go_home", why="arrived", arrived=True), fin("capture_image", ok=False, error="not_available")],
         ("HOME", None)),
        ("approach arrived on Tier 0 is a success", "completed",
         [fin("approach_object", why="tier0", arrived=True)], ("FOUND IT", None)),
        ("dock arrived on Tier 0 is a success", "completed", [fin("dock", why="tier0", arrived=True)],
         ("FOUND IT", None)),
        ("failed run, approach arrived on Tier 0: not a safety stop", "failed",
         [fin("approach_object", why="tier0", arrived=True)], ("CAN'T DO IT", "other")),
        ("scan_360 ended on Tier 0 (failed)", "completed", [fin("scan_360", why="tier0", complete=False)],
         ("SAFETY STOP", "safety_stop")),
        ("failed, no motion", "failed", [], ("CAN'T DO IT", "other")),
        ("failed, a refusal", "failed", [fin("go_to_landmark", ok=False, error="unknown_landmark")],
         ("NOT FOUND", "not_found")),
        ("failed, look failed after a move", "failed", [fin("go_home", why="arrived", arrived=True),
                                                        fin("capture_image", ok=False, error="not_available")],
         ("CAN'T DO IT", "other")),
        ("interrupted by /stop", "interrupted", [fin("go_home", why="stopped", arrived=False)],
         ("STOPPED", "user_stop")),
        ("go_home ended on Tier 0", "failed", [fin("go_home", why="tier0", arrived=False)],
         ("SAFETY STOP", "safety_stop")),
        ("drive ended on Tier 0, completed", "completed", [fin("drive", kind="TIER0")], ("SAFETY STOP", "safety_stop")),
    ]
    for name, status, finished, (label, reason) in cases:
        got = rl.result_for(status, finished)
        check(f"result: {name}", got == {"label": label, "reason": reason}, f"{got}")
    check("result: latched mid-run, interrupted", rl.result_for("interrupted", [], latched=True)
          == {"label": "SAFETY STOP", "reason": "safety_stop"})
    check("result: latched mid-run, completed", rl.result_for("completed", [], latched=True)["reason"] == "safety_stop")

    # every existing failure code the tools can end with or be refused with -> reason (printed for the record)
    want = {
        "path_blocked": ["obstacle", "blocked", "dead_end", "back_limit", "pivot_blocked", "path_blocked",
                         "not_safe_to_move", "tier0"],
        "not_found": ["not_found", "no_target_in_view", "unknown_landmark", "no_tag_found"],
        "cant_reach": ["no_progress", "viewpoint_error", "bearing_error", "no_face", "stall", "stuck", "too_far",
                       "bad_path"],
        "missed": ["dock_gap_outside_target"],
        "lost": ["lost", "tag_lost", "lost_route", "off_path"],
        "safety_stop": ["motion_latched", "latched"],      # 2026-12-06: a latch is not PATH BLOCKED
        "other": ["timeout", "esp32_timeout", "link_error", "shutdown", "rejected", "no_tof", "not_level",
                  "stopped", "cancelled", "bad_args", "busy", "wrong_mode", "not_available", "teleop_active",
                  "robotd_down", "robotd_timeout", "internal_error", "bad_config"],
    }
    for reason, codes in want.items():
        wrong = [c for c in codes if rl.failure_reason(c) != reason]
        check(f"failure codes -> {reason} ({rl.REASON_LABEL[reason]}): {', '.join(codes)}", not wrong, f"{wrong}")
    # a failed run whose last move ended with the code (tier0 is SAFETY STOP there: checked above)
    for reason, codes in want.items():
        for c in codes:
            if c == "tier0":
                continue
            o = {"ok": False, "error": c} if c in ("bad_args", "busy", "wrong_mode", "not_available", "teleop_active",
                                                   "robotd_down", "robotd_timeout", "internal_error", "bad_config",
                                                   "unknown_landmark", "path_blocked", "not_safe_to_move",
                                                   "no_target_in_view", "rejected", "link_error",
                                                   "motion_latched", "no_tag_found") \
                else {"ok": True, "why": c, "arrived": False}
            got = rl.result_for("failed", [{"tool": "go_to_landmark", "outcome": o}])
            if got["reason"] != reason:
                check(f"failed run on {c}", False, f"{got}")
    # outcome_of: what the MCP server sends
    check("outcome_of ok", rl.outcome_of({"ok": True, "result": {"why": "arrived", "arrived": True, "x": 1}})
          == {"ok": True, "why": "arrived", "arrived": True})
    check("outcome_of error", rl.outcome_of({"ok": False, "error": "busy", "detail": "x"}) == {"ok": False,
                                                                                               "error": "busy"})


# ---------------- fake runs ----------------
class FakeRobotd(socketserver.ThreadingMixIn, socketserver.UnixStreamServer):
    """Answers the adapter's control ops: activity (from self.act, after self.act_delay), stop, film, status."""
    daemon_threads = True

    def __init__(self, path):
        self.act = {"behavior": None, "phase": None, "latched": None}
        self.act_delay = 0.0
        self.activity_calls = 0
        self.stops = 0
        super().__init__(str(path), Handler)


class Handler(socketserver.StreamRequestHandler):
    def handle(self):
        for line in self.rfile:
            req = json.loads(line)
            op = req["op"]
            if op == "activity":
                self.server.activity_calls += 1
                time.sleep(self.server.act_delay)
                r = {"ok": True, "result": dict(self.server.act)}
            elif op == "stop":
                self.server.stops += 1
                r = {"ok": True, "result": {"acked": True, "seq": 1}}
            elif op == "film":
                r = {"ok": True, "result": {"film": False}}
            else:
                r = {"ok": False, "error": "unknown_op", "detail": op}
            self.wfile.write((json.dumps(r) + "\n").encode())


class FakeTmux:
    session = "cartest"

    def __init__(self):
        self.lines = []

    def exists(self):
        return True

    def send_line(self, text):
        self.lines.append(text)

    def interrupt(self):
        return True


class FakeClient:
    """The MCP server's robotd connection: scripted replies per op; an op in self.hold waits for its Event."""

    def __init__(self):
        self.replies, self.hold = {}, {}

    def call(self, op, timeout_s=None, **kw):
        if op in self.hold:
            self.hold[op].wait(10)
        return self.replies.get(op, {"ok": False, "error": "robotd_down", "detail": "fake"})


def free_port():
    with socket.socket() as s:
        s.bind(("127.0.0.1", 0))
        return s.getsockname()[1]


def test_runs():
    tmp = Path(tempfile.mkdtemp())
    (tmp / "voice_token").write_text("t" * 32 + "\n")
    robotd = FakeRobotd(tmp / "robotd.sock")
    threading.Thread(target=robotd.serve_forever, daemon=True).start()
    tmux = FakeTmux()
    app = voice_adapter.make_app(tmp, tmux, "t" * 32, robotd_socket=tmp / "robotd.sock")
    port = free_port()
    server = uvicorn.Server(uvicorn.Config(app, host="127.0.0.1", port=port, log_level="warning"))
    threading.Thread(target=server.run, daemon=True).start()
    url = f"http://127.0.0.1:{port}"
    for _ in range(100):
        if server.started:
            break
        time.sleep(0.05)
    client = FakeClient()
    mcp_server.S.state_dir, mcp_server.S.adapter = tmp, url
    mcp_server.S.client = mcp_server.S.goal_client = client

    def http(method, path, body=None):
        data = json.dumps(body).encode() if body is not None else None
        req = urllib.request.Request(url + path, data=data, method=method, headers={
            "Authorization": "Bearer " + "t" * 32, **({"Content-Type": "application/json"} if data else {})})
        try:
            with urllib.request.urlopen(req, timeout=5) as r:
                return r.status, json.loads(r.read())
        except urllib.error.HTTPError as e:
            return e.code, json.loads(e.read())

    def new_run(text):
        code, run = http("POST", "/v1/runs", {"input": text})
        assert code == 202, run
        return run["run_id"]

    def get(rid):
        time.sleep(voice_adapter.ROBOTD_POLL_S + 0.05)      # past the robotd cache
        return http("GET", f"/v1/runs/{rid}")[1]

    def show(run):
        return run["status"], run["activity"], run["result"]

    def in_thread(fn, *a):
        t = threading.Thread(target=lambda: asyncio.run(fn(*a)) if asyncio.iscoroutinefunction(fn) else fn(*a),
                             daemon=True)
        t.start()
        return t

    def wait_tool(rid, label):
        for _ in range(50):
            r = http("GET", f"/v1/runs/{rid}")[1]
            if (r["activity"] or {}).get("label") == label:
                return r
            time.sleep(0.05)
        return r

    # 1. drive, think, arrive, completed
    rid = new_run("go to the couch")
    r = get(rid)
    check("new run: running, THINKING, no result", show(r) == ("running", {"actor": "robot", "label": "THINKING"},
                                                                None), f"{show(r)}")
    check("existing fields unchanged", set(r) == {"run_id", "status", "input", "created", "updated", "output",
                                                  "error", "reason", "why", "activity", "result"}, f"{sorted(r)}")
    client.hold["go_to_landmark"] = threading.Event()
    client.replies["go_to_landmark"] = {"ok": True, "result": {"arrived": True, "why": "arrived"}}
    t = in_thread(mcp_server.go_to_landmark, "couch")
    r = wait_tool(rid, "DRIVING")
    check("driving: car DRIVING", show(r) == ("running", {"actor": "car", "label": "DRIVING"}, None), f"{show(r)}")
    client.hold["go_to_landmark"].set()
    t.join(5)
    r = get(rid)
    check("tool ended: robot THINKING", show(r) == ("running", {"actor": "robot", "label": "THINKING"}, None),
          f"{show(r)}")
    mcp_server.speak("I'm at the couch")         # non-motion: stays THINKING
    r = get(rid)
    check("speak keeps THINKING", r["activity"]["label"] == "THINKING", f"{show(r)}")
    mcp_server.complete_run(rid, "completed", "I'm at the couch.")
    r = get(rid)
    check("completed: ARRIVED, activity null", show(r) == ("completed", None, {"label": "ARRIVED", "reason": None}),
          f"{show(r)}")

    # 2. a failed go_home
    rid = new_run("go home")
    client.hold.clear()
    client.replies["go_home"] = {"ok": True, "result": {"arrived": False, "why": "dead_end"}}
    asyncio.run(mcp_server.go_home())
    mcp_server.complete_run(rid, "failed", "Something blocks the way home.")
    r = get(rid)
    check("failed go_home: PATH BLOCKED", show(r) == ("failed", None, {"label": "PATH BLOCKED",
                                                                        "reason": "path_blocked"}), f"{show(r)}")

    # 3. a stopped go_home
    rid = new_run("go home")
    client.hold["go_home"] = threading.Event()
    client.replies["go_home"] = {"ok": True, "result": {"arrived": False, "why": "stopped"}}
    t = in_thread(mcp_server.go_home)
    r = wait_tool(rid, "GOING HOME")
    check("going home: car GOING HOME", r["activity"] == {"actor": "car", "label": "GOING HOME"}, f"{show(r)}")
    code, body = http("POST", "/stop")
    check("POST /stop interrupts it", code == 200 and rid in body["interrupted"], f"{code} {body}")
    client.hold["go_home"].set()
    t.join(5)
    r = get(rid)
    check("stopped: STOPPED user_stop", show(r) == ("interrupted", None, {"label": "STOPPED", "reason": "user_stop"}),
          f"{show(r)}")
    code, body = http("POST", "/v1/activity", {"tool": "go_home", "phase": "start"})
    check("an activity with no run running changes nothing", code == 200 and body["runs"] == [], f"{body}")

    # 4. find_ball follows robotd's phase
    rid = new_run("find the ball by the island")
    client.hold["find_ball"] = threading.Event()
    client.replies["find_ball"] = {"ok": True, "result": {"why": "docked", "found": True}}
    t = in_thread(mcp_server.find_ball, "island")
    wait_tool(rid, "SEARCHING")
    for phase, label in (("drive", "DRIVING"), ("search", "SEARCHING"), ("dock", "DOCKING")):
        robotd.act.update(behavior="find_ball", phase=phase)
        r = get(rid)
        check(f"find_ball phase {phase}: {label}", r["activity"] == {"actor": "car", "label": label}, f"{show(r)}")
    robotd.act.update(behavior=None, phase=None)
    client.hold["find_ball"].set()
    t.join(5)
    mcp_server.complete_run(rid, "completed", "Found it.")
    r = get(rid)
    check("find_ball docked: FOUND IT", r["result"] == {"label": "FOUND IT", "reason": None}, f"{show(r)}")

    # 5. robotd latches mid-run
    rid = new_run("go home")
    robotd.act["latched"] = "watchdog"
    r = get(rid)
    check("latched mid-run: interrupted, SAFETY STOP", show(r) == ("interrupted", None, {
        "label": "SAFETY STOP", "reason": "safety_stop"}), f"{show(r)}")
    rid2 = new_run("what can you see")          # latched before this one started: not a safety stop of its run
    r = get(rid2)
    check("latched before the run: still running", r["status"] == "running", f"{show(r)}")
    mcp_server.complete_run(rid2, "completed", "A couch.")
    check("  and completes DONE", get(rid2)["result"] == {"label": "DONE", "reason": None})
    robotd.act["latched"] = None

    # 6. a drive that ended on Tier 0
    rid = new_run("drive forward a metre")
    client.replies["drive"] = {"ok": True, "result": {"kind": "TIER0", "dist": 412}}
    mcp_server.drive(1000)
    mcp_server.complete_run(rid, "completed", "I stopped for something in front.")
    r = get(rid)
    check("drive ended on Tier 0: SAFETY STOP", r["result"] == {"label": "SAFETY STOP", "reason": "safety_stop"},
          f"{show(r)}")

    # 6b. a completed run whose last move failed takes that move's reason; an approach that arrived on Tier 0 is
    # a success
    rid = new_run("go to the couch")
    client.replies["go_to_landmark"] = {"ok": True, "result": {"arrived": False, "why": "no_progress"}}
    asyncio.run(mcp_server.go_to_landmark("couch"))
    mcp_server.complete_run(rid, "completed", "I couldn't get any closer to the couch.")
    r = get(rid)
    check("completed, last move no_progress: CAN'T REACH", show(r) == ("completed", None, {
        "label": "CAN'T REACH", "reason": "cant_reach"}), f"{show(r)}")
    rid = new_run("go to the orange")
    client.replies["approach_object"] = {"ok": True, "result": {"arrived": True, "why": "tier0", "gap_mm": 80}}
    asyncio.run(mcp_server.approach_object("orange"))
    mcp_server.complete_run(rid, "completed", "I'm at the orange.")
    r = get(rid)
    check("approach arrived on Tier 0: FOUND IT, not SAFETY STOP", r["result"] == {"label": "FOUND IT",
                                                                                     "reason": None}, f"{show(r)}")

    # 6c. POST /v1/activity needs the bearer token like every endpoint (the adapter listens on 0.0.0.0)
    rid = new_run("go home")
    for name, headers in (("no token", {}), ("wrong token", {"Authorization": "Bearer " + "x" * 32}),
                          ("not Bearer", {"Authorization": "t" * 32})):
        req = urllib.request.Request(url + "/v1/activity", method="POST",
                                     data=json.dumps({"tool": "go_home", "phase": "start"}).encode(),
                                     headers={"Content-Type": "application/json", **headers})
        try:
            with urllib.request.urlopen(req, timeout=5) as resp:
                code = resp.status
        except urllib.error.HTTPError as e:
            code = e.code
        check(f"POST /v1/activity with {name} from localhost: 401", code == 401, f"{code}")
    r = get(rid)
    check("  and the run's activity did not change", r["activity"]["label"] == "THINKING", f"{show(r)}")
    mcp_server.complete_run(rid, "completed", "ok")

    # 7. the activity endpoint takes only a known tool, never a label
    for body in ({"tool": "go_home", "phase": "start", "label": "HACKED"}, {"tool": "say_hi", "phase": "start"},
                 {"tool": "go_home", "phase": "end"}, {"tool": "go_home", "phase": "middle"}):
        code, _ = http("POST", "/v1/activity", body)
        check(f"activity refused: {body}", code == 400)

    # 8. polling once a second (here every 50 ms) for a running run
    rid = new_run("go to the couch")
    log = tmp / "voice_adapter.log"
    before = log.read_text().count(f"/v1/runs/{rid}")
    calls0 = robotd.activity_calls
    codes = set()
    t_end = time.monotonic() + 3
    n = 0
    while time.monotonic() < t_end:
        codes.add(http("GET", f"/v1/runs/{rid}")[0])
        n += 1
        time.sleep(0.05)
    after = log.read_text().count(f"/v1/runs/{rid}")
    check(f"{n} polls in 3 s all answered 200 (no rate limit)", codes == {200}, f"{codes}")
    check("polls with nothing new are not logged", after - before <= 1, f"{after - before} lines")
    calls = robotd.activity_calls - calls0
    check("robotd asked at most once per ROBOTD_POLL_S", calls <= 3 / voice_adapter.ROBOTD_POLL_S + 1, f"{calls}")
    # robotd slow to answer the label poll: polls and /stop still answer fast
    robotd.act_delay = 0.4
    stop_ms = []
    pollers_done = threading.Event()

    def poller():
        while not pollers_done.is_set():
            http("GET", f"/v1/runs/{rid}")
    ps = [threading.Thread(target=poller, daemon=True) for _ in range(3)]
    for p in ps:
        p.start()
    time.sleep(0.3)
    t0 = time.monotonic()
    code, body = http("POST", "/stop")
    stop_ms.append((time.monotonic() - t0) * 1000)
    pollers_done.set()
    for p in ps:
        p.join(3)
    check("POST /stop answers fast while robotd is slow on the poll", code == 200 and stop_ms[0] < 300,
          f"{stop_ms[0]:.0f} ms")
    robotd.act_delay = 0.0
    server.should_exit = True
    robotd.shutdown()


if __name__ == "__main__":
    os.environ.setdefault("ROBOT_SPEAKER_VOLUME", "0")
    test_labels()
    test_table()
    test_results()
    test_runs()
    print("\nPASS" if not failures else f"\nFAIL ({len(failures)}): {failures}")
    sys.exit(1 if failures else 0)
