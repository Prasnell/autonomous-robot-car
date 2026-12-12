#!/usr/bin/env python3
"""The robot's MCP server (stage 11, docs/mcp.md): the only way a model reaches the robot stack.

Runs over stdio, started by the strategist's Claude Code session (pi/strategist/.mcp.json), in the robot venv:

    ~/venvs/robot/bin/python pi/mcp_server.py [--state-dir ~/robot_state] [--adapter http://127.0.0.1:8080]

Every tool goes through robotd's control socket (docs/control.md); this process never opens the serial port.
Tool results have the world-state contract's shapes: {"ok": true, "result": {...}} or
{"ok": false, "error": "<code>", "detail": "<text>"}. A tool that returns an error never moves the car.

Every tool call is one planner/1 record in the run's planner.jsonl (docs/logging.md): the call, whether it was
accepted, the result, the time it took, and the world state as the model last saw it (the newest get_world_state
reply this server gave). Rejected calls are planner mistakes.

Goal tools: go_to_landmark (landmarks that are AprilTags) runs robotd's go_to_tag behavior (demo slice of stage 09,
2026-10-24); go_home runs the reactive go-home (robot/gohome.py, 2026-11-01), which ends in the same DOCK final. They block until the car stops, on a connection of their own and off the event loop, so
stop still goes through while they run. scan_360 and approach_object (stage 09 Spin scan and Approach, pulled ahead
for Demo 3, 2026-10-31) run robotd's behaviours of the same names the same way; they need robotd --camera --yolo.
dock rejects with not_available until stage 09.
"""

import argparse
import asyncio
import json
import os
import re
import sys
import threading
import time
import urllib.error
import urllib.request
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from mcp.server.fastmcp import FastMCP, Image  # noqa: E402

from robot import navigation, runlabels  # noqa: E402
from robot.control import SOCKET_NAME, Client  # noqa: E402
from robot.worldmap import STATE_DIR  # noqa: E402

RUN_ID_RE = re.compile(r"^[A-Za-z0-9_-]{1,128}$")
OUTPUT_MAX = 4000
STAGE09 = "not available until stage 09 (behaviors); use get_world_state, drive and turn meanwhile"
GOAL_TIMEOUT_S = 90             # the behavior's own limit is 60 s, plus the final settle and reply
GO_HOME_TIMEOUT_S = 330         # go_home (continuous, 2026-11-01): its own limit (go_home.yaml timeout_s, 180), the look
                                # round when home is not in view and the dock; plus navigation.yaml timeout_s when it
                                # first takes the trail back from another room (2026-11-17, go_home below)
TOKEN_FILE = "voice_token"
ACTIVITY_POST_S = 0.5           # the voice adapter's activity post (status labels); never holds a tool up longer
DETAIL_MAX = 2000               # the planner record's human-readable result detail is cut to this (outcome is not)

mcp = FastMCP("robot", log_level="WARNING", instructions=(
    "Tools for the LLM robot car (a Raspberry Pi 5 driving an ESP32 drivetrain with a forward ToF sensor and a "
    "camera). Start with get_world_state. Distances in mm, angles in degrees, heading counter-clockwise; the map "
    "frame is the home AprilTag's (x out of its wall). stop always works. drive and turn are low-level debug "
    "moves. Tasks that arrive as \"[voice run=<id>] <text>\" must be closed with complete_run."))


class State:
    client = None
    goal_client = None          # a second connection for the blocking goal tools, so stop never waits behind them
    state_dir = STATE_DIR
    adapter = "http://127.0.0.1:8080"
    last_world = None           # the newest world-state text this server returned to the model
    decision = 0
    lock = threading.Lock()
    model = os.environ.get("ROBOT_MODEL_NAME", "unknown")


S = State()
TOOLS = ["get_status", "get_world_state", "list_landmarks", "capture_image", "stop", "speak", "drive", "turn",
         "arc", "follow_path", "scan_360", "go_to_landmark", "approach_object", "find_ball", "dock", "go_home", "complete_run"]


def err(code, detail):
    return {"ok": False, "error": code, "detail": detail}


def outcome_record(r):
    """The planner record's result.outcome: the structured fields the voice adapter's reason is decided from (ok,
    error, why, kind, arrived, complete, tier0), taken from the whole result before detail is cut to DETAIL_MAX
    (2026-12-02: a long go_to_landmark or go_home-with-trail result was cut mid-JSON and read as a failure)."""
    out = runlabels.outcome_of(r)
    res = r.get("result") if r.get("ok") else None
    if isinstance(res, dict) and isinstance(res.get("tier0"), int) and not isinstance(res.get("tier0"), bool):
        out["tier0"] = res["tier0"]
    return out


def log_decision(tool, args, r, t0, accepted=None, images=()):
    """One planner/1 record. Written to the robotd run's planner.jsonl, or the state folder's when robotd is down.
    Never raises: logging must not break a tool."""
    try:
        with S.lock:
            S.decision += 1
            n = S.decision
        st = S.client.call("status", timeout_s=2)
        sr = st.get("result") if st.get("ok") else None
        mission = S.client.call("mission", timeout_s=2).get("result") or {}
        if accepted is None:
            accepted = r.get("ok", False)
        rec = {
            "schema": "planner/1",
            "run_id": sr and sr["run_id"],
            "mission_id": mission.get("mission_id"),
            "decision_id": n,
            "t_wall": time.time(),
            "model": {"provider": "anthropic", "name": S.model, "harness": "claude-code"},
            "inputs": {"mission_text": mission.get("text"), "world_state": S.last_world, "images": list(images),
                       "tools_offered": TOOLS},
            "response": {"text": None, "tool_call": {"name": tool, "args": args}},
            "validation": {"accepted": bool(accepted), "reason": None if accepted else r.get("error")},
            "result": {"status": "ok" if r.get("ok") else "error",
                       "outcome": outcome_record(r),
                       "detail": json.dumps(r.get("result") if r.get("ok") else r.get("detail"))[:DETAIL_MAX]},
            "timing": {"execution_ms": round((time.monotonic() - t0) * 1000)},
            "state_after": {"pose": sr and sr["pose"], "nav_state": mission.get("nav_state")},
        }
        path = Path(sr["run_dir"]) / "planner.jsonl" if sr else Path(S.state_dir) / "planner_robotd_down.jsonl"
        with open(path, "a") as f:
            f.write(json.dumps(rec) + "\n")
    except Exception:                           # noqa: BLE001
        pass


def activity(tool, phase, r=None):
    """Tell the voice adapter a tool of the activity table (robot/runlabels.py) started or ended, so the remote's
    status label follows it (docs/voice-api.md, Status labels). Only the tool's name and a few result fields are
    sent: the label comes from the table, never from the model. Other tools leave the label at THINKING and send
    nothing. Never raises and never waits more than ACTIVITY_POST_S: the adapter may be down."""
    if tool not in runlabels.TOOL_ACTIVITY:
        return
    try:
        token = (Path(S.state_dir) / TOKEN_FILE).read_text().strip()
        body = {"tool": tool, "phase": phase}
        if r is not None:
            body["outcome"] = runlabels.outcome_of(r)
        req = urllib.request.Request(f"{S.adapter}/v1/activity", data=json.dumps(body).encode(), method="POST",
                                     headers={"Authorization": f"Bearer {token}", "Content-Type": "application/json"})
        with urllib.request.urlopen(req, timeout=ACTIVITY_POST_S):
            pass
    except Exception:                           # noqa: BLE001
        pass


def call(tool, op, args, timeout_s=None, **kw):
    t0 = time.monotonic()
    activity(tool, "start")
    r = S.client.call(op, timeout_s=timeout_s, **kw)
    activity(tool, "end", r)
    log_decision(tool, args, r, t0)
    return r


async def goal(tool, op, args, timeout_s=GOAL_TIMEOUT_S, **kw):
    """A blocking goal op on its own connection, in a worker thread: the event loop stays free for stop."""
    t0 = time.monotonic()
    await asyncio.to_thread(activity, tool, "start")
    r = await asyncio.to_thread(S.goal_client.call, op, timeout_s, **kw)
    await asyncio.to_thread(activity, tool, "end", r)
    await asyncio.to_thread(log_decision, tool, args, r, t0)
    return r


def refuse(tool, args, code, detail):
    t0 = time.monotonic()
    r = err(code, detail)
    activity(tool, "end", r)
    log_decision(tool, args, r, t0, accepted=False)
    return r


# ---------------- tools ----------------
@mcp.tool()
def get_status() -> dict:
    """Robot status: ESP32 mode, pose (x, y, h in the home-tag frame, what it is anchored to, and heading anchored or
    unknown with a heading_note saying why and what anchors it), ToF left /
    center / right in mm, wheel speeds, whether motion is latched off, the current mission."""
    return call("get_status", "status", {})


@mcp.tool()
def get_world_state() -> dict:
    """The world state as compact text (schema world-state/2): pose, robot, ToF, mission, what is visible, and a
    map summary. Read this before deciding what to do."""
    r = call("get_world_state", "world_state", {})
    if r.get("ok"):
        S.last_world = r["result"]["text"]
    return r


@mcp.tool()
def list_landmarks() -> dict:
    """Navigable house-graph landmarks with zone, confidence and id, then the map.json landmarks (home L1 and other tags).
    Use an id or a name such as couch in the family area with go_to_landmark."""
    return call("list_landmarks", "landmarks", {})


@mcp.tool(structured_output=False)
def capture_image():
    """Look through the camera: the newest frame (640x360, wide fisheye, taken after the car settled) as an image,
    with a short text note of what the sensors say: AprilTags in view with distance and bearing, the ToF's left /
    centre / right readings, and the pose. Use it for "what do you see". Does not move the car."""
    t0 = time.monotonic()
    activity("capture_image", "start")
    r = S.client.call("capture", timeout_s=10)
    activity("capture_image", "end", r)
    if not r.get("ok"):
        log_decision("capture_image", {}, r, t0)
        return json.dumps(r)
    res = r["result"]
    try:
        data = Path(res["path"]).read_bytes()
    except OSError as e:
        r = err("internal_error", f"robotd saved the frame but it cannot be read: {e}")
        log_decision("capture_image", {}, r, t0)
        return json.dumps(r)
    log_decision("capture_image", {}, r, t0, images=[res["path"]])
    return [json.dumps({"ok": True, "result": {k: v for k, v in res.items() if k != "path"}}),
            Image(data=data, format="jpeg")]


@mcp.tool()
def stop() -> dict:
    """Stop the car now, whatever it is doing. Always allowed."""
    return call("stop", "stop", {}, why="mcp")


@mcp.tool()
def speak(text: str) -> dict:
    """Say a short sentence out loud through the robot's speaker (too long is refused; the error says the limit)."""
    return call("speak", "speak", {"text": text}, text=text)


@mcp.tool()
def drive(mm: int, preset: str = "slow") -> dict:
    """Debug move: drive straight mm millimetres (negative is backward; backward moves are short) at preset
    creep or slow. For the person's direct requests only, never for getting somewhere. Waits until the car stops
    and returns how it ended (DONE, TIER0, STALL, TIMEOUT or CANCELLED) with the measured distance and heading
    change. Out-of-range values and a blocked way ahead are refused; the error says the limit."""
    return call("drive", "drive", {"mm": mm, "preset": preset}, mm=mm, preset=preset)


@mcp.tool()
def turn(deg: int, preset: str = "slow") -> dict:
    """Turn in place by deg degrees (positive is left / counter-clockwise; "spin in place" is 360) at preset slow
    (default) or creep, as one smooth move. For the person's direct requests only, never for navigating. Refused
    when something is too close ahead for the corners to swing (the error says how much it needs). Waits until the
    car stops; returns kind (DONE, or TIER0 / STALL / TIMEOUT if it ended early) and deg, the measured turn."""
    return call("turn", "turn", {"deg": deg, "preset": preset}, deg=deg, preset=preset)


@mcp.tool()
def arc(radius_mm: int, deg: int, preset: str = "slow") -> dict:
    """Drive forward along an arc: radius_mm (centre of the circle to the car's centre line) and deg, the heading
    change (positive curves left; 360 is a full circle), at preset slow (default) or creep, as one smooth move. For
    the person's direct requests ("drive in a circle"), never for navigating. Refused when the radius is out of
    range, the way ahead is not clear for the arc's forward sweep, or it would run longer than one command may (the
    detail says which and how much). The ToF sees only ahead: the sides of the arc are not checked. Waits until the
    car stops; returns kind, dist and deg measured."""
    return call("arc", "arc", {"radius_mm": radius_mm, "deg": deg, "preset": preset}, radius_mm=radius_mm, deg=deg,
                preset=preset)


@mcp.tool()
async def follow_path(waypoints: list[list[float]], frame: str = "home") -> dict:
    """Debug and test tool: drive one smooth curve through a few waypoints [x_mm, y_mm] (where the car's
    front centre should pass), frame "home" (needs an anchored pose) or "car" (x ahead of the front, y to its
    left). Not for getting somewhere: go_home, go_to_landmark and approach_object plan their own way. Refused
    (nothing moves) when the path is too close to what the ToF sees, too long or too tight; the error says which.
    Blocks until the car stops. Returns arrived, why (arrived, obstacle, tier0, stall, off_path, stopped, timeout,
    ...), end_front and end_error_mm; started with the heading unknown, it waits standing for the heading and adds
    heading and anchor_wait_ms."""
    args = {"waypoints": waypoints, "frame": frame}
    return await goal("follow_path", "follow_path", args, waypoints=waypoints, frame=frame)


@mcp.tool()
async def scan_360() -> dict:
    """Look all round for objects: one slow full turn in place while the camera's object detector (YOLO, COCO
    classes such as orange, apple, banana, sports ball, cup, bottle) watches every frame. Refused when something
    is too close ahead for the corners to swing. Blocks until the car stops. Returns complete (true when it
    turned all the way round), why (done, tier0, stall, stuck, timeout, stopped, ...), and objects, best first:
    label, conf, frames (how many frames saw it), bearing_deg (home frame), rel_bearing_deg (from the car's
    heading now, positive is left), dist_from_car_mm, gap_mm (front tyres to it), dist_src (tof or ground), x_mm,
    y_mm. A contact sheet of the frames with detections is saved (contact_sheet). approach_object uses the last
    scan, so call it right after."""
    return await goal("scan_360", "scan_360", {})


@mcp.tool()
async def go_to_landmark(landmark_id: str, standoff_mm: int = 250, viewpoint_mm: float | None = None) -> dict:
    """Navigate to a house-graph landmark id or name, optionally qualified by zone, and face it stopped.
    Ambiguous names pick the nearest landmark and report the choice. viewpoint_mm (the camera lens's range to
    the landmark) overrides the configured viewing range; when the recorded trail cannot get that close the
    result's viewpoint has beyond_requested true and the actual landmark_distance_mm. Needs an anchored pose. Returns arrived, why, landmark, viewpoint, legs,
    distance_driven_mm, end_pose, bearing_error_deg, elapsed_ms. Tags retain their standoff behaviour.
    This does not scan or dock at semantic landmarks."""
    args = {"landmark_id": landmark_id, "standoff_mm": standoff_mm}
    if viewpoint_mm is not None:
        args['viewpoint_mm'] = viewpoint_mm
    return await goal("go_to_landmark", "go_to_landmark", args, timeout_s=navigation.load()["timeout_s"]+30, **args)


@mcp.tool()
async def find_ball(landmark: str) -> dict:
    """Find and dock at a sports ball by a named landmark, then celebrate. Checks ahead,
    both sides, and if needed closer to the landmark. Returns what was checked and the dock gap."""
    args = {"landmark": landmark}
    return await goal("find_ball", "find_ball", args, timeout_s=navigation.load()["timeout_s"] + 180, **args)


@mcp.tool()
async def approach_object(label: str) -> dict:
    """Drive up to an object and stop close in front of it, centred on it. label is a COCO class the
    detector knows ("orange", "apple", "banana", "sports ball"; plurals and "a"/"the" are fine; anything else is
    bad_args). It takes the object in view now, else the one the last scan_360 found (turning to it first). It
    steers on the camera, measures again standing still, centres, then creeps the last part blind on the wheels;
    Tier 0 stays on. Blocks until the car stops. Returns arrived, why (arrived, not_found, lost, blocked, stall,
    timeout, stopped, ...), gap_mm (front tyres to the object at the end, an estimate), offset_mm (sideways),
    found_in (view or scan), detail."""
    args = {"label": label}
    return await goal("approach_object", "approach_object", args, label=label)


@mcp.tool()
def dock(target: str = "") -> dict:
    """Dock on the object or box face in front. Not available yet (answers not_available)."""
    return refuse("dock", {"target": target}, "not_available", STAGE09)


@mcp.tool()
async def go_home() -> dict:
    """Drive home by itself and dock facing the home AprilTag. It drives continuously toward the tag and goes
    round whatever is in the way (a quick turn in place, then on, keeping to the side it chose), then docks; no
    path or waypoints needed, the heading need not be anchored. Home not in view: it turns in steps to look for
    it first. From another room (the house graph's zones), or from far round to the side of the home tag, it first
    drives the mapped trail back until it faces the home tag, then the same. Blocks until the car stops (it can take minutes). Returns arrived, why (arrived, dead_end,
    no_progress, no_target_in_view, tag_lost, tier0, timeout, stopped, ...), gap_mm, detail, and route (pivots,
    searches, backups, driven_mm, max_v), and trail (the trail back's result) when it took it. It speaks short status lines itself ("Something ahead, going round on
    my right")."""
    return await goal("go_home", "go_home", {}, timeout_s=GO_HOME_TIMEOUT_S + navigation.load()["timeout_s"])


@mcp.tool()
def complete_run(run_id: str, status: str, output: str) -> dict:
    """Close a voice task. Every message that starts "[voice run=<id>]" needs exactly one complete_run
    with that id when you are done: status "completed" or "failed", and output a short spoken-style answer for the
    person."""
    args = {"run_id": run_id, "status": status, "output": output[:200]}
    if not isinstance(run_id, str) or not RUN_ID_RE.match(run_id):
        return refuse("complete_run", args, "bad_args", "run_id must be 1 to 128 letters, digits, _ or -")
    if status not in ("completed", "failed"):
        return refuse("complete_run", args, "bad_args", 'status must be "completed" or "failed"')
    if not isinstance(output, str) or len(output) > OUTPUT_MAX:
        return refuse("complete_run", args, "bad_args", f"output must be text up to {OUTPUT_MAX} characters")
    t0 = time.monotonic()
    r = adapter_complete(run_id, status, output)
    log_decision("complete_run", args, r, t0)
    return r


def adapter_complete(run_id, status, output):
    try:
        token = (Path(S.state_dir) / TOKEN_FILE).read_text().strip()
    except OSError:
        return err("not_available", f"no voice token in {S.state_dir}; is the voice adapter set up?")
    body = json.dumps({"status": status, "output": output}).encode()
    req = urllib.request.Request(f"{S.adapter}/v1/runs/{run_id}/complete", data=body, method="POST",
                                 headers={"Authorization": f"Bearer {token}", "Content-Type": "application/json"})
    try:
        with urllib.request.urlopen(req, timeout=5) as resp:
            return {"ok": True, "result": json.loads(resp.read())}
    except urllib.error.HTTPError as e:
        try:
            detail = json.loads(e.read()).get("error", {})
        except ValueError:
            detail = {}
        code = {404: "unknown_run", 409: "bad_args"}.get(e.code, "adapter_error")
        return err(code, detail.get("message", f"voice adapter answered {e.code}"))
    except (OSError, ValueError) as e:
        return err("not_available", f"voice adapter not reachable at {S.adapter}: {e}")


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--state-dir", default=str(STATE_DIR))
    ap.add_argument("--adapter", default=os.environ.get("ROBOT_ADAPTER_URL", "http://127.0.0.1:8080"))
    a = ap.parse_args(argv)
    S.state_dir = Path(a.state_dir)
    S.adapter = a.adapter.rstrip("/")
    S.client = Client(S.state_dir / SOCKET_NAME, timeout_s=30)
    S.goal_client = Client(S.state_dir / SOCKET_NAME, timeout_s=GOAL_TIMEOUT_S)
    mcp.run("stdio")


if __name__ == "__main__":
    main()
