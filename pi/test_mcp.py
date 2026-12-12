#!/usr/bin/env python3
"""Tool test for the robot MCP server (pi/mcp_server.py, docs/mcp.md) against robotd and the fake ESP32.

Starts the fake ESP32 and robotd (voice to wav files, a temporary state folder), then the MCP server over stdio
exactly as Claude Code starts it, and calls every tool through an MCP client session:

  tools      the full tool list is offered
  read       get_status, get_world_state, list_landmarks
  act        speak (the clip appears in voice.log), drive and turn (EVT DONE, the pose moves), stop
  goals      dock: not_available, stage 09; scan_360 and approach_object: not_available without --yolo, approach_object
             bad_args for a label YOLO does not know; go_to_landmark and go_home: not_available
             without robotd --camera (their driving is tested in pi/test_go_to_tag.py)
  bad        out-of-range and wrong-type arguments, too-long text, bad run ids: clear errors, the car never moves
  record     planner.jsonl: one planner/1 record per call, rejected calls with accepted false, the world state the
             model last saw
  down       robotd stopped: tools answer robotd_down instead of hanging

Run: ~/venvs/robot/bin/python pi/test_mcp.py   (about 40 s)
"""

import asyncio
import json
import sys
import tempfile
import threading
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
from mcp import ClientSession, StdioServerParameters  # noqa: E402
from mcp.client.stdio import stdio_client  # noqa: E402

import robotd  # noqa: E402
from robot.control import SOCKET_NAME  # noqa: E402
from robot import voice  # noqa: E402
from sim.fake_esp32 import FakeEsp32  # noqa: E402

failures = []
TOOLS = {"get_status", "get_world_state", "list_landmarks", "capture_image", "stop", "speak", "drive", "turn", "arc",
         "follow_path", "scan_360", "go_to_landmark", "approach_object", "find_ball", "dock", "go_home", "complete_run"}


def check(label, ok, detail=""):
    print(f"[{'ok' if ok else 'WRONG'}] {label}" + (f": {detail}" if detail else ""))
    if not ok:
        failures.append(label)


def result(r):
    """The tool's reply dict, or {"ok": False, "error": "validation", ...} when the MCP layer refused the call."""
    text = r.content[0].text if r.content else ""
    if r.isError:
        return {"ok": False, "error": "validation", "detail": text[:200]}
    try:
        return json.loads(text)
    except ValueError:
        return {"ok": False, "error": "not_json", "detail": text[:200]}


async def session_test(state, rd_stop, rd_thread):
    params = StdioServerParameters(command=sys.executable, args=[str(HERE / "mcp_server.py"), "--state-dir",
                                                                  str(state), "--adapter", "http://127.0.0.1:9"])
    async with stdio_client(params) as (r, w):
        async with ClientSession(r, w) as s:
            await s.initialize()
            tools = await s.list_tools()
            names = {t.name for t in tools.tools}
            check("tools: the full tool set is offered", names == TOOLS, str(sorted(names ^ TOOLS)))

            async def call(name, **args):
                return result(await s.call_tool(name, args))

            st = await call("get_status")
            check("read: get_status, REMOTE, pose and ToF", st["ok"] and st["result"]["mode"] == "REMOTE"
                  and st["result"]["tof"] is not None, str(st)[:200])
            ws = await call("get_world_state")
            check("read: get_world_state text", ws["ok"] and ws["result"]["text"].startswith("schema: world-state/2"))
            lm = await call("list_landmarks")
            check("read: list_landmarks has the home landmark and the tags (home, doorway, anchors 11 to 13)",
                  lm["ok"] and lm["result"]["landmarks"][0]["kind"] == "home" and len(lm["result"]["tags"]) == 5)

            sp = await call("speak", text="Hello from the tool test.")
            d = await call("drive", mm=200, preset="creep")
            t = await call("turn", deg=45, preset="slow")
            st2 = await call("get_status")
            check("act: speak queued", sp["ok"], str(sp))
            check("act: drive 200 creep ends DONE about 200 mm", d["ok"] and d["result"]["kind"] == "DONE"
                  and abs(d["result"]["dist"] - 200) <= 25, str(d))
            check("act: turn 45 slow ends DONE about 45 degrees, pose heading follows",
                  t["ok"] and t["result"]["kind"] == "DONE" and abs(t["result"]["deg"] - 45) <= 6
                  and abs(st2["result"]["pose"]["h"] - 45) <= 6, f"{t} {st2['result']['pose']}")
            stp = await call("stop")
            check("act: stop acknowledged", stp["ok"] and stp["result"]["acked"], str(stp))

            bad = []
            for g, args, why in (("scan_360", {}, "--yolo"), ("go_to_landmark", {"landmark_id": "L1"}, "--camera"),
                                 ("approach_object", {"label": "orange"}, "--yolo"), ("dock", {}, "stage 09"),
                                 ("go_home", {}, "--camera")):
                r = await call(g, **args)
                if r.get("ok") or r.get("error") != "not_available" or why not in r.get("detail", ""):
                    bad.append(f"{g}: {r}")
            check("goals: not_available: dock says stage 09, scan_360 and approach_object --yolo, go_to_landmark and "
                  "go_home --camera", not bad, "; ".join(bad))
            r = await call("approach_object", label="shoe")
            check("goals: approach_object('shoe'): bad_args, COCO classes only", not r.get("ok")
                  and r.get("error") == "bad_args" and "COCO" in r.get("detail", ""), str(r))

            pose_before = (await call("get_status"))["result"]["pose"]
            cases = [("drive 5000", "drive", {"mm": 5000}, "bad_args"),
                     ("drive backward 300", "drive", {"mm": -300}, "bad_args"),
                     ("drive fast", "drive", {"mm": 100, "preset": "fast"}, "bad_args"),
                     ("drive mm as text", "drive", {"mm": "far"}, "validation"),
                     ("drive with no mm", "drive", {}, "validation"),
                     ("turn 720", "turn", {"deg": 720}, "bad_args"),
                     ("turn 0", "turn", {"deg": 0}, "bad_args"),
                     ("speak empty", "speak", {"text": "  "}, "bad_args"),
                     ("speak 300 characters", "speak", {"text": "x" * 300}, "bad_args"),
                     ("complete_run bad id", "complete_run", {"run_id": "../etc", "status": "completed",
                                                              "output": "x"}, "bad_args"),
                     ("complete_run bad status", "complete_run", {"run_id": "r1", "status": "maybe",
                                                                  "output": "x"}, "bad_args"),
                     ("complete_run, adapter not running", "complete_run", {"run_id": "r1", "status": "completed",
                                                                            "output": "x"}, "not_available")]
            wrong = []
            for label, tool, args, want in cases:
                r = await call(tool, **args)
                if r.get("ok") or r.get("error") != want:
                    wrong.append(f"{label}: {r}")
                else:
                    print(f"    {label}: {r['error']}: {r['detail'][:110]}")
            pose_after = (await call("get_status"))["result"]["pose"]
            check("bad: every bad request gets a clear error", not wrong, "; ".join(wrong)[:600])
            check("bad: the car did not move", (pose_before["x"], pose_before["y"], pose_before["h"])
                  == (pose_after["x"], pose_after["y"], pose_after["h"]), f"{pose_before} {pose_after}")
            n_calls = 3 + 4 + 1 + 5 + 1 + 1 + len(cases) + 1   # so far, while robotd runs (tools/list is not a call)

            run_dir = Path(st["result"]["run_dir"])
            rd_stop.set()
            rd_thread.join(timeout=10)
            down = await call("get_status")
            dstop = await call("stop")
            check("down: with robotd stopped, tools answer robotd_down at once",
                  down.get("error") == "robotd_down" and dstop.get("error") == "robotd_down", f"{down} {dstop}")
    return run_dir, n_calls


def long_outcomes():
    """2026-12-02: a result longer than the detail cut keeps its outcome (the voice adapter's reason reads it)."""
    import mcp_server
    from sim import long_results
    want_go = {"ok": True, "why": "arrived", "arrived": True}
    for name, want in (("go_to_landmark_long", dict(want_go, tier0=0)), ("go_home_with_trail_long", want_go)):
        res = getattr(long_results, name)()
        detail = json.dumps(res)
        try:
            json.loads(detail[:mcp_server.DETAIL_MAX])
            cut_parses = True
        except ValueError:
            cut_parses = False
        out = mcp_server.outcome_record({"ok": True, "result": res})
        check(f"record: {name} ({len(detail)} characters): the cut detail does not parse, the outcome says arrived",
              len(detail) > mcp_server.DETAIL_MAX and not cut_parses
              and out == want, str(out))


def main():
    with tempfile.TemporaryDirectory() as runs:
        state = Path(runs) / "state"
        fake = FakeEsp32()
        stop = threading.Event()
        th = threading.Thread(target=robotd.main, args=(["--port", fake.port, "--voice", "wav", "--state-dir",
                                                         str(state), "--tag", "t11"],),
                              kwargs={"runs_dir": runs, "stop_event": stop}, daemon=True)
        th.start()
        end = time.monotonic() + 10
        while not (state / SOCKET_NAME).exists() and time.monotonic() < end:
            time.sleep(0.05)
        run_dir, n_calls = asyncio.run(session_test(state, stop, th))
        fake.close()
        recs = [json.loads(line) for line in (run_dir / "planner.jsonl").read_text().splitlines()]
        rejected = [r for r in recs if not r["validation"]["accepted"]]
        ws_seen = [r for r in recs if r["inputs"]["world_state"]]
        check("record: one planner/1 record per tool call that reached the server",
              len(recs) == n_calls - 2 and all(r["schema"] == "planner/1" for r in recs),
              f"{len(recs)} records for {n_calls - 2} calls (2 wrong-type calls stop in the MCP layer)")
        down = (state / "planner_robotd_down.jsonl").read_text().splitlines()
        check("record: the two calls made while robotd was down are in the state folder's planner file",
              len(down) == 2, f"{len(down)} records")
        check("record: rejected calls are logged with accepted false and the reason",
              len(rejected) == 5 + 1 + 10 and all(r["validation"]["reason"] for r in rejected), f"{len(rejected)} rejected")
        check("record: after get_world_state, records carry the world state the model saw",
              ws_seen and ws_seen[0]["inputs"]["world_state"].startswith("schema: world-state/2")
              and recs[0]["inputs"]["world_state"] is None)
        moves = [r for r in recs if r["validation"]["accepted"]
                 and r["response"]["tool_call"]["name"] in ("drive", "turn")]
        check("record: accepted drive / turn records carry result.outcome with ok and the EVT kind",
              moves and all(r["result"]["outcome"].get("ok") is True and r["result"]["outcome"].get("kind") == "DONE"
                            for r in moves), str([r["result"].get("outcome") for r in moves])[:300])
        check("record: rejected records carry result.outcome ok false with the refusal's code",
              all(r["result"]["outcome"] == {"ok": False, "error": r["validation"]["reason"]} for r in rejected),
              str([r["result"].get("outcome") for r in rejected])[:300])
        long_outcomes()
        vlog = (run_dir / "voice.log").read_text()
        heard = "say event=speak" in vlog or ("drop event=speak why=no_piper" in vlog and not voice.PIPER_PYTHON.exists())
        check("act: the spoken text reached the voice (dropped there when Piper is not installed)",
              'text="Hello from the tool test."' in vlog and heard, vlog[-300:])
    print("\nALL TESTS PASSED" if not failures else f"\nFAILED: {failures}")
    return 1 if failures else 0


if __name__ == "__main__":
    sys.exit(main())
