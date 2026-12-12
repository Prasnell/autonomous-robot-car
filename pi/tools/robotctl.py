#!/usr/bin/env python3
"""Send one op to the running robotd through its control socket (docs/control.md) and print the reply.

  python3 pi/tools/robotctl.py status
  python3 pi/tools/robotctl.py world_state
  python3 pi/tools/robotctl.py tag_set tag_id=1 x_mm=3100 y_mm=-200 heading_deg=90   # the doorway tag, by tape
  python3 pi/tools/robotctl.py pose_home                                             # the car is at the home spot
  python3 pi/tools/robotctl.py speak text="Hello there."
  python3 pi/tools/robotctl.py stop
  python3 pi/tools/robotctl.py go_to_tag tag_id=10 standoff_mm=400                   # robotd --camera; blocks until
  python3 pi/tools/robotctl.py go_home                                               # the car stops (go_home: minutes)

Arguments are key=value; numbers become numbers, a value can also be JSON (last_action='{"tool": ...}').
--state-dir points at another state folder (default ~/robot_state).
"""

import argparse
import json
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from robot.control import SOCKET_NAME, Client  # noqa: E402
from robot.worldmap import STATE_DIR  # noqa: E402


def value(v):
    try:
        return json.loads(v)
    except ValueError:
        return v


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("op")
    ap.add_argument("args", nargs="*", help="key=value")
    ap.add_argument("--state-dir", default=str(STATE_DIR))
    ap.add_argument("--timeout", type=float, default=660,
                    help="control reply timeout in seconds (go_home: the trail back 300 s + 240 s + dock)")
    a = ap.parse_args(argv)
    kw = {}
    for item in a.args:
        if "=" not in item:
            ap.error(f"{item!r} is not key=value")
        k, v = item.split("=", 1)
        kw[k] = value(v)
    r = Client(Path(a.state_dir) / SOCKET_NAME, timeout_s=a.timeout).call(a.op, **kw)
    if r.get("ok") and isinstance(r["result"], dict) and "text" in r["result"] and set(r["result"]) <= {"text",
                                                                                                    "obstacles"}:
        print(r["result"]["text"], end="")
    else:
        print(json.dumps(r, indent=2))
    return 0 if r.get("ok") else 1


if __name__ == "__main__":
    sys.exit(main())
