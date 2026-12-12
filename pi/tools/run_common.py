"""Run folders and clocks: the code lives in pi/robot/runs.py. Kept so the stage 03 and 05 tools import unchanged."""

import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from robot.runs import REPO, RUNS_DIR, PiClock, git_commit, new_run  # noqa: E402,F401


def fw_num(v):
    """'2.4.10-x' -> (2, 4, 10); unparseable -> (0,)."""
    try:
        return tuple(int(x) for x in str(v).split("-")[0].split("."))
    except ValueError:
        return (0,)


def fw_at_least(fw, want):
    """HELLO fw is want or later, by number ('2.4.5-wheelc' >= '2.1.3'); no fw is never enough."""
    return fw is not None and fw_num(fw) >= fw_num(want)
