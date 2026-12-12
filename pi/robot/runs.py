"""Run folders and clocks shared by every Pi tool (docs/logging.md).

Run ID: YYYYMMDD-HHMMSS-<tag>. Folder: ~/runs/<run_id>/ with meta.json.
"""

import json
import subprocess
import time
from datetime import datetime
from pathlib import Path

RUNS_DIR = Path.home() / "runs"
REPO = Path(__file__).resolve().parents[2]


def git_commit():
    try:
        out = subprocess.run(["git", "-C", str(REPO), "describe", "--always", "--dirty"],
                             capture_output=True, text=True, timeout=5)
        return out.stdout.strip() or None
    except (OSError, subprocess.SubprocessError):
        return None


def new_run(tag, extra_meta=None, runs_dir=RUNS_DIR, frames=True):
    """Create ~/runs/<run_id>/ (and frames/), write meta.json, return (run_id, run_dir)."""
    now = datetime.now().astimezone()
    run_id = f"{now:%Y%m%d-%H%M%S}-{tag}"
    run_dir = Path(runs_dir) / run_id
    run_dir.mkdir(parents=True)
    if frames:
        (run_dir / "frames").mkdir()
    meta = {
        "schema": "meta/1",
        "run_id": run_id,
        "start_wall": now.isoformat(timespec="seconds"),
        "git_pi": git_commit(),
    }
    meta.update(extra_meta or {})
    (run_dir / "meta.json").write_text(json.dumps(meta, indent=2) + "\n")
    return run_id, run_dir


class PiClock:
    """t_pi: monotonic ms since the tool started (docs/logging.md)."""

    def __init__(self):
        self.t0 = time.monotonic()

    def ms(self):
        return int((time.monotonic() - self.t0) * 1000)
