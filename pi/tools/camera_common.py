"""Shared helpers for the stage 03 camera tools: open the camera, start a run folder.

Run IDs and folders follow docs/logging.md; the run helpers live in run_common.py.
"""

from run_common import REPO, RUNS_DIR, PiClock, git_commit, new_run  # noqa: F401
from robot.camera import DEVICE, FPS, HEIGHT, WIDTH, open_camera  # noqa: F401  (run_common put pi/ on the path)
