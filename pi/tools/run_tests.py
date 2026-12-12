#!/usr/bin/env python3
"""Run every offline test file one at a time (the fake ESP32 suites are timing-sensitive: never in parallel).

No hardware, no network, no model: the strategist end-to-end scripts (test_strategist_*.sh) call Claude Code and are
left out. Run from anywhere with the robot venv's Python (see README.md):

    python3 pi/tools/run_tests.py            every file
    python3 pi/tools/run_tests.py nav lift   only files whose name contains one of the words

Exit status 0 when every file passes."""
import os
import subprocess
import sys
import time
from pathlib import Path

PI = Path(__file__).resolve().parent.parent
SKIP = {'test_strategist_e2e.sh', 'test_strategist_boxes.sh'}
TIMEOUT_S = 900


def files():
    out = sorted(PI.glob('test_*.py')) + sorted(PI.glob('sim/test_*.py')) + sorted(PI.glob('tools/test_*.py'))
    out += sorted(p for p in PI.glob('tools/test_*.sh') if p.name not in SKIP)
    return out


def main(argv):
    picked = [f for f in files() if not argv or any(w in f.name for w in argv)]
    failed = []
    # the shell tests call python3: make that this venv's Python, not the system's
    env = {**os.environ, 'PATH': os.path.dirname(sys.executable) + os.pathsep + os.environ.get('PATH', '')}
    for f in picked:
        cmd = ['bash', str(f)] if f.suffix == '.sh' else [sys.executable, str(f)]
        t0 = time.time()
        try:
            r = subprocess.run(cmd, cwd=PI, capture_output=True, text=True, timeout=TIMEOUT_S, env=env)
            ok, tail = r.returncode == 0, (r.stdout + r.stderr).strip().splitlines()[-40:]
        except subprocess.TimeoutExpired:
            ok, tail = False, [f'timed out after {TIMEOUT_S} s']
        print(f"{'PASS' if ok else 'FAIL'} {f.relative_to(PI.parent)} ({time.time() - t0:.0f} s)", flush=True)
        if not ok:
            failed.append(f)
            print('    ' + '\n    '.join(tail), flush=True)
    print(f'{len(picked) - len(failed)} of {len(picked)} files passed')
    return 1 if failed else 0


if __name__ == '__main__':
    sys.exit(main(sys.argv[1:]))
