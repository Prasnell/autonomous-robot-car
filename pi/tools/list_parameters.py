#!/usr/bin/env python3
"""Write docs/parameters.md: every tunable, read from where it lives (one home per number, decided 2026-11-01).

Sources, and how a change takes effect:
  pi/config/go_home.yaml           next go_home (robotd reads it at every call)
  pi/config/navigation.yaml        next semantic go_to_landmark or go_home
  pi/config/teleop.yaml            next joystick Start (robotd reads it at every teleop_start)
  pi/config/mapping.yaml           next Start mapping or Panorama here (robotd reads it at both)
  pi/config/*.yaml (the others)    restart robotd (read at start); exit_criteria.yaml: the next checker run;
                                   landmark_review.yaml: restart the review page
  firmware/robot_v21/config.h      re-flash the ESP32
  ESP32 flash (WHEELS CAL / YAW)   a protocol command, saved in flash, used at once
  robotd / demo_up command line    restart robotd (demo_down, demo_up)
  Python module constants          code change, then restart robotd

The doc holds no number of its own: run this after changing any source. Run: python3 pi/tools/list_parameters.py
"""

import ast
import re
import sys
from pathlib import Path

REPO = Path(__file__).resolve().parents[2]
OUT = REPO / "docs" / "parameters.md"

YAMLS = [  # (file, takes effect)
    ("pi/config/go_home.yaml", "next go_home"),
    ("pi/config/navigation.yaml", "next semantic go_to_landmark or go_home"),
    ("pi/config/teleop.yaml", "next joystick Start"),
    ("pi/config/mapping.yaml", "next Start mapping, Panorama here, Finish or map_session.py run"),
    ("pi/config/labeling.yaml", "next label_session.py run or rebuild"),
    ("pi/config/map_video.yaml", "next render_map_video.py"),
    ("pi/config/label_zones.yaml", "next label_session.py run or rebuild"),
    ("pi/config/car.yaml", "restart robotd"),
    ("pi/config/wheels.yaml", "restart robotd"),
    ("pi/config/tof_correction.yaml", "restart robotd"),
    ("pi/config/tags.yaml", "restart robotd"),
    ("pi/config/pose_filter.yaml", "restart robotd"),
    ("pi/config/vision.yaml", "restart robotd; find_ball settings at next request"),
    ("pi/config/voice.yaml", "restart robotd"),
    ("pi/config/landmark_review.yaml", "restart landmark_review.py"),
    ("pi/config/exit_criteria.yaml", "next checker run"),
]
PY_MODULES = ["pi/robotd.py", "pi/robot/car.py", "pi/robot/gohome.py", "pi/robot/gototag.py", "pi/robot/pathfollow.py",
              "pi/robot/posefilter.py", "pi/robot/liftwatch.py", "pi/robot/approach.py", "pi/robot/obstacles.py", "pi/robot/tagloop.py",
              "pi/mcp_server.py", "pi/voice_adapter.py", "pi/tools/snap.py",
              "pi/robot/teleop.py", "pi/robot/camera.py", "pi/robot/pihealth.py", "pi/robot/voice.py", "pi/tools/joystick.py"]
FW = "firmware/robot_v21/config.h"
DEMO_UP = ("pi/tools/demo_up.sh", r'^(MAX_SPEED|TAGS|VOLUME|QUIET)=(\S+)\s*(?:#\s*(.*))?$')

# Keys may start with a digit (session ids such as 20261115-090100); a quoted value may hold '#' (colours).
LINE = re.compile(r'^(\s*)([\w][\w -]*?):\s*(\'[^\']*\'|"[^"]*"|[^#\n]*?)\s*(?:#\s*(.*))?$')


def cell(s):
    return (s or "").replace("|", "\\|").strip()


def yaml_rows(path):
    """(dotted key, value, comment) for every scalar line, comment continuation lines joined."""
    rows, stack = [], []
    for raw in (REPO / path).read_text().splitlines():
        if raw.lstrip().startswith("#"):
            if rows and raw.startswith(" " * 20) and raw.strip().startswith("#"):
                k, v, c = rows[-1]
                rows[-1] = (k, v, (c + " " + raw.strip().lstrip("#").strip()).strip())
            continue
        m = LINE.match(raw)
        if not m:
            continue
        ind, key, val, com = len(m.group(1)), m.group(2), m.group(3), m.group(4) or ""
        while stack and stack[-1][0] >= ind:
            stack.pop()
        if val == "":
            stack.append((ind, key))
            continue
        rows.append((".".join([k for _, k in stack] + [key]), val, com))
    return rows


def fw_rows():
    rows = []
    for raw in (REPO / FW).read_text().splitlines():
        m = re.match(r'#define\s+(\w+)\s+(.+?)\s*(?://\s*(.*))?$', raw)
        if m and not m.group(1).startswith("PIN_"):
            rows.append((m.group(1), m.group(2), m.group(3) or ""))
    return rows


def py_rows(path):
    rows = []
    for raw in (REPO / path).read_text().splitlines():
        m = re.match(r'^([A-Z][A-Z0-9_]+)\s*=\s*([^#\n]+?)\s*(?:#\s*(.*))?$', raw)
        if m and re.match(r'^[-\d(\[{.]', m.group(2)) and "Path(" not in m.group(2):
            rows.append((m.group(1), m.group(2), m.group(3) or ""))
    return rows


def robotd_args():
    """(flag, default source, help) for every add_argument in pi/robotd.py."""
    src = (REPO / "pi/robotd.py").read_text()
    out = []
    for n in ast.walk(ast.parse(src)):
        if isinstance(n, ast.Call) and getattr(n.func, "attr", "") == "add_argument" and n.args:
            flag = n.args[0].value if isinstance(n.args[0], ast.Constant) else "?"
            kw = {k.arg: k.value for k in n.keywords}
            default = ast.get_source_segment(src, kw["default"]) if "default" in kw else ""
            help_ = kw.get("help")
            help_ = help_.value if isinstance(help_, ast.Constant) else (ast.get_source_segment(src, help_) or "" if help_ else "")
            out.append((flag, default.replace("\n", " "), " ".join(str(help_).split())))
    return out


def table(rows, effect, head=("Name", "Value", "What it does")):
    out = [f"| {head[0]} | {head[1]} | {head[2]} | Takes effect |", "|---|---|---|---|"]
    out += [f"| `{cell(k)}` | `{cell(v)}` | {cell(c)} | {effect} |" for k, v, c in rows]
    return out


def main():
    md = ["# Parameters", "",
          "Every tunable, read from the file that owns it by `pi/tools/list_parameters.py` (generated: do not edit;",
          "change the source, then run the script). Text elsewhere names a setting, never its value.", "",
          "How a change takes effect: next semantic go_to_landmark (navigation.yaml); next go_home",
          "(go_home.yaml, read at every call); next joystick Start",
          "(teleop.yaml, read at every teleop_start); next Start mapping / Panorama here (mapping.yaml, read at",
          "both and at Finish mapping); restart robotd (the other",
          "Pi config files and robotd's command line, read at start); re-flash (firmware config.h); saved in flash at",
          "once (the ESP32's WHEELS commands); code change (Python module constants, then restart robotd).", ""]
    for path, effect in YAMLS:
        md += [f"## `{path}`", ""] + table(yaml_rows(path), effect) + [""]
    md += ["## ESP32 flash (set by protocol commands, docs/protocol.md)", "",
           "| Name | Set with | What it does | Takes effect |", "|---|---|---|---|",
           "| active wheel set | `WHEELS A\\|B\\|C` | which set's calibration the firmware uses (shown in HELLO, ST) | at once, saved in flash |",
           "| ticks/mm per set | `WHEELS CAL <set> <ticks/mm>` | distance, speed control, pose, Tier 0's speed | at once, saved in flash |",
           "| ticks/deg per set | `WHEELS YAW <set> <ticks/deg>` | encoder heading (fallback when the gyro is off) | at once, saved in flash |",
           "", "Current values: HELLO and ST (`tpm`, `tpd`) in any run's bridge.log.", ""]
    md += [f"## `{FW}`", ""] + table(fw_rows(), "re-flash") + [""]
    md += ["## Command line", "", "| Option | Default | What it does | Takes effect |", "|---|---|---|---|"]
    for flag, default, help_ in robotd_args():
        md.append(f"| `{cell(flag)}` (pi/robotd.py) | `{cell(default)}` | {cell(help_)} | restart robotd |")
    path, rx = DEMO_UP
    for m in re.finditer(rx, (REPO / path).read_text(), re.MULTILINE):
        md.append(f"| `{cell(m.group(1))}` ({path}) | `{cell(m.group(2))}` | {cell(m.group(3))} | restart robotd |")
    md.append("")
    for path in PY_MODULES:
        rows = py_rows(path)
        if rows:
            md += [f"## `{path}` (module constants)", ""] + table(rows, "code change") + [""]
    OUT.write_text("\n".join(md))
    print(f"wrote {OUT} ({sum(1 for ln in md if ln.startswith('| `'))} parameters)")
    return 0


if __name__ == "__main__":
    sys.exit(main())
