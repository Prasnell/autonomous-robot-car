#!/usr/bin/env python3
"""Find the USB speaker's ALSA card by name and set its volume (demo2 item 7, 2026-10-25).

The speaker comes back low after reboots and replugs, and its card number can change, so this finds it by name
(robot/voice.py find_speaker: ROBOT_SPEAKER, else UACDemoV10, else the first USB-Audio card) and sets its PCM level.
demo_up.sh runs it before robotd; robotd does the same at voice start (--volume).

  python3 pi/tools/speaker_volume.py                 # 80%
  python3 pi/tools/speaker_volume.py --level 65
  python3 pi/tools/speaker_volume.py --show          # print the card and level, change nothing

Prints one line: "speaker card UACDemoV10 (card 2, Jieli Technology UACDemoV1.0 ...): PCM 80%". Exit 0 when set (or
shown), 1 when no USB speaker is found or amixer fails (the line says why).
"""

import argparse
import re
import subprocess
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from robot.voice import ASOUND_CARDS, DEFAULT_VOLUME, VOLUME_CONTROLS, find_speaker, set_volume  # noqa: E402


def current(card, amixer):
    out = subprocess.run([amixer, "-c", card, "scontrols"], capture_output=True, text=True, timeout=5).stdout
    names = re.findall(r"Simple mixer control '([^']+)'", out)
    control = next((c for c in VOLUME_CONTROLS if c in names), names[0] if names else None)
    if control is None:
        return None, None
    got = re.findall(r"\[(\d+)%\]", subprocess.run([amixer, "-c", card, "sget", control], capture_output=True,
                                                   text=True, timeout=5).stdout)
    return control, int(got[0]) if got else None


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--level", type=int, default=DEFAULT_VOLUME, help=f"percent (default {DEFAULT_VOLUME})")
    ap.add_argument("--name", default=None, help="card id or name to look for (default $ROBOT_SPEAKER, else UACDemoV10)")
    ap.add_argument("--show", action="store_true", help="print the card and level only")
    ap.add_argument("--cards-file", default=str(ASOUND_CARDS), help=argparse.SUPPRESS)     # tests
    ap.add_argument("--amixer", default="amixer", help=argparse.SUPPRESS)                  # tests
    a = ap.parse_args(argv)
    if not 0 <= a.level <= 100:
        ap.error("--level is a percent, 0 to 100")
    sp = find_speaker(a.name, a.cards_file)
    if sp is None:
        print("speaker: no USB speaker found (aplay -l lists the cards; is it plugged in?)")
        return 1
    card, num, desc = sp
    try:
        if a.show:
            control, pct = current(card, a.amixer)
        else:
            control, pct = set_volume(card, a.level, a.amixer)
    except (OSError, RuntimeError, subprocess.SubprocessError) as e:
        print(f"speaker card {card} (card {num}, {desc}): could not set the volume: {e}")
        return 1
    print(f"speaker card {card} (card {num}, {desc}): {control} {pct}%")
    return 0


if __name__ == "__main__":
    sys.exit(main())
