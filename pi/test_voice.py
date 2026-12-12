#!/usr/bin/env python3
"""Tests for robotd's voice (pi/robot/voice.py). No speaker needed: clips are written to wav files.

  phrases    which robotd events are announced, and how
  never      a speech engine that takes 1.5 s a phrase: robotd's event() still returns at once, the speech queue
  blocks     stays at 4, safety phrases push out the oldest, repeats within 5 s are dropped
  robotd     robotd against the fake ESP32 with the real Piper voice. An exercise run with an obstacle: wav clips
             for Remote mode, starting and finishing the exercise, Tier 0 and shutdown, valid 22050 Hz mono, and
             the stage 07 link criteria still pass. Then a run with the Pi TX wire pulled: the watchdog clip

Run: python3 pi/test_voice.py   (about 1 minute)
"""

import sys
import tempfile
import threading
import time
import wave
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(HERE / "tools"))
import check_s07  # noqa: E402
import robotd  # noqa: E402
from robot.runs import PiClock  # noqa: E402
from robot.voice import SPEECH_QUEUE, Speaker, phrase_for  # noqa: E402
from sim.fake_esp32 import FakeEsp32, Scene  # noqa: E402

failures = []


def check(label, ok, detail=""):
    print(f"[{'ok' if ok else 'WRONG'}] {label}" + (f": {detail}" if detail else ""))
    if not ok:
        failures.append(label)


def test_phrases():
    cases = [({"event": "mode", "mode": "REMOTE", "by": "robotd"}, "Remote mode. Ready."),
             ({"event": "mode", "mode": "IDLE", "by": "robotd"}, None),
             ({"event": "mode", "mode": "AUTO", "by": "esp32"}, "Auto mode."),
             ({"event": "latched", "why": "watchdog"}, "Watchdog stop."),
             ({"event": "latched", "why": "esp32_mode_change"}, "The drive board has reset."),
             ({"event": "tier0", "why": "near", "center": 120}, "Obstacle. Stopped."),
             ({"event": "tier0", "why": "stale"}, "Distance sensor stalled. Stopped."),
             ({"event": "behavior_start", "name": "go_home"}, "Heading home."),
             ({"event": "behavior_start", "name": "go_to_tag"}, "Starting go to tag."),
             ({"event": "behavior_end", "name": "go_to_tag", "result": "done"}, "Go to tag finished."),
             ({"event": "behavior_end", "name": "go_to_tag", "result": "tier0"}, "Go to tag stopped: tier0."),
             # go_home: the remote reads the result, so the car says nothing more after "Heading home."
             ({"event": "behavior_end", "name": "go_home", "result": "done"}, None),
             ({"event": "behavior_end", "name": "go_home", "result": "tier0"}, None),
             ({"event": "dock_start", "name": "go_home", "target": "home"}, None),
             ({"event": "dock_done", "name": "go_home", "gap_mm": 75}, None),
             ({"event": "dock_failed", "name": "go_home", "why": "tier0"}, None),
             # scan_360 and approach_object (2026-10-31): silent; the strategist speaks the plan, the remote the result
             ({"event": "behavior_start", "name": "scan_360"}, None),
             ({"event": "behavior_end", "name": "scan_360", "result": "done"}, None),
             ({"event": "behavior_start", "name": "approach_object", "label": "orange"}, None),
             ({"event": "dock_start", "name": "approach_object", "target": "orange"}, None),
             ({"event": "dock_done", "name": "approach_object", "gap_mm": 75}, None),
             ({"event": "behavior_end", "name": "approach_object", "result": "blocked"}, None),
             ({"event": "dock_start", "target": "red_box"}, "Docking on the red box."),
             ({"event": "dock_done", "gap_mm": 72}, "Docked, 72 millimetres away."),
             ({"event": "dock_failed", "why": "target_lost"}, "Docking failed: target lost."),
             ({"event": "shutdown", "clean": 1}, "Shutting down."),
             ({"event": "health", "sent": 10}, None), ({"event": "step", "name": "fwd"}, None)]
    bad = []
    for ev, want in cases:
        p = phrase_for(ev)
        got = p[0] if p else None
        if (want is None and got is not None) or (want is not None and (got is None or not got.startswith(want))):
            bad.append(f"{ev['event']}: {got!r}")
    check("phrases: every robotd event maps as intended", not bad, "; ".join(bad))


def test_never_blocks():
    said = []

    def slow(text, path):
        time.sleep(1.5)
        with wave.open(str(path), "wb") as w:
            w.setnchannels(1), w.setsampwidth(2), w.setframerate(22050), w.writeframes(b"\0\0" * 100)
        said.append(text)
        return 1500

    with tempfile.TemporaryDirectory() as d:
        clock = PiClock()
        rd = robotd.Robotd("none", Path(d), "test", clock)
        sp = Speaker(d, clock, play="wav", synth=slow)
        sp.start(rd.subscribe(maxsize=50))
        worst = 0.0
        evs = [("behavior_start", {"name": f"b{k}"}) for k in range(8)] + \
              [("tier0", {"why": "near"})] * 3 + [("latched", {"why": "watchdog"})]
        for name, kw in evs:
            t = time.monotonic()
            rd.event(name, **kw)
            worst = max(worst, time.monotonic() - t)
        time.sleep(0.5)
        qmax = sp.speech.qsize()
        sp.close(timeout_s=10)
        log = (Path(d) / "voice.log").read_text()
    check("never blocks: robotd.event() returns at once while speech takes 1.5 s a phrase", worst < 0.01,
          f"slowest event() {worst * 1000:.2f} ms")
    check(f"never blocks: speech queue capped at {SPEECH_QUEUE}", qmax <= SPEECH_QUEUE, f"{qmax} waiting")
    check("never blocks: Tier 0 repeats within 5 s dropped, the watchdog pushed out an older phrase",
          log.count("why=repeat") == 2 and "why=pushed_out" in log and any("Watchdog" in s for s in said),
          f"said {said}")


def robotd_voice(scene, minutes, pull_at=None):
    """robotd with --voice wav against the fake; returns exit code, run time, voice.log, clip info, check_s07 rows."""
    with tempfile.TemporaryDirectory() as runs:
        fake = FakeEsp32(scene)
        if pull_at is not None:
            threading.Timer(pull_at, lambda: setattr(fake, "pulled", True)).start()
            threading.Timer(pull_at + 1.0, lambda: setattr(fake, "pulled", False)).start()
        t0 = time.monotonic()
        code = robotd.main(["--port", fake.port, "--minutes", str(minutes), "--exercise", "--voice", "wav"],
                           runs_dir=runs, stop_event=threading.Event())
        took = time.monotonic() - t0
        fake.close()
        run_dir = next(Path(runs).glob("*-s07"))
        log = (run_dir / "voice.log").read_text()
        info = []
        for c in sorted((run_dir / "voice").glob("*.wav")):
            with wave.open(str(c)) as w:
                info.append((c.name, w.getframerate(), w.getnchannels(), w.getnframes() / w.getframerate()))
        rep = check_s07.analyze_dir(run_dir, check_s07.load_criteria())
    print(log)
    for i in info:
        print(f"  {i[0]}: {i[1]} Hz, {i[2]} ch, {i[3]:.1f} s")
    return code, took, log, info, {n: (ok, d) for n, ok, d in rep.rows}


def test_robotd_voice():
    from robot import voice
    if not (voice.PIPER_PYTHON.exists() and voice.MODELS.is_dir()):
        print(f"[skip] robotd voice runs: no Piper at {voice.PIPER_PYTHON} (install it as in the README's hardware part)")
        return
    link = "link: no lost or unanswered lines"
    code, took, log, info, r = robotd_voice(Scene(obstacles=[(8.0, 10.0, 100, 2, 5)]), 0.35)
    names = " ".join(i[0] for i in info)
    want = ["_mode.wav", "_behavior_start.wav", "_tier0.wav", "_behavior_end.wav", "_shutdown.wav"]
    check("robotd obstacle run: clips for Remote mode, exercise start, Tier 0, exercise end, shutdown",
          all(w in names for w in want), names)
    check("robotd obstacle run: clips are valid 22050 Hz mono and not empty",
          info and all(i[1] == 22050 and i[2] == 1 and i[3] > 0.3 for i in info))
    check("robotd obstacle run: link criteria still pass with the voice running", r[link][0], r[link][1])
    check("robotd obstacle run: exit 0, finished on time", code == 0 and took < 35, f"exit {code}, {took:.1f} s")

    code, took, log, info, r = robotd_voice(Scene(), 0.2, pull_at=6.0)
    names = " ".join(i[0] for i in info)
    check("robotd watchdog run: watchdog clip, exercise stopped: watchdog",
          "_latched.wav" in names and 'text="Exercise stopped: watchdog."' in log, names)
    check("robotd watchdog run: latched (exit 2), finished on time", code == 2 and took < 25,
          f"exit {code}, {took:.1f} s")


def main():
    test_phrases()
    test_never_blocks()
    test_robotd_voice()
    print("\nALL TESTS PASSED" if not failures else f"\nFAILED: {failures}")
    return 1 if failures else 0


if __name__ == "__main__":
    sys.exit(main())
