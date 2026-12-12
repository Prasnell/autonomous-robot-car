#!/usr/bin/env python3
"""Tests for robotd and check_s07 against the fake ESP32 (pi/sim/fake_esp32.py). No hardware.

  clean      short exercise run: every stage 07 criterion passes (with short-run thresholds)
  obstacle   something 100 mm ahead mid-run: Tier 0 stops, check_s07 fails "no Tier 0"
  watchdog   the Pi TX wire "pulled" for 1 s: robotd latches, stays IDLE, still shuts down cleanly
  sigterm    robotd as its own process, stopped with SIGTERM: clean shutdown
  serial     the fake disappears mid-run: robotd latches serial_error and exits without crashing
  events     a subscriber gets robotd's events; one that never reads does not slow robotd down
  silent     2026-12-06: the fake frozen (hung or in reset, nothing in or out) for 12 s: esp32_silent within about
             0.5 s of the last line, latched, said again after 10 s, esp32_back when it talks again, clean shutdown
  imu        stage 04: the pose filter's heading source follows ST hs (gyro once the IMU is ok, encoder while it
             fails), EVT 0 IMU is logged and never latches

Run: python3 pi/test_robotd.py   (about 2 minutes)
"""

import os
import signal
import re
import subprocess
import sys
import tempfile
import threading
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(HERE / "tools"))
import check_s07  # noqa: E402
import robotd  # noqa: E402
from sim.fake_esp32 import FakeEsp32, Scene  # noqa: E402

# Every robotd these tests start: no voice and the volume left alone, whatever ROBOT_SPEAKER_VOLUME says. robotd's
# default (--voice auto, --volume 80) would set the real USB speaker to 80% (it did on 2026-10-31, in quiet hours).
QUIET = ["--voice", "off", "--volume", "-1"]

failures = []
CR = check_s07.load_criteria()
CR.update(run_minutes=0.35, min_cycles=1)


def check(label, ok, detail=""):
    print(f"[{'ok' if ok else 'WRONG'}] {label}" + (f": {detail}" if detail else ""))
    if not ok:
        failures.append(label)


def rows(rep):
    return {n: (ok, d) for n, ok, d in rep.rows}


def run_robotd(fake, runs, minutes=0.4, during=None):
    if during:
        during(fake)
    code = robotd.main(["--port", fake.port, "--minutes", str(minutes), "--exercise", *QUIET], runs_dir=runs,
                       stop_event=threading.Event())
    run_dir = next(Path(runs).glob("*-s07"))
    return code, run_dir, check_s07.analyze_dir(run_dir, CR)


def test_clean():
    with tempfile.TemporaryDirectory() as runs:
        fake = FakeEsp32()
        code, run_dir, rep = run_robotd(fake, runs)
        fake.close()
    print(rep.text())
    # outside a git checkout (a plain copy of the repo) robotd has no commit to record: only that row may fail then
    no_git = subprocess.run(["git", "-C", str(HERE), "rev-parse", "HEAD"], capture_output=True).returncode != 0
    passed = rep.passed or (no_git and all(ok or (name == "run metadata" and detail.endswith("missing git_pi"))
                                           for name, ok, detail in rep.rows))
    check("clean run: exit 0 and ALL PASS" + (" (no git checkout: the commit row excused)" if no_git else ""),
          code == 0 and passed)


def test_obstacle():
    with tempfile.TemporaryDirectory() as runs:
        fake = FakeEsp32(Scene(obstacles=[(8.0, 11.0, 100, 2, 5)]))
        code, run_dir, rep = run_robotd(fake, runs)
        fake.close()
    r = rows(rep)
    check("obstacle: Tier 0 criterion fails", not r["no Tier 0 stops (ToF clear)"][0], r["no Tier 0 stops (ToF clear)"][1])
    check("obstacle: the link itself still passes", r["link: no lost or unanswered lines"][0],
          r["link: no lost or unanswered lines"][1])


def test_watchdog():
    def pull(fake):
        threading.Timer(8.0, lambda: setattr(fake, "pulled", True)).start()
        threading.Timer(9.0, lambda: setattr(fake, "pulled", False)).start()
    with tempfile.TemporaryDirectory() as runs:
        fake = FakeEsp32()
        code, run_dir, rep = run_robotd(fake, runs, during=pull)
        fake.close()
        rlog = (run_dir / "robotd.log").read_text()
    r = rows(rep)
    check("watchdog: robotd exits 2 (latched)", code == 2, f"exit {code}")
    check("watchdog: latched why=watchdog in robotd.log", "latched why=watchdog" in rlog)
    check("watchdog: no faults criterion fails", not r["no faults"][0], r["no faults"][1])
    check("watchdog: shutdown still clean", r["clean shutdown"][0], r["clean shutdown"][1])


def test_no_remote_after_latch():
    """After a watchdog trip the only MODE REMOTE in bridge.log is the one at start."""
    def pull(fake):
        threading.Timer(5.0, lambda: setattr(fake, "pulled", True)).start()
        threading.Timer(6.0, lambda: setattr(fake, "pulled", False)).start()
    with tempfile.TemporaryDirectory() as runs:
        fake = FakeEsp32()
        run_robotd(fake, runs, minutes=0.25, during=pull)
        fake.close()
        log = next(Path(runs).glob("*-s07/bridge.log")).read_text()
    n = sum(1 for l in log.splitlines() if " TX " in l and l.endswith("MODE REMOTE"))
    vel_after = any(" TX " in l and " VEL " in l for l in log.split("EVT 0 WATCHDOG", 1)[-1].splitlines())
    check("latched: one MODE REMOTE in the whole run, no VEL after the trip", n == 1 and not vel_after,
          f"{n} MODE REMOTE, VEL after trip: {vel_after}")


def test_sigterm():
    with tempfile.TemporaryDirectory() as tmp:
        link = os.path.join(tmp, "esp")
        fake = FakeEsp32(link=link)
        env = dict(os.environ, HOME=tmp)          # robotd writes to ~/runs: keep it in the temp folder
        p = subprocess.Popen([sys.executable, str(HERE / "robotd.py"), "--port", link, "--exercise", *QUIET],
                             env=env, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
        time.sleep(8)
        p.send_signal(signal.SIGTERM)
        out, _ = p.communicate(timeout=15)
        fake.close()
        run_dir = next(Path(tmp, "runs").glob("*-s07"))
        r = rows(check_s07.analyze_dir(run_dir, CR))
    check("SIGTERM: exit 0", p.returncode == 0, out.strip().splitlines()[-1] if out.strip() else "")
    check("SIGTERM: clean shutdown", r["clean shutdown"][0], r["clean shutdown"][1])


def test_serial_loss():
    with tempfile.TemporaryDirectory() as runs:
        fake = FakeEsp32()
        threading.Timer(6.0, fake.close).start()
        code, run_dir, rep = run_robotd(fake, runs, minutes=0.25)
        rlog = (run_dir / "robotd.log").read_text()
    check("serial loss: latched serial_error, no crash", "latched why=serial_error" in rlog and code == 2,
          f"exit {code}")
    check("serial loss: shutdown recorded as not clean", "shutdown clean=0" in rlog)


def test_events():
    subs = {}

    def setup(d):
        subs["reader"] = d.subscribe()
        subs["stuck"] = d.subscribe(maxsize=1)     # never read: fills after one event
        subs["robotd"] = d

    with tempfile.TemporaryDirectory() as runs:
        fake = FakeEsp32()
        t0 = time.monotonic()
        code = robotd.main(["--port", fake.port, "--minutes", "0.25", "--exercise", *QUIET], runs_dir=runs,
                           stop_event=threading.Event(), setup=setup)
        took = time.monotonic() - t0
        fake.close()
    got = []
    while not subs["reader"].empty():
        got.append(subs["reader"].get_nowait())
    names = [e["event"] for e in got]
    check("events: subscriber sees start, serial_open, mode, connected, steps and shutdown in order",
          names[:4] == ["start", "serial_open", "mode", "connected"] and "step" in names and names[-1] == "shutdown"
          and all("t_pi" in e for e in got), f"{len(got)} events, first {names[:4]}, last {names[-1:]}")
    check("events: a stuck subscriber drops events, robotd finishes on time",
          code == 0 and subs["robotd"].events_dropped > 0 and took < 25,
          f"dropped {subs['robotd'].events_dropped}, run took {took:.1f} s")


def test_imu():
    with tempfile.TemporaryDirectory() as runs:
        fake = FakeEsp32(Scene(imu_fails=[(5.0, 5.5)]))
        holder = {}
        code = robotd.main(["--port", fake.port, "--minutes", "0.16", *QUIET], runs_dir=runs, stop_event=threading.Event(),
                           setup=lambda d: holder.setdefault("d", d))
        fake.close()
        rlog = next(Path(runs).glob("*/robotd.log")).read_text()
    lines = [l.split(" ", 1)[1] for l in rlog.splitlines() if " heading_source " in l or " imu " in l]
    srcs = [l.split("src=")[1].split()[0] for l in lines if l.startswith("heading_source")]
    check("imu: heading source gyro once the IMU is ok, encoder while it fails, gyro again", srcs == ["gyro", "encoder", "gyro"],
          str(lines))
    check("imu: EVT 0 IMU logged (bias_ready, reads, recovered), robotd not latched, exit 0",
          [l.split("why=")[1].split()[0] for l in lines if l.startswith("imu ")] == ["bias_ready", "reads", "recovered"]
          and " latched why=" not in rlog and code == 0, f"exit {code}")
    check("imu: robotd's pose filter ends on gyro", holder["d"].posefilter.heading_source == "gyro")


def test_silent():
    from robot import voice
    with tempfile.TemporaryDirectory() as runs:
        fake = FakeEsp32()
        threading.Timer(5.0, lambda: setattr(fake, "frozen", True)).start()
        threading.Timer(17.0, lambda: setattr(fake, "frozen", False)).start()
        code = robotd.main(["--port", fake.port, "--minutes", "0.38", *QUIET], runs_dir=runs,
                           stop_event=threading.Event())
        fake.close()
        run_dir = next(Path(runs).glob("*/robotd.log")).parent
        rlog = (run_dir / "robotd.log").read_text().splitlines()
        blog = (run_dir / "bridge.log").read_text().splitlines()
    ev = [l for l in rlog if " esp32_silent " in l]
    t_ev = int(ev[0].split()[0]) if ev else None
    rx_before = [int(l.split()[0]) for l in blog if " RX " in l and t_ev is not None and int(l.split()[0]) < t_ev]
    gap = t_ev - rx_before[-1] if ev and rx_before else None
    check("silent: esp32_silent logged 500 to 800 ms after the last ESP32 line", gap is not None and 500 < gap <= 800,
          f"gap {gap} ms")
    check("silent: latched why=esp32_silent, exit 2", any("latched why=esp32_silent" in l for l in rlog) and code == 2,
          f"exit {code}")
    check("silent: said again after 10 s (again=1), not more often",
          len(ev) == 2 and "again=1" in ev[1] and 9500 <= int(ev[1].split()[0]) - t_ev <= 10600, str(ev))
    check("silent: esp32_back once lines come again", any(" esp32_back " in l for l in rlog))
    check("silent: still a clean shutdown", any("shutdown clean=1" in l for l in rlog))
    p = voice.phrase_for({"event": "esp32_silent"})
    check("silent: the phrase, urgent", p == ("Motor controller not responding, cut power.", "esp32_silent", True), str(p))
    check("silent: the latch itself says nothing more", voice.phrase_for({"event": "latched", "why": "esp32_silent"}) is None)


def speaker_volume():
    """The real USB speaker's playback volume as amixer prints it (read only), or None with no speaker."""
    from robot import voice
    card = voice.usb_audio_card()
    if card is None:
        return None
    try:
        r = subprocess.run(["amixer", "-c", str(card), "sget", "PCM"], capture_output=True, text=True, timeout=5)
    except (OSError, subprocess.SubprocessError):
        return None
    return " ".join(sorted(set(re.findall(r"\[(\d+)%\]", r.stdout)))) or None


def main():
    vol0 = speaker_volume()
    test_silent()
    test_imu()
    test_events()
    test_clean()
    test_obstacle()
    test_watchdog()
    test_no_remote_after_latch()
    test_sigterm()
    test_serial_loss()
    vol1 = speaker_volume()
    check("the real speaker's volume is unchanged by these tests", vol0 == vol1, f"before {vol0}%, after {vol1}%")
    print("\nALL TESTS PASSED" if not failures else f"\nFAILED: {failures}")
    return 1 if failures else 0


if __name__ == "__main__":
    sys.exit(main())
