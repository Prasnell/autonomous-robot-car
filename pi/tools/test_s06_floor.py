#!/usr/bin/env python3
"""Laptop-level test for s06_floor.py and the floor rows of check_s06.py against the fake ESP32, wheels down
(obstacles get closer as the car drives). No hardware.

The prompts are answered by a script: tape readings as if the car did exactly what it was told, boxes and objects
put into the fake's scene at the distance asked for.

  full session   every floor row PASS but Tier 0 at med and fast, SKIPPED on purpose with the reason (exit_criteria
                 floor_only tier0_presets: creep and slow), exit 0, grids saved
  setback        the 50 mm setback typed in f_setup: f_dock sends UNTIL 125 (front-most point at 75 mm), f_until
                 and f_tier0 judged at the front-most point (250 and 85 mm); a DOCK sent as the old UNTIL 60 FAILs
  failures       --from f_drive (car measurements carried from the first run), DRIVE run2 40 mm long, Tier 0
                 front-most gap 60 mm at slow: those rows FAIL, the session carries on after the DRIVE and stops
                 after slow, med and fast SKIPPED on purpose, f_dock never runs
  default        --from f_until with no earlier run: the wheel set's setback (the fake's set A: 50), UNTIL 125, PASS
  set C          fw 2.4.5-wheelc, set C saved and calibrated (as after wheel_trial.py --set C), mounted: the whole
                 session with 59 typed in f_setup: UNTIL 134, f_until and f_tier0 judged at 241 and 76 mm, every row
                 PASS but med and fast SKIPPED (and creep speed, ARC and the square: the fake's set C motor);
                 --from f_until with nothing typed: 59 from wheels.yaml, UNTIL 134
  set C, no cal  set C saved but not calibrated: a WARNING, asked; n stops the session before any check
  old firmware   HELLO fw 2.0.9: STOP before any check

Run: python3 pi/tools/test_s06_floor.py   (about 4 minutes)
"""

import math
import sys
import tempfile
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import check_s06  # noqa: E402
import s06_floor  # noqa: E402
import sim.fake_esp32 as fe  # noqa: E402
from robot import wheels  # noqa: E402

failures = []
CR = check_s06.load_criteria()
SETUP = {"side_spacing": 180, "front_spacing": 150, "rear_spacing": 150, "length": 238, "width": 225,
         "tof_setback": 50, "tof_side": 0, "pivot_ahead": 205, "wheelbase": 172.5}      # the car, 2026-10-24


def check(label, ok, detail=""):
    print(f"[{'ok' if ok else 'WRONG'}] {label}" + (f": {detail}" if detail else ""))
    if not ok:
        failures.append(label)


def scripted(fake, numbers=None, setup=None):
    setup = setup or SETUP
    placed = []

    def clear(t):
        for o in placed:
            fake.scene.obstacles.remove(o)
            fake.scene.obstacles.append((o[0], t, *o[2:]))
        placed.clear()

    def ask(prompt, key):
        print(prompt + " <" + key + ">")
        t = time.monotonic() - fake.t0
        if key.startswith("obj:") or key.startswith("box:"):
            clear(t)
            mm = int(key.split(":")[-1])
            cols = (3, 4) if key.startswith("obj:") and key.split(":")[1] != "box" else (2, 5)
            o = (t, 1e9, mm, *cols)
            fake.scene.obstacles.append(o)
            placed.append(o)
            time.sleep(0.3)
        elif key in ("obj_off", "box_off"):
            clear(t)
            time.sleep(0.3)
        if key.startswith("num:"):
            q = key[4:]
            if q in (numbers or {}):
                v = numbers[q]
                return str(v.pop(0) if isinstance(v, list) and len(v) > 1 else v[0] if isinstance(v, list) else v)
            if q == "battery":
                return "12.1"
            if q in setup:
                return str(setup[q])
            if q.endswith("_travel"):
                return "1000"
            if q.endswith("_gap"):                  # box face to the front-most point: ToF now less the setback
                return str(round(fake.center - setup["tof_setback"]))
            if q == "square_x":
                return "0"
            return "300"                            # every line A reading: the car square to line A
        if key.startswith("yn:"):
            return str((numbers or {}).get(key, "y"))
        if key.startswith("reenter:"):              # a FAIL: measure a reading again? (default: keep them)
            v = (numbers or {}).get(key, "")
            return str(v.pop(0) if isinstance(v, list) and v else v if not isinstance(v, list) else "")
        return ""
    return ask


# Set C on the fake as after wheel_trial.py --set C: saved, calibrated (its true ticks/mm and the ticks/deg of its true
# 104 mm half-track), mounted, on firmware 2.4.5-wheelc.
SET_C = dict(fw="2.4.5-wheelc-fake", mounted="C",
             flash={"set": "C", "tC": fe.TRUE_TPM["C"],
                    "dC": fe.TRUE_TPM["C"] * fe.TRUE_HALF_TRACK_MM["C"] * math.pi / 180})
SETUP_C = dict(SETUP, tof_setback=59, pivot_ahead=212)


def session(extra=(), numbers=None, runs=None, fake_kw=None, setup=None):
    fake = fe.FakeEsp32(fe.Scene(wheels_up=False), **(fake_kw or {}))
    try:
        before = set(Path(runs).glob("*-s06floor"))
        rc = s06_floor.main(["--port", fake.port, *extra], ask=scripted(fake, numbers, setup), runs_dir=runs,
                            power=lambda: {"throttled": "0x0", "ext5v": "4.88"})
        new = sorted(set(Path(runs).glob("*-s06floor")) - before)
        new = new[-1] if new else sorted(Path(runs).glob("*-s06floor"))[-1]     # --resume: the run it carried on
    finally:
        fake.close()
        wheels.set_active(wheels.BASE_SET)      # the bridge set it from HELLO; the next session starts clean
    text = (new / "bridge.log").read_text()
    return rc, check_s06.analyze(text, CR), new


def rows(rep, prefix):
    return [r for r in rep.rows if r.name.startswith(prefix)]


def test_setup_reenter_resume():
    """2026-12-05: f_setup shows the saved measurements (Enter accepts), a FAIL offers to measure a reading again, and
    --resume carries on a stopped run in its own log."""
    keys = [k for k, _ in check_s06.SETUP_KEYS]
    with tempfile.TemporaryDirectory() as runs:
        order = ["f_power", "f_setup", "f_tier0"]
        enter = {k: "" for k in keys}
        rc, rep, d = session(["--only", ",".join(order)], numbers=dict(enter, slow_gap=[40, 95],
                             **{"reenter:f_tier0": ["1"]}), runs=runs)
        text = (d / "bridge.log").read_text()
        saved = s06_floor.saved_setup(wheels.BASE_SET)
        got = check_s06.setup_values(check_s06.s05.parse_log(text))
        check("f_setup: Enter accepts each saved value (car.yaml, wheels.yaml for the set), logged src=saved",
              all(got.get(k) == float(saved[k]) for k in keys) and text.count("src=saved") == len(keys),
              f"{got} {saved}")
        det = {r.name: r for r in rows(rep, "floor Tier 0")}
        slow = det.get("floor Tier 0 at slow (275 mm/s)")
        check("a Tier 0 gap typed wrong (40, FAIL) measured again (95): the session carries on and the row PASSes",
              "event=reenter id=f_tier0 q=slow_gap" in text and slow is not None and slow.status == "PASS"
              and "floor_abort" not in text and rc == 0, slow.line() if slow else "no row")

    with tempfile.TemporaryDirectory() as runs:
        rc, rep, d = session(["--only", "f_power,f_setup,f_tier0"], numbers={"slow_gap": 40}, runs=runs)
        text = (d / "bridge.log").read_text()
        check("kept the wrong reading: the session stops at f_tier0 as before", rc == 1 and "floor_abort id=f_tier0"
              in text and s06_floor.stopped_at(text) == "f_tier0", str(rc))
        rc2, rep2, d2 = session(["--resume"], runs=runs)
        text2 = (d2 / "bridge.log").read_text()
        det = {r.name: r for r in rows(rep2, "floor ")}
        ts = [int(ln.split()[0]) for ln in text2.splitlines() if ln.split() and ln.split()[0].isdigit()]
        check("--resume: the same run and log, carried on at f_tier0, time going on (monotonic)",
              d2 == d and "event=floor_resume start=f_tier0" in text2 and ts == sorted(ts), str(d2))
        check("--resume: f_tier0 judged on its newer run (PASS), f_dock ran, the car measurements carried over",
              det.get("floor Tier 0 at slow (275 mm/s)").status == "PASS"
              and det.get("floor DOCK dock1").status == "PASS"
              and det.get("floor setup: spacing of the two side points").status == "PASS",
              str({n: r.status for n, r in det.items() if "Tier 0" in n or "DOCK" in n}))


def test_set_c():
    with tempfile.TemporaryDirectory() as runs:
        rc, rep, d = session(runs=runs, fake_kw=SET_C, setup=SETUP_C)
        fl = rows(rep, "floor ")
        for r in fl:
            print(r.line())
        text = (d / "bridge.log").read_text()
        det = {r.name: r.detail for r in fl}
        # The fake's set C motor turns the wheels at set A's rate per PWM with no added load, so its running PWM floor
        # (150 + set C's 8) already gives about 160 mm/s: creep (130) runs fast, and so does ARC's inner wheel in its
        # final ramp, which widens the arc into the wheel travel cap. A limit of the fake, not of the Pi side; the
        # floor session measures the real car (f_speed, f_arc). Its TURN at slow ends 3 to 4 deg past the angle on set C
        # (the body pivots about 1.75 x as fast for the same wheel speed, so it coasts further), and four of them put
        # the 1 m square just over its 5% (f_turn still passes, within 5 deg).
        fake_limited = ("floor speed creep", "floor ARC 500 -90 slow", "floor square")
        bad = [r.line() for r in fl if r.status != "PASS" and not check_s06.planned_skip(r)
               and not r.name.startswith(fake_limited)]
        check("set C: fw 2.4.5-wheelc accepted, the whole session on set C's calibration: every row PASS but Tier 0 "
              "at med and fast (SKIPPED on purpose) and the fake's creep speed, ARC and square (its motor model)",
              not bad and "fw=2.4.5-wheelc-fake" in text and "event=wheel_set ws=C " in text, "; ".join(bad[:3]))
        check("set C: no move refused as uncalibrated", " REJ " not in text.replace("REJ busy", ""))
        check("set C, 59 typed in f_setup: f_dock sends UNTIL 134 creep 600 twice (front tyres at 75 mm)",
              text.count(" UNTIL 134 creep 600") == 2 and "UNTIL 134 creep = 75 + the 59 mm setback (f_setup)"
              in det.get("floor DOCK dock1", ""), det.get("floor DOCK dock1"))
        check("set C: f_until judged at the tyres: 300 - 59 = 241", "front-most gap 241 +/- "
              in det.get("floor UNTIL 300 slow toward a box", ""), det.get("floor UNTIL 300 slow toward a box"))
        check("set C: f_tier0 judged at the tyres: at least 135 - 59 = 76",
              "front-most gap 76 or more" in det.get("floor Tier 0 at creep (130 mm/s)", ""),
              det.get("floor Tier 0 at creep (130 mm/s)"))

    with tempfile.TemporaryDirectory() as runs:            # nothing to carry over: wheels.yaml's setback
        rc, rep, d = session(["--from", "f_until"], runs=runs, fake_kw=SET_C, setup=SETUP_C)
        text = (d / "bridge.log").read_text()
        det = {r.name: r for r in rows(rep, "floor ")}
        dock = det.get("floor DOCK dock1")
        check("set C, nothing typed or carried over: the setback is set C's 59 from wheels.yaml (HELLO wheels=C), "
              "UNTIL 134, f_until, f_tier0 (creep, slow) and f_dock PASS",
              text.count(" UNTIL 134 creep 600") == 2 and dock and dock.status == "PASS"
              and "(wheel set C)" in dock.detail and "setback=59 " in text
              and all(r.status == "PASS" or check_s06.planned_skip(r) for n, r in det.items()
                      if n.startswith(("floor UNTIL", "floor Tier 0", "floor DOCK"))),
              dock.detail if dock else "no row")

    with tempfile.TemporaryDirectory() as runs:
        nocal = dict(SET_C, flash={"set": "C"})
        rc, rep, d = session(["--only", "f_power,f_dock"], {"yn:uncalibrated": "n"}, runs=runs, fake_kw=nocal,
                             setup=SETUP_C)
        text = (d / "bridge.log").read_text()
        check("set C not calibrated: WARNING, asked, n stops the session before any check (exit 1, no move)",
              rc == 1 and "q=uncalibrated ok=n" in text and "event=check_start" not in text
              and " UNTIL " not in text and "wcal=0" in text, str(rc))

    with tempfile.TemporaryDirectory() as runs:
        rc, rep, d = session(["--only", "f_power"], runs=runs, fake_kw={"fw": "2.0.9-old"})
        text = (d / "bridge.log").read_text()
        check("firmware older than fw_min (2.0.9): STOP before any check, exit 1",
              rc == 1 and "event=floor_abort id=fw" in text and "event=check_start" not in text, str(rc))


def main():
    with tempfile.TemporaryDirectory() as runs:
        rc, rep, d = session(runs=runs)
        fl = rows(rep, "floor ")
        for r in fl:
            print(r.line())
        bad = [r.line() for r in fl if r.status != "PASS" and not check_s06.planned_skip(r)]
        check("full session: exit 0, every floor row PASS but the planned skips", rc == 0 and not bad,
              "; ".join(bad[:3]))
        sk = {r.name: r for r in fl if r.status == "SKIPPED"}
        check("full session: Tier 0 at med and fast SKIPPED on purpose, with the reason; creep and slow PASS",
              set(sk) == {"floor Tier 0 at med (420 mm/s)", "floor Tier 0 at fast (555 mm/s)"}
              and all("with the arm on" in r.detail for r in sk.values())
              and {r.name: r.status for r in fl if r.name.startswith("floor Tier 0 at")}.get(
                  "floor Tier 0 at slow (275 mm/s)") == "PASS"
              and "event=phase id=f_tier0 name=med" not in (d / "bridge.log").read_text(), str(list(sk)))
        check("full session: grids saved", (d / "floor_grids.json").exists())
        check("full session: 12 floor checks judged", all(not r.name.startswith("floor f_") for r in fl))
        box = [r for r in fl if r.name == "floor grids: box at 200 mm"]
        check("box at 200 mm: the 80% rule flags zones", box and "zones (rows" in box[0].detail,
              box[0].detail if box else "no row")
        det = {r.name: r.detail for r in fl}
        text = (d / "bridge.log").read_text()
        check("setback 50 typed in f_setup: f_dock sends UNTIL 125 creep 600 (front-most point at 75 mm), twice",
              text.count(" UNTIL 125 creep 600") == 2 and " UNTIL 60 " not in text
              and "UNTIL 125 creep = 75 + the 50 mm setback (f_setup)" in det.get("floor DOCK dock1", ""),
              det.get("floor DOCK dock1"))
        check("f_until judged at the front-most point: 300 - 50 = 250 by tape",
              "front-most gap 250 +/- " in det.get("floor UNTIL 300 slow toward a box", ""),
              det.get("floor UNTIL 300 slow toward a box"))
        check("f_tier0 judged at the front-most point: at least 135 - 50 = 85",
              "front-most gap 85 or more" in det.get("floor Tier 0 at creep (130 mm/s)", ""),
              det.get("floor Tier 0 at creep (130 mm/s)"))
        old = check_s06.analyze(text.replace(" UNTIL 125 creep 600", " UNTIL 60 creep 600"), CR)
        st = {r.name: r.status for r in rows(old, "floor DOCK")}
        check("a DOCK aimed at the old UNTIL 60 (5 mm setback) FAILs even with the gap in range",
              st == {"floor DOCK dock1": "FAIL", "floor DOCK dock2": "FAIL"}, str(st))
        check("dock_center: 75 + setback (125 for 50, 105 for 30)",
              (check_s06.dock_center(50), check_s06.dock_center(30)) == (125, 105))

        rc, rep, d = session(["--from", "f_drive"], {"run2_travel": 1040, "slow_gap": 60}, runs=runs)
        st = {r.name: r.status for r in rows(rep, "floor ")}
        check("failures: DRIVE run2 distance FAIL, run1 PASS",
              st.get("floor DRIVE 1000 slow run2: distance") == "FAIL"
              and st.get("floor DRIVE 1000 slow run1: distance") == "PASS")
        check("failures: headings judged with the carried car measurements",
              st.get("floor DRIVE 1000 slow run1: heading") == "PASS", str(st.get("floor DRIVE 1000 slow run1: heading")))
        check("failures: the session carried on after the DRIVE FAIL (TURN judged)",
              st.get("floor TURN 90 slow") == "PASS")
        check("failures: Tier 0 creep PASS, slow FAIL, med and fast SKIPPED on purpose, then stopped",
              [st.get(f"floor Tier 0 at {n} ({v} mm/s)") for n, v in check_s06.FLOOR_PRESETS]
              == ["PASS", "FAIL", "SKIPPED", "SKIPPED"] and st.get("floor f_dock") == "NOT RUN" and rc == 1,
              str([st.get(f"floor Tier 0 at {n} ({v} mm/s)") for n, v in check_s06.FLOOR_PRESETS]))

    with tempfile.TemporaryDirectory() as runs:            # the calibration day's order (2026-10-30)
        order = ["f_power", "f_setup", "f_tier0", "f_turn", "f_drive", "f_dock", "f_square", "f_power_end"]
        rc, rep, d = session(["--only", ",".join(order)], runs=runs)
        text = (d / "bridge.log").read_text()
        starts = [ln.split("id=")[1].split()[0] for ln in text.splitlines() if "event=check_start" in ln]
        check("--only: just those checks, in that order", starts == order, str(starts))
        check("--only: exit 0 with only those judged (f_grids, f_speed, f_arc, f_until not run, not counted)",
              rc == 0, str(rc))
        evts = [ln for ln in text.splitlines() if " RX EVT " in ln and " hs=gyro " in ln]
        check("--only: the moves ran on the gyro (EVT hs=gyro: 3 TURNs, 2 DRIVEs, 8 square moves at least)",
              len(evts) >= 13 and " TURN 90 slow" in text, f"{len(evts)} EVTs with hs=gyro")

    with tempfile.TemporaryDirectory() as runs:
        rc, rep, d = session(["--from", "f_until"], runs=runs)
        fl = rows(rep, "floor ")
        det = {r.name: r for r in fl}
        text = (d / "bridge.log").read_text()
        dock = det.get("floor DOCK dock1")
        check("no f_setup and nothing to carry over: the wheel set's 50 mm (the fake's set A), UNTIL 125, f_until, "
              "f_tier0 (creep, slow) and f_dock PASS",
              text.count(" UNTIL 125 creep 600") == 2 and dock and dock.status == "PASS"
              and "(wheel set A)" in dock.detail
              and all(r.status == "PASS" or check_s06.planned_skip(r) for n, r in det.items()
                      if n.startswith(("floor UNTIL", "floor Tier 0", "floor DOCK"))),
              dock.detail if dock else "no row")

    with tempfile.TemporaryDirectory() as runs:            # 2026-10-31: 393 typed for a real -60
        order = ["f_power", "f_setup", "f_square", "f_power_end"]
        rc, rep, d = session(["--only", ",".join(order)], numbers={"square_x": 393}, runs=runs)
        text = (d / "bridge.log").read_text()
        rech = [ln for ln in text.splitlines() if "q=square_recheck" in ln]
        rc2, rep2, d2 = session(["--only", ",".join(order)], runs=runs)
        text2 = (d2 / "bridge.log").read_text()
        check("square: a tape x 393 with the pose near 0 (over 300 apart) is shown and asked again before it is "
              "recorded (confirmed here); a reading near the pose is not",
              len(rech) == 1 and "ok=y" in rech[0] and "q=square_recheck" not in text2, f"{rech}")

    test_set_c()
    test_setup_reenter_resume()
    print("\nALL TESTS PASSED" if not failures else f"\nFAILED: {failures}")
    return 1 if failures else 0


if __name__ == "__main__":
    sys.exit(main())
