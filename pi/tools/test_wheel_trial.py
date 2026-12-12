#!/usr/bin/env python3
"""Laptop-level test for wheel_trial.py and check_trial.py against the fake ESP32 (fw 2.4.0: wheel sets, yaw per
set). No hardware.

The fake runs wheels down with a box face ahead that gets closer as the car drives. The prompts are answered by a
script that does what your hands would: "place:start" carries the car back to the start mark (the box 1600 mm from
the ToF again), tape readings are the fake's true gaps, "is set X on the car" is y, the save prompts take their
default (Enter), and the notes prompt gets a line after t1 and t4 and Enter after t2 and t3.

  set A (baseline)  flash empty, true 2.29 ticks/mm and 7.006 ticks/deg: measures both, saves nothing (default n),
                    data valid, the ripple shows no once-per-turn component
  set B (chosen)    the ESP32 still on A, set B mounted (true 2.10, estimate 2.103) with 10% spin slip and a 6%
                    once-per-turn wobble: the trial asks, sends WHEELS B, saves ticks/mm by tape about 2.10 (steps 1
                    and 3) and the slow spin's ticks/deg about 7.14 (default y), reports the slip and the wobble, the
                    gate met; the brake rows show t0, the trigger reading and that the set was calibrated
  units             the steadiness limit grows with range, the tape's curve allowance, the Corrections section of
                    wheel_decision.md kept when it is regenerated
  compare           set A, set B, B - A and the cost sentences; docs/wheel_decision.md written (to a temp file) with
                    the run IDs and the notes
  wheel stall       set B --from t2_spin, the left wheel held during the creep spin: the gate FAILs with a STALL, no
                    yaw save offered, the run goes on through t3 and t4
  med skipped       --from t4_brake with an impossible gap mark: slow is reported, med not run (SKIPPED)
  not steady        --from t4_brake with an impossible spread mark: set A FAILs the validity row, set B flags it (INFO)

Run: python3 pi/tools/test_wheel_trial.py   (about 6 minutes)
"""

import contextlib
import io
import sys
import tempfile
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import check_trial  # noqa: E402
import sim.fake_esp32 as fe  # noqa: E402
import wheel_trial  # noqa: E402
from robot import wheels  # noqa: E402

failures = []
CR = check_trial.load_criteria()
START_MM = 1600


def check(label, ok, detail=""):
    print(f"[{'ok' if ok else 'WRONG'}] {label}" + (f": {detail}" if detail else ""))
    if not ok:
        failures.append(label)


NOTES = {"note:t1_scale": "went straight, | a little wobble near the end", "note:t4_brake": "stopped well short"}


def scripted(fake, stall_on=None):
    box = []

    def true_gap():
        o = box[0]
        return o[2] - fake.travel_since(o[0]) - wheels.tof_setback_mm(fake.wheels)

    def ask(prompt, key):
        print(prompt + " <" + key + ">")
        if key.startswith("go:"):
            while fake.imu_state != "ok":           # the gyro's boot bias needs the car still
                time.sleep(0.1)
        t = time.monotonic() - fake.t0
        if key == "place:start":                    # carried back to the start mark
            for o in box:
                fake.scene.obstacles.remove(o)
            box[:] = [(t, 1e9, START_MM, 1, 6)]
            fake.scene.obstacles.append(box[0])
            time.sleep(0.3)
        elif key.startswith("num:tape"):
            return f"{true_gap():.0f}"
        elif key == stall_on:
            fake.scene.wheel_stalls.append((t + 1.0, t + 2.5, "L"))
        if key == "yn:set":
            return "y"
        return NOTES.get(key, "")                   # save prompts: Enter, the default
    return ask


def trial(ws, flash, mounted, slip=0.0, extra=(), runs=None, stall_on=None, cr=None, wobble=0.0):
    fw = "2.4.5-wheelc-fake" if ws == "C" else fe.FW     # set C needs fw 2.4.5 (WHEELS C)
    fake = fe.FakeEsp32(fe.Scene(wheels_up=False, slip=slip, wobble=wobble), flash=flash, mounted=mounted, fw=fw)
    buf = io.StringIO()
    try:
        with tempfile.TemporaryDirectory() as tmp:
            runs = runs or tmp
            before = set(Path(runs).glob("*-trial*"))
            with contextlib.redirect_stdout(buf):
                rc = wheel_trial.main(["--set", ws, "--port", fake.port, *extra], ask=scripted(fake, stall_on),
                                      runs_dir=runs, cr=cr or CR)
            new = sorted(set(Path(runs).glob("*-trial*")) - before)
            path = new[-1] / "bridge.log"
            text = path.read_text()
    finally:
        fake.close()
    return rc, check_trial.analyze(text, cr or CR), text, buf.getvalue(), path


def st(rep, part):
    return [r.status for r in rep.rows if part in r.name]


def test_units():
    lim = [round(check_trial.spread_limit({"median": d}, CR)) for d in (200, 600, 1200, 1600)]
    check("steadiness limit grows with range: 15 up close, 17 at 0.6 m, 29 at 1.2 m, 37 at 1.6 m",
          lim == [15, 17, 29, 37], str(lim))
    check("tape path: straight, no allowance", abs(check_trial.tape_path_mm(1550, 300, 0.0, CR) - 1250) < 1e-6)
    p = check_trial.tape_path_mm(1550, 300, 10.8, CR)            # B's 9 deg/m over 1.2 m
    check("tape path: a 10.8 deg curve adds a few mm (front tyres swing, chord, arc)", 1255 < p < 1265, f"{p:.1f}")
    old = "# Wheel decision\n\nold numbers\n\n## Corrections\n\n- by hand\n\n## Numbers\n\nold\n"
    new = check_trial.keep_corrections(old, "# Wheel decision\n\nnew numbers\n")
    check("regenerating wheel_decision.md keeps the hand-written Corrections section, drops the old numbers",
          "new numbers" in new and "- by hand" in new and "old numbers" not in new and new.count("## Numbers") == 0,
          new)
    check("set C geometry: the front tyres 212 mm ahead of the rear axle (by tape, wheels.yaml front_mm; setback 59); B 205",
          check_trial.front_mm(CR, "C") == 212 and check_trial.front_mm(CR, "B") == 205 and
          check_trial.front_mm(CR, None) == 205, f"{check_trial.front_mm(CR, 'C')} {check_trial.front_mm(CR, 'B')}")
    check("set C estimates: ticks/mm 1.684 (fw seed), ticks/deg 1.684 x 100 x pi / 180 = 2.939; B's unchanged",
          check_trial.estimate_tpm("C") == 1.684 and abs(check_trial.yaw_estimate(1.684, CR, "C") - 2.939) < 0.001
          and abs(check_trial.estimate_tpm("B") - 2.103) < 0.001
          and check_trial.yaw_estimate(2.09, CR, "B") == check_trial.yaw_estimate(2.09, CR), "")
    check("fw: 2.3.1 or later for A and B (2.4.4-gscale, 2.4.10 pass; 2.2.1 not), set C needs 2.4.5",
          check_trial.fw_num("2.4.10-x") > check_trial.fw_num("2.4.5-wheelc") > check_trial.fw_num("2.4.4-gscale")
          > check_trial.fw_num(CR["fw_min"]) > check_trial.fw_num("2.2.1-imu") and CR["fw_min_set"]["C"] == "2.4.5", "")
    est = check_trial.yaw_estimate(2.09, CR)
    lo, hi = CR["tpd_range_frac"]
    check("WHEELS YAW range from measured values: B's creep 4.923 and slow 5.748 (2026-10-30) both inside",
          all(est * lo <= v <= est * hi for v in (4.923, 5.748)), f"{est * lo:.3f} to {est * hi:.3f}")


def main():
    test_units()
    with tempfile.TemporaryDirectory() as runs:
        flash = {}
        rc, rep_a, text, out, path_a = trial("A", flash, "A", runs=runs)
        print(rep_a.text())
        m = rep_a.metrics
        check("set A: exit 0, baseline data valid", rc == 0 and rep_a.passed and "BASELINE DATA VALID" in out,
              rep_a.verdict())
        check("set A: only validity rows (and fw) are judged", all(r.status != "PASS" or "steady" in r.name
                                                                  or r.name.startswith("0 fw") for r in rep_a.rows),
              str([r.name for r in rep_a.rows if r.status == "PASS"]))
        check("set A: setup card printed first, SETUP lines", out.startswith("```") and out.count("SETUP:") >= 5,
              f"{out.count('SETUP:')} SETUP lines")
        check("set A: ticks/mm from the ToF within 1% of the true 2.29", m.get("tpm_tof") is not None
              and abs(m["tpm_tof"] / 2.29 - 1) < 0.01, str(m.get("tpm_tof")))
        check("set A: tape ticks/mm agrees", m.get("tpm_tape") is not None and abs(m["tpm_tape"] / 2.29 - 1) < 0.01,
              str(m.get("tpm_tape")))
        check("set A: VEL, STATUS, STOP, IMU, WHEELS only (never DRIVE or TURN)",
              not any(f" {v} " in ln for ln in text.splitlines() if " TX " in ln
                      for v in ("DRIVE", "TURN", "ARC", "UNTIL")))
        sc = m.get("spin_creep") or {}
        check("set A: creep spin 360 without a stall, slip under 2%", sc.get("t360") is not None
              and sc.get("stalls") == 0 and abs(sc.get("slip_pct", 99)) < 2, str(sc))
        check("set A: ticks/deg against the gyro within 1.5% of 7.006, creep and slow",
              all(abs(((m.get("spin_" + s) or {}).get("tpd") or 0) / 7.006 - 1) < 0.015 for s in ("creep", "slow")),
              str([(m.get("spin_" + s) or {}).get("tpd") for s in ("creep", "slow")]))
        check("set A: save prompts default to n (y/N), Enter saved nothing, flash empty",
              "y/N" in out and m.get("saved") == "declined" and m.get("yaw_saved") == "declined" and flash == {},
              f"{m.get('saved')} {m.get('yaw_saved')} {flash}")
        check("set A: no once-per-turn ripple shows", not any((m.get("ripple") or {}).get(s, {}).get("shows", True)
                                                              for s in "LR"), str(m.get("ripple")))
        check("set A: both brake gaps 50 mm or more", all(m.get(f"brake_{s}", {}).get("gap", 0) >= 50
                                                          for s in ("slow", "med")),
              str([m.get(f"brake_{s}") for s in ("slow", "med")]))
        check("set A: rows printed right after each step, before the next prompt",
              out.index("1 ticks/mm from the ToF") < out.index("<place:spin>")
              < out.index("2 spin creep") < out.index("go:t2_spin:slow"))
        check("set A: notes asked after every step, typed ones logged as NOTE event=observation (Enter skips)",
              out.count("<note:") == 4 and m.get("notes") == [("t1_scale", NOTES["note:t1_scale"]),
                                                               ("t4_brake", NOTES["note:t4_brake"])],
              str(m.get("notes")))

        flash = {"set": "A"}
        rc, rep_b, text, out, path_b = trial("B", flash, "B", slip=0.10, wobble=0.06, runs=runs)
        print(rep_b.text())
        m = rep_b.metrics
        check("set B: the trial asked and sent WHEELS B", "<yn:set>" in out and " TX " in text
              and any(ln.endswith("WHEELS B") for ln in text.splitlines()), "")
        check("set B: started at the estimate 2.103 (73.5 mm), uncalibrated", m.get("tpm_used") == 2.103,
              str(m.get("tpm_used")))
        check("set B: step 3 asked for the tape before and after, ticks/mm by tape within 1% of the true 2.10",
              "<num:tape_before>" in out.split("=== t3_straight")[1] and "<num:tape_after>" in out.split("=== t3_straight")[1]
              and m.get("tpm_tape3") is not None and abs(m["tpm_tape3"] / 2.10 - 1) < 0.01, str(m.get("tpm_tape3")))
        b = m.get("brake_slow") or {}
        check("set B: braking rows carry t0, the trigger reading and the calibration (wcal=1 after the save)",
              b.get("t0") and b.get("min") and b.get("wcal") == 1
              and any("the trigger reading min=" in r.detail and "calibrated" in r.detail for r in rep_b.rows
                      if r.name.startswith("4 braking slow: gap")), str(b))
        check("set B: ticks/mm from the ToF within 1% of the true 2.10", m.get("tpm_tof") is not None
              and abs(m["tpm_tof"] / 2.10 - 1) < 0.01, str(m.get("tpm_tof")))
        sc = m.get("spin_creep") or {}
        check("set B: spin slip about 10% (gyro against set A's travel per degree)", 8 <= sc.get("slip_pct", 0) <= 12,
              str(sc))
        check("set B: ticks/deg against the gyro within 1.5% of the true 7.138 (3.059 x 2.10 / 0.9)",
              abs((sc.get("tpd") or 0) / 7.138 - 1) < 0.015, str(sc.get("tpd")))
        check("set B: save prompts default to y (Y/n): Enter saved both, flash tB and dB, ACK",
              "Y/n" in out and abs(flash.get("tB", 0) - 2.10) < 0.021 and abs(flash.get("dB", 0) - 7.138) < 0.11
              and m.get("saved") == "ACK" and m.get("yaw_saved") == "ACK", f"{flash} {m.get('saved')}")
        check("set B: the gate met, rc 0", rc == 0 and rep_b.passed and "SET B GATE MET" in out, rep_b.verdict())
        check("set B: only the gate (and fw) judged", [r.name for r in rep_b.rows if r.status in ("PASS", "FAIL")]
              == ["0 fw version", check_trial.GATE], str([(r.name, r.status) for r in rep_b.rows]))
        rp = m.get("ripple") or {}
        check("set B: the 6% wobble shows as a once-per-turn component on both wheels",
              all(rp.get(s, {}).get("shows") for s in "LR"), str(rp))

        # Set C (fw 2.4.5, 2026-12-04): REV DUO 90 mm, omni fronts, on the car next to a calibrated set B.
        flash_c = {"set": "B", "tB": 2.062, "dB": 5.748}
        rc, rep_c, text, out, path_c = trial("C", flash_c, "C", runs=runs)
        print(rep_c.text())
        m = rep_c.metrics
        check("set C: --set C works, asked and sent WHEELS C, started at the seed 1.684 uncalibrated",
              "<yn:set>" in out and any(ln.endswith("WHEELS C") for ln in text.splitlines())
              and m.get("tpm_used") == 1.684 and m.get("wcal") == 0, f"{m.get('tpm_used')} {m.get('wcal')}")
        check("set C: ticks/mm by tape within 1% of the true 1.70, inside 0.80 to 1.25 x 1.684",
              m.get("tpm_tape3") is not None and abs(m["tpm_tape3"] / 1.70 - 1) < 0.01 and m.get("tpm_tape3_ok"),
              str(m.get("tpm_tape3")))
        sc = m.get("spin_creep") or {}
        check("set C: ticks/deg against the gyro within 1.5% of the true 3.086 (1.70 x 104 x pi / 180), offered",
              abs((sc.get("tpd") or 0) / 3.086 - 1) < 0.015 and m.get("tpd_ok"), f"{sc.get('tpd')} {m.get('tpd_ok')}")
        check("set C: slip about 4% against the rear-track estimate (100 mm half-track, the body turns as 104)",
              2 <= sc.get("slip_pct", 99) <= 6, str(sc.get("slip_pct")))
        check("set C: Enter saved tC and dC; set B's tB 2.062 and dB 5.748 untouched",
              abs(flash_c.get("tC", 0) - 1.70) < 0.017 and abs(flash_c.get("dC", 0) - 3.086) < 0.05
              and flash_c.get("tB") == 2.062 and flash_c.get("dB") == 5.748, str(flash_c))
        check("set C: the gate met, rc 0", rc == 0 and rep_c.passed and "SET C GATE MET" in out, rep_c.verdict())
        b = m.get("brake_slow") or {}
        rows = [r for r in rep_c.rows if r.name.startswith("4 braking slow: gap")]
        check("set C: braking gap at the tyres uses set C's 59 mm setback (robot/wheels.py)", rows
              and b.get("gap") is not None and check_trial.setback_mm(CR, "C") == 59 and check_trial.setback_mm(CR, "B") == 50, str(b))
        check("set C: the next-step hint compares against set B", "check_trial.py <newest trialB run>" in out, "")

        md = Path(runs) / "wheel_decision.md"
        buf = io.StringIO()
        with contextlib.redirect_stdout(buf):
            rc = wheel_trial.main(["--compare", str(path_b.parent), str(path_a.parent), "--md", str(md)])
        cmp = buf.getvalue()
        print(cmp)
        lines = cmp.split("=== side by side")[1].splitlines()
        head = next(ln for ln in lines if ln.strip())
        check("compare: columns set A, set B (A first even when given B first), B - A, cost", rc == 0
              and head.index("set A (") < head.index("set B (") < head.index("B - A") < head.index("cost"), head)
        for label, cost in (("braking gap, slow", check_trial.BRAKE_COST), ("braking gap, med", check_trial.BRAKE_COST),
                            ("spin slip, creep", check_trial.SLIP_COST), ("straight-line drift", check_trial.DRIFT_COST),
                            ("speed ripple, rear left", check_trial.RIPPLE_COST),
                            ("time to 360, creep", check_trial.T360_COST)):
            ln = next((x for x in lines if x.startswith(label)), "")
            check(f"compare: {label!r} has A, B, a signed B - A and its cost sentence",
                  ln.endswith(cost) and any(t.startswith(("+", "-")) and t[1:2].isdigit() for t in ln.split()), ln)
        check("compare: the notes listed per set", "Notes, set A:" in cmp and NOTES["note:t4_brake"] in cmp)
        text_md = md.read_text() if md.exists() else ""
        for label in ("Tier 0 threshold t0, slow", "trigger reading (min), med", "set calibrated when braking",
                      "ticks/mm measured, tape (slow, step 3)"):
            check(f"compare: row {label!r}", any(x.startswith(label) for x in lines), "")
        check("markdown written: run IDs, the table with B - A and cost, the notes, no em dashes",
              path_a.parent.name in text_md and path_b.parent.name in text_md and "| B - A | cost |" in text_md
              and NOTES["note:t4_brake"] in text_md and "\u2014" not in text_md
              and "a little wobble near the end" in text_md and text_md.count("|") > 100, text_md[:300])

    rc, rep, _, out, _ = trial("B", {"set": "B"}, "B", extra=("--from", "t2_spin"), stall_on="go:t2_spin:creep")
    r = next((r for r in rep.rows if r.name == check_trial.GATE), None)
    check("set B, wheel stall in the creep spin: the gate FAILs with a STALL EVT, no yaw save offered, t3 and t4 ran",
          r is not None and r.status == "FAIL" and "0 STALL" not in r.detail and "No usable ticks/deg" in out
          and st(rep, "3 straight slow: heading") == ["INFO"] and st(rep, "4 braking med: gap") == ["INFO"]
          and st(rep, "t1_scale") == ["NOT RUN"] and rc == 1, r.line() if r else "no row")

    rc, rep, _, out, _ = trial("A", {}, "A", extra=("--from", "t4_brake"), cr={**CR, "brake_gap_min_mm": 2000})
    check("impossible gap mark: slow reported (INFO), med SKIPPED (not run), MED NOT RUN printed",
          st(rep, "4 braking slow: gap") == ["INFO"] and st(rep, "4 braking med: gap") == ["SKIPPED"]
          and "MED NOT RUN" in out, f"{st(rep, '4 braking slow')} {st(rep, '4 braking med')}")

    for ws, want in (("A", "FAIL"), ("B", "INFO")):
        flash = {"set": ws, "tB": 2.10} if ws == "B" else {}
        rc, rep, _, out, _ = trial(ws, flash, ws, extra=("--from", "t4_brake"), cr={**CR, "rest_spread_max_mm": -1})
        rows = [r for r in rep.rows if "steady" in r.name]
        check(f"set {ws}, ToF never steady enough: validity rows {want}",
              rows and all(r.status == want for r in rows) and (want == "INFO") == all("NOT VALID" in r.detail
                                                                                        for r in rows),
              str([r.line() for r in rows]))

    print("\nALL TESTS PASSED" if not failures else f"\nFAILED: {failures}")
    return 1 if failures else 0


if __name__ == "__main__":
    sys.exit(main())
