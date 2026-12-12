#!/usr/bin/env python3
"""Tests for pi/tools/check_gyro_scale.py's judge on made-up measures, and on the two recorded Check drives of
2026-11-14 when they are on this Pi. Run: python3 pi/tools/test_check_gyro_scale.py"""

import sys
from pathlib import Path

import yaml

sys.path.insert(0, str(Path(__file__).resolve().parent))
import check_gyro_scale as cg  # noqa: E402

CRIT = yaml.safe_load(cg.CRITERIA.read_text())["gyro_scale"]
failures = []


def check(label, ok, detail=""):
    print(f"[{'ok' if ok else 'WRONG'}] {label}" + (f": {detail}" if detail else ""))
    if not ok:
        failures.append(label)


def m(length=65.0, visits=3, dist=1216, dh=-5.6, p90=448):
    return {"length_m": length, "visits": visits, "sep": {"n": 50, "p90_mm": p90, "median_mm": 150, "length_m": 9.6},
            "loop": {"reported": True, "dist_mm": dist, "dx_mm": -700, "dy_mm": -900, "dh_deg": dh, "loop_mm": 62000}}


def verdicts(rep):
    return {name: ok for name, ok, _ in rep.rows}


def main():
    base = m()
    meta = {"esp32_fw": "2.4.4-gscale", "esp32_gyro_scale": 0.994}
    r = cg.judge(m(dist=500, dh=-1.2, p90=300), base, meta, CRIT)
    check("better on every measure, fw 2.4.3 with gscale 0.994: ALL PASS", r.passed, r.text())
    v = verdicts(cg.judge(m(), base, {"esp32_fw": "2.4.1-gyro"}, CRIT))
    check("fw 2.4.1 (no gscale): firmware FAIL", v["firmware"] is False)
    v = verdicts(cg.judge(m(), base, {"esp32_fw": "2.4.4-gscale", "esp32_gyro_scale": 1.0}, CRIT))
    check("fw 2.4.4 but scale 1.0 (IMU SCALE not saved): firmware FAIL", v["firmware"] is False)
    check("version compare: 2.4.10 is after 2.4.4, 2.4.3 (the 340 ms build) before", cg.fw_at_least("2.4.10-x", "2.4.4")
          and not cg.fw_at_least("2.4.3-gscale", "2.4.4"))
    v = verdicts(cg.judge(m(dh=-3.0), m(dh=-2.0), meta, CRIT))
    check("heading within 4 deg but worse than the baseline: heading FAIL", v["heading"] is False)
    v = verdicts(cg.judge(m(dh=4.5), m(dh=-9.0), meta, CRIT))
    check("heading better than the baseline but over 4 deg: heading FAIL", v["heading"] is False)
    v = verdicts(cg.judge(m(length=40), base, meta, CRIT))
    check("a shorter route (40 m against 65): same route FAIL", v["same route"] is False)
    lost = m()
    lost["loop"] = {"reported": False, "why": "no return to the home tag"}
    v = verdicts(cg.judge(lost, base, meta, CRIT))
    check("no loop closure: heading and loop closure FAIL", v["heading"] is False and v["loop closure"] is False)

    have = all(cg.mapping.find_session(s) for s in ("20261114-090000", "20261114-090100"))
    if have:
        a, b = (cg.mapping.load_session(cg.mapping.find_session(s)) for s in ("20261114-090000", "20261114-090100"))
        ma = cg.measures(a)
        check("recorded baseline 20261114-090000: 65.1 m, loop 1216 mm, -5.6 deg, p90 448 mm (as the checker printed them on 2026-11-15)",
              round(ma["length_m"], 1) == 65.1 and ma["loop"]["dist_mm"] == 1216 and ma["loop"]["dh_deg"] == -5.6
              and ma["sep"]["p90_mm"] == 448, str({k: ma[k] for k in ("length_m",)}))
        r = cg.judge(cg.measures(b), ma, cg.run_meta(b), CRIT)
        check("recorded 20261114-090100 (fw 2.4.1, anchors on) against it: NOT PASSED, firmware FAIL", not r.passed
              and verdicts(r)["firmware"] is False, r.text())
    else:
        print("[skip] the 2026-11-14 Check drives are not on this machine")
    print("\nALL TESTS PASSED" if not failures else f"\nFAILED: {failures}")
    return 1 if failures else 0


if __name__ == "__main__":
    sys.exit(main())
