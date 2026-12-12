#!/usr/bin/env python3
"""Wheel trial check: reads a wheel_trial.py run and prints PASS, FAIL, INFO, SKIPPED or NOT RUN per row; with two
runs (one per wheel set) it prints set A, set B, B minus A and what each difference costs, and can write that as
markdown (docs/wheel_decision.md).

Roles (decided 2026-10-30): set B (75 mm, foam-stuffed) is the chosen set, set A (hard, tape off) the baseline and the
backup. Not a contest:
  set A  nothing about the wheels is judged. The only PASS / FAIL rows say whether the data are valid: the ToF steady
         at rest wherever a number comes from it.
  set B  one hard gate: the creep spin reaches 360 by the gyro with no STALL. Everything else is reported (INFO); a ToF
         that was not steady at rest is flagged NOT VALID, repeat the step, but not judged.

Thresholds are in pi/config/exit_criteria.yaml (block trial). Every step is cut out of bridge.log by its
`NOTE event=check_start id=<id>` / `check_end` pair, and inside that by `NOTE event=phase` lines, as check_s04.py
does. Everything is computed from the logged ESP32 lines (TOF, ST with el / er / tpm / tpd / hg / vl / vr, EVT), so
the numbers can be recomputed from the log at any time. Notes typed after each step are `NOTE event=observation`.

  t1_scale     creep toward the box face from about 1.6 m to about 0.6 m: the ToF change is the true distance, the
               encoder ticks over it give the true ticks/mm (and by tape, if typed)
  t2_spin      VEL with opposite wheel speeds until the gyro says 360, at creep (left) then slow (right): STALL EVTs,
               stuck time, time to 360, encoder ticks per degree against the gyro (the yaw calibration's definition:
               half the difference of the two sides' ticks per degree), slip against set A's wheel travel per degree
  t3_straight  VEL slow from the start mark for about 1.2 m: gyro heading change; ticks/mm by tape (front tyres to
               the target face before and after, with an allowance for the curve the gyro saw) and, for reference, by
               the ToF; the per-wheel speed ripple (standard deviation over mean of ST vl / vr) and a once-per-wheel-turn
               component
  t4_brake     VEL toward the box at slow, then med, until Tier 0 stops it: the gap at the tyres (ToF at rest less
               the setback), the threshold that fired (t0), the reading that fired it (min, and the centre), the
               encoder distance after the trigger, and whether the set was calibrated (an uncalibrated set's Tier 0
               fires earlier, so its gaps are larger for that reason alone)

ticks/mm (2026-10-30): the ToF reads 5% to 8% short at 0.6 to 1.6 m (docs/tof_far_range.md), so ticks/mm from the
ToF is reported but never offered for saving; the save is the tape value (step 1 if both tape readings are typed,
step 3 always asks). The ToF's steadiness limit at rest grows with range (rest_spread_* in exit_criteria.yaml).

Usage:
  python3 pi/tools/check_trial.py                    # newest *-trialA and *-trialB runs, side by side
  python3 pi/tools/check_trial.py RUN                # one run
  python3 pi/tools/check_trial.py RUN_A RUN_B        # two runs side by side
  python3 pi/tools/check_trial.py --md docs/wheel_decision.md   # also write the comparison as markdown
"""

import argparse
import cmath
import datetime
import math
import statistics
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
sys.path.insert(0, str(Path(__file__).resolve().parent))
import yaml  # noqa: E402

import check_s05 as s05  # noqa: E402
from check_s04 import unwrap  # noqa: E402
from check_s06 import Row, check_window, cmds_in, evt_str, phase, row, sts  # noqa: E402
from robot import wheels  # noqa: E402
from run_common import RUNS_DIR  # noqa: E402

TITLES = {
    "t1_scale": "distance scale: creep toward the box, ToF against the encoders",
    "t2_spin": "spin in place: creep left, then slow right, until the gyro says 360",
    "t3_straight": "straight: slow for about 1.2 m, heading change and speed ripple",
    "t4_brake": "braking: slow, then med, toward the box until Tier 0",
}
CHECKS = list(TITLES)
SPINS = (("creep", "left"), ("slow", "right"))
BRAKES = ("slow", "med")
ROLES = {"A": "baseline", "B": "chosen", "C": "chosen"}   # C: fitted 2026-12-04, B the fallback
GATE = "2 spin creep left: 360 without a stall"
# (check, phase): the rows that phase settles, by name prefix (wheel_trial.py prints them right after the move).
STEP_ROWS = {
    ("t1_scale", "scale"): ["1 "],
    ("t2_spin", "creep"): ["2 spin creep"],
    ("t2_spin", "slow"): ["2 spin slow"],
    ("t3_straight", "straight"): ["3 "],
    ("t4_brake", "slow"): ["4 braking slow"],
    ("t4_brake", "med"): ["4 braking med"],
}
TPM_A = 2.29                   # set A's stage 02 ticks/mm: the firmware's base for every estimate (A and B)
TPM_C_SEED = 1.684             # fw 2.4.5 config.h WHEEL_C_TPM_SEED: set C's estimate (set B's 2.062 x 73.5 / 90)


def load_criteria(path=s05.CRITERIA_FILE):
    return yaml.safe_load(Path(path).read_text())["trial"]


def info(name, detail):
    return Row(name, "INFO", detail)


def valid(name, ok, detail, role):
    """A data-validity row: judged on the baseline, flagged but not judged on the chosen set."""
    if role == "baseline":
        return row(name, ok, detail)
    return info(name, ("valid: " if ok else "NOT VALID, repeat the step: ") + detail)


# ---------------- log helpers ----------------

def tofs(log, a, b):
    return [m["c"] for i, t, k, _, m in log.entries if a < i < b and k == "RX" and m and m["type"] == "TOF"]


def rest(log, cid, w, name, **match):
    """The car at rest in a phase: median, spread and count of the TOF center, and the last ST (el / er / tpm)."""
    p = phase(log, cid, w, name, **match)
    if p is None:
        return None
    cs = tofs(log, p[2], p[3])
    s = sts(log, p[2], p[3])
    return {"median": statistics.median(cs) if cs else None, "spread": max(cs) - min(cs) if cs else None,
            "n": len(cs), "st": s[-1][1] if s else None, "t": p[4]}


def ticks(st):
    return (st["el"] + st["er"]) / 2


def travel_ticks(a, b):
    """Mean encoder ticks between two rests' last ST lines."""
    return ticks(b["st"]) - ticks(a["st"])


def heading_change(log, a, b, key="hg"):
    """Unwrapped change of an ST heading from line a to line b (the ST lines between them, 10 Hz while moving)."""
    hs = [m[key] for _, m in sts(log, a, b) if key in m]
    return unwrap(hs)[0] if len(hs) >= 2 else None


def spread_limit(r, cr):
    """The steadiness limit for a rest reading: rest_spread_max_mm up to rest_spread_from_mm, then growing by
    rest_spread_per_m_mm per metre (the ToF's noise grows with range: 20 to 30 mm at 1.6 m on 2026-10-30)."""
    d = (r or {}).get("median") or 0
    return cr["rest_spread_max_mm"] + cr["rest_spread_per_m_mm"] * max(0.0, d - cr["rest_spread_from_mm"]) / 1000


def steady(r, cr):
    return (r is not None and r["median"] is not None and r["n"] >= cr["rest_frames_min"]
            and r["spread"] <= spread_limit(r, cr))


def rest_str(r):
    return "missing" if r is None or r["median"] is None else f"{r['median']:.0f} mm (spread {r['spread']}, {r['n']} lines)"


def steady_need(cr, *rs):
    lims = " / ".join(f"{spread_limit(r, cr):.0f}" for r in rs) or f"{cr['rest_spread_max_mm']}"
    return f"need {cr['rest_frames_min']} lines or more, spread at most {lims} mm at that range"


def front_mm(cr, ws=None):
    """Front tyres ahead of the rear axle on the set the log reports (robot/wheels.py front_mm(): 205 on A and B, 212
    on C), the base set's for a log without one. cr is unused: kept so the callers read as before (2026-12-05: was
    exit_criteria trial front_from_axle_mm, set B's 205, which the set's own numbers now replace)."""
    return wheels.front_mm(ws if ws in wheels.SETS else wheels.BASE_SET)


def setback_mm(cr, ws=None):
    """ToF face behind the front tyres on the set the log reports (robot/wheels.py tof_setback_mm(): 50 on A and B, 59
    on C), the base set's for a log without one. Was exit_criteria trial tof_setback_mm (set B's 50) until 2026-12-05."""
    return wheels.tof_setback_mm(ws if ws in wheels.SETS else wheels.BASE_SET)


def tape_path_mm(ta, tb, dh, cr, ws=None):
    """Path length of the rear axle's centre (what the encoders measure) from two tape readings, front tyres to a
    face square to the start heading, with an allowance for the curve: a constant-curvature path that turned dh
    degrees gains on the face by chord x cos(dh / 2), the front tyres (front_from_axle_mm ahead of the axle) lose
    front x (1 - cos dh) of that, and the arc is longer than its chord by (dh / 2) / sin(dh / 2)."""
    if ta is None or tb is None or ta <= tb:
        return None
    th = math.radians(dh or 0.0)
    chord = (ta - tb + front_mm(cr, ws) * (1 - math.cos(th))) / math.cos(th / 2)
    return chord * ((th / 2) / math.sin(th / 2) if abs(th) > 1e-6 else 1.0)


def yaw_estimate(tpm, cr, ws=None):
    """wheels.cpp wheelYawEstimate: set A's yaw calibration scaled by the set's ticks/mm; set C (fw 2.4.5) pivots
    about the rear axle, so ticks/mm x half the rear track (wheels.yaml rear_track_mm, config.h WHEEL_C_HALF_TRACK_MM)."""
    if ws == "C":
        return tpm * wheels.own("C", "rear_track_mm") / 2 * math.pi / 180
    return cr["yaw_a_tpd"] * tpm / TPM_A


def estimate_tpm(ws):
    """The firmware's starting estimate for a set: set A's stage 02 value scaled by the diameters (wheels.yaml); set C
    the seed (fw 2.4.5)."""
    if ws == "C":
        return TPM_C_SEED
    return TPM_A * wheels.diameter_mm("A") / wheels.diameter_mm(ws)


def taped(log, cid, w, q):
    n = log.note("measure", id=cid, q=q)
    v = n[2].get("value") if n else None
    return None if v is None or str(v) == "skip" else float(v)


def set_of(log):
    """The wheel set the trial ran on: its NOTE event=wheels (after any WHEELS it sent), else the last ST."""
    n = log.note("wheels")
    if n:
        return n[2].get("set")
    s = [m for i, t, k, _, m in log.entries if k == "RX" and m and m["type"] == "ST" and "wheels" in m]
    return s[-1]["wheels"] if s else None


def role_of(log):
    return ROLES.get(set_of(log), "baseline")


def observations(log):
    """[(step id, text)] from NOTE event=observation lines. The text is everything after ' text='."""
    out = []
    for i, t, kind, body, _ in log.entries:
        if kind == "NOTE" and "event=observation" in body.split(" text=")[0] and " text=" in body:
            d = s05.kv(body.split(" text=")[0].split())
            out.append((str(d.get("id")), body.split(" text=", 1)[1].strip()))
    return out


def saved_note(log, cid, event):
    n = log.note(event, id=cid)
    return n[2] if n else None


# ---------------- steps: rows and the numbers for the comparison ----------------

def j_t1_scale(log, w, cr, out_m, role):
    cid, out = "t1_scale", []
    a, b = rest(log, cid, w, "scale_start"), rest(log, cid, w, "scale_rest")
    ok_a, ok_b = steady(a, cr), steady(b, cr)
    out.append(valid("1 ToF steady at rest, before and after", ok_a and ok_b,
                     f"before {rest_str(a)}, after {rest_str(b)} ({steady_need(cr, a, b)})", role))
    if not (a and b and a["st"] and b["st"] and a["median"] is not None and b["median"] is not None):
        return out
    tof_mm = a["median"] - b["median"]
    tk = travel_ticks(a, b)
    tpm_set = a["st"]["tpm"]
    ws = a["st"].get("wheels", "A")
    est = estimate_tpm(ws)
    lo, hi = cr["tpm_range_frac"]
    tpm = tk / tof_mm if tof_mm > 0 else None
    in_range = tpm is not None and est * lo <= tpm <= est * hi
    got = f"{tk:.0f} ticks over {tof_mm:.0f} mm = {tpm:.3f} ticks/mm" if tpm else f"ToF change {tof_mm:.0f} mm"
    out.append(info("1 ticks/mm from the ToF", got + (
        f" (within {lo} to {hi} x set {ws}'s estimate {est:.3f})" if in_range else
        f" (OUTSIDE {est * lo:.3f} to {est * hi:.3f}, {lo} to {hi} x set {ws}'s estimate {est:.3f}: the measurement "
        "went wrong)") + "; for reference only, never saved: the ToF reads 5% to 8% short (docs/tof_far_range.md)"))
    if tpm:
        out.append(info("1 encoders against the ToF, at the set's ticks/mm",
                        f"set {ws} at {tpm_set:.3f} ticks/mm: encoders {tk / tpm_set:.0f} mm, ToF {tof_mm:.0f} mm "
                        f"({(tk / tpm_set / tof_mm - 1) * 100:+.1f}%)"))
    dh = heading_change(log, phase(log, cid, w, "scale_start")[2], phase(log, cid, w, "scale_rest")[3])
    ta, tb = taped(log, cid, w, "tape_before"), taped(log, cid, w, "tape_after")
    path = tape_path_mm(ta, tb, dh, cr, ws)
    tpm_tape = tk / path if path else None
    tape_ok = tpm_tape is not None and est * lo <= tpm_tape <= est * hi
    out.append(info("1 ticks/mm by tape", f"{tk:.0f} ticks over {path:.0f} mm (tape {ta - tb:.0f}, curve "
                    f"{dh or 0:+.1f} deg) = {tpm_tape:.3f}" + (f" ({(tpm_tape / tpm - 1) * 100:+.1f}% against the ToF)"
                                                               if tpm else "")
                    + ("" if tape_ok else " OUTSIDE the estimate's range: not offered") if tpm_tape else "not typed"))
    out.append(info("1 gyro heading change on the way", f"{dh:+.1f} deg" if dh is not None else "no ST"))
    saved = saved_note(log, cid, "wheels_cal")
    out.append(info("1 saved for the set", f"WHEELS CAL {saved.get('set')} {saved.get('tpm')}: {saved.get('result')}"
                    if saved else "not offered"))
    out_m.update(set=ws, tpm_used=tpm_set, tpm_tof=tpm, tpm_ok=bool(ok_a and ok_b and in_range), tpm_tape=tpm_tape,
                 tpm_tape_ok=tape_ok, wcal=a["st"].get("wcal"),
                 scale_tof_mm=tof_mm, scale_enc_pct=(tk / tpm_set / tof_mm - 1) * 100 if tpm else None, scale_dh=dh,
                 saved=saved.get("result") if saved else "no")
    return out


def spin_numbers(log, cid, w, speed, cr):
    p = phase(log, cid, w, "spin", speed=speed)
    r = phase(log, cid, w, "spin_rest", speed=speed)
    if p is None or r is None:
        return None
    s = [(t, m) for t, m in sts(log, p[2], r[3]) if "hg" in m]
    gyro, jump = unwrap([m["hg"] for _, m in s]) if len(s) >= 2 else (None, None)
    cum, t360 = 0.0, None
    for (t1, m1), (t2, m2) in zip(s, s[1:]):
        cum += ((m2["hg"] - m1["hg"] + 180) % 360) - 180
        if t360 is None and abs(cum) >= 360:
            t360 = (t2 - p[4]) / 1000
    # Encoder ticks per degree, as the yaw calibration defines it: half the difference of the sides' ticks per degree
    # the body turned (the gyro), from the ST before the spin to the last ST at rest after it (coast included in both).
    e = [m for _, m in s if "el" in m]
    diff = ((e[-1]["er"] - e[0]["er"]) - (e[-1]["el"] - e[0]["el"])) / 2 if len(e) >= 2 else None
    tpd = abs(diff / gyro) if diff and gyro else None
    tpm = e[0].get("tpm", TPM_A) if e else TPM_A
    ws = e[0].get("wheels") if e else None
    mpd_a = yaw_estimate(tpm, cr, ws) / tpm          # the set's estimated wheel travel per degree of pivot, mm (set
                                                     # A's for A and B: yaw_a_tpd / TPM_A; set C's rear track)
    enc_a = diff / tpm / mpd_a if diff else None     # degrees the encoders say at set A's travel per degree
    vels = [c for c in cmds_in(log, p[2], p[3]) if c.verb == "VEL"]
    stalls = sum(1 for c in vels if c.evt and c.evt["kind"] == "STALL")
    moving = [(t, m) for t, m in sts(log, p[2], p[3]) if t - p[4] >= cr["spin_settle_ms"]]
    stuck = sum((t2 - t1) for (t1, _), (t2, m2) in zip(moving, moving[1:]) if abs(m2.get("gz", 0)) < cr["spin_stuck_dps"])
    imu = s[0][1].get("imu") if s else None
    sp = sts(log, p[2], p[3])
    return {"gyro": gyro, "enc": enc_a, "jump": jump, "t360": t360, "stalls": stalls, "stuck_s": stuck / 1000,
            "time_s": (sp[-1][0] - p[4]) / 1000 if sp else None, "tpd": tpd, "tpm": tpm,
            "tpd_used": e[0].get("tpd") if e else None, "ycal": e[0].get("ycal") if e else None,
            "slip_pct": (1 - abs(gyro) / abs(enc_a)) * 100 if gyro and enc_a else None, "imu": imu, "vels": len(vels),
            "set": ws}


def j_t2_spin(log, w, cr, out_m, role):
    cid, out = "t2_spin", []
    for speed, way in SPINS:
        n = spin_numbers(log, cid, w, speed, cr)
        name = f"2 spin {speed} {way}"
        gate = speed == "creep" and role == "chosen"
        if n is None:
            out.append(Row(GATE if gate else name + ": 360 by the gyro", "FAIL" if gate else "INFO",
                           "phase missing from the log"))
            continue
        done = n["t360"] is not None
        detail = (f"gyro {n['gyro']:+.0f} deg, {'360 after %.1f s' % n['t360'] if done else 'NOT 360'}, "
                  f"{n['stalls']} STALL EVTs, stuck {n['stuck_s']:.1f} s, imu={n['imu']}"
                  if n["gyro"] is not None else "no ST headings")
        if gate:
            out.append(row(GATE, n["imu"] == "ok" and done and n["stalls"] == 0,
                           detail + " (the gate: 360 by the gyro, imu=ok, no STALL)"))
        else:
            out.append(info(name + ": 360 by the gyro", detail + ("" if n["imu"] == "ok" else
                                                                   " (NOT VALID: the gyro measures the turn)")))
        if n["tpd"] is not None:
            out.append(info(f"2 spin {speed}: ticks/deg against the gyro",
                            f"{n['tpd']:.3f} (the ESP32 used {n['tpd_used']}, "
                            f"{'its yaw calibration' if n['ycal'] else 'an estimate'}); slip {n['slip_pct']:.1f}% against "
                            + (f"set C's rear track ({wheels.own('C', 'rear_track_mm'):.0f} mm, pivot about the rear axle)"
                               if n.get("set") == "C" else
                               f"set A's wheel travel per degree ({cr['yaw_a_tpd']} / {TPM_A})")
                            + f" at {n['tpm']} ticks/mm"))
        out_m["spin_" + speed] = n
    # The value offered for WHEELS YAW: the slow spin's (TURN runs at slow most often; the gyro ends TURN from fw
    # 2.4.0, so this is the fallback and the encoder heading), when both spins are clean and it is inside
    # tpd_range_frac x the firmware's estimate, the range WHEELS YAW accepts (set from measured values, see the yaml).
    creep, slow = out_m.get("spin_creep") or {}, out_m.get("spin_slow") or {}
    ok_spin = [n.get("tpd") and n.get("imu") == "ok" and n.get("t360") is not None and n.get("stalls") == 0
               for n in (creep, slow)]
    est = yaw_estimate(slow.get("tpm") or creep.get("tpm") or TPM_A, cr, slow.get("set") or creep.get("set"))
    lo, hi = cr["tpd_range_frac"]
    pick = slow.get("tpd") if all(ok_spin) else None       # both spins clean (a STALL in either: nothing offered)
    in_range = pick is not None and est * lo <= pick <= est * hi
    out_m["tpd_ok"], out_m["tpd_offer"] = bool(pick and in_range), pick if in_range else None
    if pick is not None:
        out.append(info("2 ticks/deg to save", f"{pick:.3f} from the slow spin, "
                        + (f"within {lo} to {hi} x the estimate {est:.3f}" if in_range else
                           f"OUTSIDE {est * lo:.3f} to {est * hi:.3f} ({lo} to {hi} x the estimate {est:.3f}): not "
                           "offered")))
    tpm_s = slow.get("tpm")
    if pick is not None and tpm_s:
        ws = slow.get("set") or creep.get("set")
        ht = pick / tpm_s * 180 / math.pi
        out_m["half_track"] = ht
        out.append(info("2 effective half-track for the Pi", f"{ht:.0f} mm (ticks/deg {pick:.3f} / ticks/mm {tpm_s} x "
                        f"180 / pi): the wheel travel per radian of body turn in a pivot. robot/wheels.py uses "
                        f"{wheels.half_track_mm(ws if ws in wheels.SETS else None):g} for set {ws} "
                        "(pi/config/wheels.yaml "
                        "half_track_mm, follow_path's wheel speeds and robotd's heading extrapolation); put this there "
                        "if they differ by more than 10%"))
    saved = saved_note(log, cid, "wheels_yaw")
    out.append(info("2 ticks/deg saved for the set", f"WHEELS YAW {saved.get('set')} {saved.get('tpd')}: "
                    f"{saved.get('result')}" if saved else "not offered"))
    out_m["yaw_saved"] = saved.get("result") if saved else "no"
    return out


def ripple(log, cid, w, cr, ws):
    """Per-wheel speed ripple over the steady part of the straight: from ripple_skip_s after the phase start to the
    STOP. Standard deviation over mean of ST vl / vr, and the largest Fourier amplitude near the wheel-turn rate
    (mean speed / (pi x diameter), +-ripple_turn_band) against the median amplitude elsewhere (ripple_noise_hz)."""
    p = phase(log, cid, w, "straight")
    stop = next((n for n in log.notes if p and p[2] < n[0] < p[3] and n[2].get("event") == "stop"), None)
    if p is None or stop is None:
        return None
    s = [m for t, m in sts(log, p[2], stop[0]) if t >= p[4] + cr["ripple_skip_s"] * 1000 and "vl" in m]
    if len(s) < 8:
        return {"n": len(s)}
    t = [(m["ms"] - s[0]["ms"]) / 1000 for m in s]
    turn_mm = math.pi * wheels.diameter_mm(ws)
    out = {"n": len(s), "span_s": t[-1], "turn_mm": turn_mm}
    for side, key in (("L", "vl"), ("R", "vr")):
        v = [m[key] for m in s]
        mean = statistics.fmean(v)
        if mean <= 0:
            continue
        dev = [x - mean for x in v]

        def amp(f):
            return 2 / len(v) * abs(sum(d * cmath.exp(-2j * math.pi * f * ti) for d, ti in zip(dev, t)))
        f0 = mean / turn_mm
        lo, hi = cr["ripple_turn_band"]
        band = [f0 * (lo + (hi - lo) * k / 20) for k in range(21)]
        a_turn, f_turn = max((amp(f), f) for f in band)
        n_lo, n_hi = cr["ripple_noise_hz"]
        rest_f = [n_lo + 0.05 * k for k in range(int((n_hi - n_lo) / 0.05) + 1)]
        noise = statistics.median(amp(f) for f in rest_f if not f0 * (lo - 0.05) <= f <= f0 * (hi + 0.05))
        turns = t[-1] * f0
        shows = (turns >= cr["ripple_turns_min"] and a_turn >= cr["ripple_turn_ratio"] * noise
                 and a_turn / mean >= cr["ripple_turn_min_frac"])
        out[side] = {"mean": mean, "pct": statistics.pstdev(v) / mean * 100, "f0": f0, "f_turn": f_turn,
                     "turn_pct": a_turn / mean * 100, "ratio": a_turn / noise if noise else None, "turns": turns,
                     "shows": shows}
    return out


def ripple_str(r, side):
    x = (r or {}).get(side)
    if not x:
        return "no data"
    turn = (f"once per turn ({x['f_turn']:.2f} Hz): {x['turn_pct']:.1f}% of the mean, "
            f"{x['ratio']:.1f} x the rest" if x["ratio"] else "")
    verdict = ("SHOWS (an out-of-round tyre?)" if x["shows"] else
               f"too short ({x['turns']:.1f} wheel turns)" if x["turns"] < 2 else "does not show")
    return f"{x['pct']:.1f}% (sd / mean of {x['mean']:.0f} mm/s); {turn}, {verdict}"


def j_t3_straight(log, w, cr, out_m, role):
    cid, out = "t3_straight", []
    a, b = rest(log, cid, w, "straight_start"), rest(log, cid, w, "straight_rest")
    if not (a and b and a["st"] and b["st"]):
        return [Row("3 straight slow: heading change", "FAIL" if role == "baseline" else "INFO",
                    "phase missing from the log")]
    out.append(valid("3 ToF steady at rest, before and after", steady(a, cr) and steady(b, cr),
                     f"before {rest_str(a)}, after {rest_str(b)} ({steady_need(cr, a, b)})", role))
    pa, pb = phase(log, cid, w, "straight_start"), phase(log, cid, w, "straight_rest")
    dh = heading_change(log, pa[2], pb[3])
    tk = travel_ticks(a, b)
    mm = tk / a["st"]["tpm"]
    tof_mm = a["median"] - b["median"] if a["median"] is not None and b["median"] is not None else None
    tpm = tk / tof_mm if tof_mm and tof_mm > 0 else None
    out.append(info("3 straight slow: heading change", f"{dh:+.1f} deg over {mm:.0f} mm on the encoders "
                    f"({dh / mm * 1000:+.1f} deg/m)" if dh is not None and mm > 0 else "no ST headings"))
    ws = a["st"].get("wheels", "A")
    est = estimate_tpm(ws)
    lo, hi = cr["tpm_range_frac"]
    ta, tb = taped(log, cid, w, "tape_before"), taped(log, cid, w, "tape_after")
    path = tape_path_mm(ta, tb, dh, cr, ws)
    tpm_tape = tk / path if path else None
    tape_ok = tpm_tape is not None and est * lo <= tpm_tape <= est * hi
    out.append(info("3 ticks/mm by tape", f"{tk:.0f} ticks over {path:.0f} mm (tape {ta:.0f} - {tb:.0f}, curve "
                    f"allowance for {dh or 0:+.1f} deg: {path - (ta - tb):+.0f} mm) = {tpm_tape:.3f}"
                    + (f" (within {lo} to {hi} x set {ws}'s estimate {est:.3f})" if tape_ok else
                       f" (OUTSIDE {est * lo:.3f} to {est * hi:.3f}: a reading went wrong, not offered)")
                    if tpm_tape else "tape not typed: no ticks/mm by tape"))
    out.append(info("3 ticks/mm at slow from the ToF", (f"{tpm:.3f} ({tof_mm:.0f} mm by the ToF)" if tpm else "no ToF")
                    + (f", {(tpm / tpm_tape - 1) * 100:+.1f}% against the tape" if tpm and tpm_tape else "")
                    + "; reference only"))
    saved = saved_note(log, cid, "wheels_cal")
    out.append(info("3 saved for the set", f"WHEELS CAL {saved.get('set')} {saved.get('tpm')}: {saved.get('result')}"
                    if saved else "not offered"))
    r = ripple(log, cid, w, cr, ws)
    for side, wheel in (("L", "rear left"), ("R", "rear right")):
        out.append(info(f"3 speed ripple {wheel}", ripple_str(r, side)))
    out_m.update(straight_dh=dh, straight_mm=mm, straight_dpm=dh / mm * 1000 if dh is not None and mm > 0 else None,
                 tpm_slow=tpm, tpm_tape3=tpm_tape, tpm_tape3_ok=tape_ok, ripple=r)
    if saved:
        out_m["saved"] = saved.get("result")
    return out


def j_t4_brake(log, w, cr, out_m, role):
    cid, out = "t4_brake", []
    for speed in BRAKES:
        name = f"4 braking {speed}: gap at the tyres"
        a = rest(log, cid, w, "brake_start", speed=speed)
        p = phase(log, cid, w, "brake", speed=speed)
        b = rest(log, cid, w, "brake_rest", speed=speed)
        sk = next((d for i, t, d in log.notes if w[0] < i < w[1] and d.get("event") == "skip"
                   and str(d.get("id")) == cid and d.get("name") == speed), None)
        if sk is not None:
            out.append(Row(name, "SKIPPED", f"not run, for safety: the slow run stopped closer than "
                           f"{cr['brake_gap_min_mm']} mm or without Tier 0"))
            continue
        if not (a and p and b and a["st"] and b["st"] and b["median"] is not None):
            out.append(Row(name, "FAIL" if role == "baseline" else "INFO", "phase missing from the log"))
            continue
        out.append(valid(f"4 braking {speed}: ToF steady at rest", steady(b, cr),
                         f"{rest_str(b)} ({steady_need(cr, b)})", role))
        vels = [c for c in cmds_in(log, p[2], p[3]) if c.verb == "VEL"]
        stop = next((c for c in vels if c.evt and c.evt["kind"] == "TIER0"), None)
        gap = b["median"] - setback_mm(cr, b["st"].get("wheels"))
        total = travel_ticks(a, b) / a["st"]["tpm"]
        before = sum(c.evt["dist"] for c in vels if c.evt and c.evt["kind"] != "REJ")
        after = total - before if stop else None
        wcal = a["st"].get("wcal")
        cal = (f"set {a['st'].get('wheels', '?')} at {a['st'].get('tpm')} ticks/mm, "
               + ("calibrated" if wcal else "UNCALIBRATED: Tier 0 took the speed / 0.85, so t0 is higher and the gap "
                  "larger for that alone" if wcal == 0 else "calibration unknown"))
        how = (f"EVT TIER0 t0={stop.evt.get('t0')}, the trigger reading min={stop.evt.get('min', '-')} "
               f"(centre {stop.evt.get('center', '-')}), encoders after the trigger {after:.0f} mm" if stop
               else "NO EVT TIER0: last VEL " + evt_str(vels[-1] if vels else None))
        out.append(info(name, f"{gap:.0f} mm ({'at least' if gap >= cr['brake_gap_min_mm'] else 'UNDER'} the "
                              f"{cr['brake_gap_min_mm']} mm dock stand-off); {how}; {cal}; ToF at rest {rest_str(b)}"))
        out_m["brake_" + speed] = {"gap": gap, "after_mm": after, "t0": stop.evt.get("t0") if stop else None,
                                   "min": stop.evt.get("min") if stop else None, "wcal": wcal,
                                   "stopped": stop is not None}
    return out


JUDGES = {cid: globals()["j_" + cid] for cid in CHECKS}


def judge_check(text, cid, cr, log=None, metrics=None):
    log = log or s05.parse_log(text)
    w = check_window(log, cid)
    if w is None:
        return [Row(f"{cid} {TITLES[cid]}", "NOT RUN", "check missing from the log")]
    try:
        return JUDGES[cid](log, w, cr, {} if metrics is None else metrics, role_of(log))
    except (KeyError, TypeError, AttributeError, ZeroDivisionError, ValueError, statistics.StatisticsError) as e:
        return [Row(f"{cid} {TITLES[cid]}", "FAIL", f"could not judge: {type(e).__name__} {e}")]


def judge_partial(text, cid, cr, metrics=None):
    """judge_check on a step still running: from its check_start to the end of the log so far."""
    log = s05.parse_log(text)
    a = log.note("check_start", id=cid)
    if a is None:
        return []
    try:
        return JUDGES[cid](log, (a[0], 10 ** 9), cr, {} if metrics is None else metrics, role_of(log))
    except (KeyError, TypeError, AttributeError, ZeroDivisionError, ValueError, statistics.StatisticsError):
        return []


def fw_num(v):
    """'2.4.10-x' -> (2, 4, 10); unparseable -> (0,)."""
    try:
        return tuple(int(x) for x in str(v).split("-")[0].split("."))
    except ValueError:
        return (0,)


def fw_row(log, cr):
    """fw_min or later (2026-12-04: was a list of exact builds, which refused every build after 2.4.0); a set with its
    own minimum (fw_min_set, set C: 2.4.5, where WHEELS C appeared) needs that."""
    hellos = [m for i, t, k, _, m in log.entries if k == "RX" and m and m["type"] == "HELLO"]
    fw = hellos[-1]["fw"] if hellos else None
    ws = set_of(log)
    want = str((cr.get("fw_min_set") or {}).get(ws) or cr["fw_min"])
    return row("0 fw version", fw is not None and fw_num(fw) >= fw_num(want),
               f"HELLO fw={fw} (need {want} or later), wheel set {ws} ({role_of(log)})")


class Report:
    def __init__(self, rows, metrics, role):
        self.rows, self.metrics, self.role = rows, metrics, role

    @property
    def passed(self):
        """Baseline: every validity row PASS. Chosen: the gate PASS. Either way no FAIL and no step NOT RUN."""
        if not self.rows or any(r.status in ("FAIL", "NOT RUN") for r in self.rows):
            return False
        return self.role == "baseline" or any(r.name == GATE and r.status == "PASS" for r in self.rows)

    def verdict(self):
        n = {s: sum(r.status == s for r in self.rows) for s in ("FAIL", "SKIPPED", "NOT RUN")}
        what = ", ".join(f"{v} {k}" for k, v in n.items() if v)
        if self.role == "chosen":
            ws = self.metrics.get("set") or "B"
            return (f"SET {ws} GATE MET: the creep spin reaches 360 with no STALL" if self.passed else
                    f"SET {ws} GATE NOT MET: " + what) + (f" ({n['SKIPPED']} SKIPPED)" if self.passed and n["SKIPPED"]
                                                      else "")
        return ("BASELINE DATA VALID" if self.passed else "BASELINE DATA NOT VALID: " + what) + (
            f" ({n['SKIPPED']} SKIPPED)" if self.passed and n["SKIPPED"] else "")

    def text(self):
        return "\n".join([r.line() for r in self.rows] + [self.verdict()])


def analyze(text, cr):
    log = s05.parse_log(text)
    metrics = {"set": set_of(log), "notes": observations(log)}
    rows = [fw_row(log, cr)]
    for cid in CHECKS:
        rows += judge_check(None, cid, cr, log=log, metrics=metrics)
    return Report(rows, metrics, role_of(log))


# ---------------- side by side ----------------

BRAKE_COST = "the speed cap stays until the Tier 0 retune passes on this set"
SLIP_COST = "TURN depends more on the yaw calibration; the gyro corrects the pose heading"
DRIFT_COST = "more steering correction; the gyro sees it at once"
RIPPLE_COST = "noisier odometry and speed control; re-pack the foam if it is large"
T360_COST = "slower spins and turn-around moves"


def _f(v, fmt):
    return "-" if v is None else fmt.format(v)


def _g(m, *keys):
    for k in keys:
        m = (m or {}).get(k)
    return m


def _turn(m, side):
    x = _g(m, "ripple", side)
    if not x:
        return "-"
    return f"{x['turn_pct']:.1f}%" + (" SHOWS" if x["shows"] else "")


# (label, value(metrics): a number, a string or None, format for numbers, cost sentence or "")
COMPARE = [
    ("ticks/mm the run started with", lambda m: m.get("tpm_used"), "{:.3f}", ""),
    ("ticks/mm measured, ToF (creep)", lambda m: m.get("tpm_tof"), "{:.3f}", ""),
    ("ticks/mm measured, tape (creep, step 1)", lambda m: m.get("tpm_tape"), "{:.3f}", ""),
    ("ticks/mm measured, tape (slow, step 3)", lambda m: m.get("tpm_tape3"), "{:.3f}", ""),
    ("ticks/mm measured, ToF (slow)", lambda m: m.get("tpm_slow"), "{:.3f}", ""),
    ("ticks/mm saved", lambda m: str(m.get("saved", "-")), "", ""),
    ("ticks/deg, creep spin", lambda m: _g(m, "spin_creep", "tpd"), "{:.3f}", ""),
    ("ticks/deg, slow spin", lambda m: _g(m, "spin_slow", "tpd"), "{:.3f}", ""),
    ("ticks/deg saved", lambda m: str(m.get("yaw_saved", "-")), "", ""),
    ("effective half-track (slow spin)", lambda m: m.get("half_track"), "{:.0f} mm", ""),
    ("braking gap, slow", lambda m: _g(m, "brake_slow", "gap"), "{:.0f} mm", BRAKE_COST),
    ("braking gap, med", lambda m: _g(m, "brake_med", "gap"), "{:.0f} mm", BRAKE_COST),
    ("Tier 0 threshold t0, slow", lambda m: _g(m, "brake_slow", "t0"), "{:.0f} mm", ""),
    ("Tier 0 threshold t0, med", lambda m: _g(m, "brake_med", "t0"), "{:.0f} mm", ""),
    ("trigger reading (min), slow", lambda m: _g(m, "brake_slow", "min"), "{:.0f} mm", ""),
    ("trigger reading (min), med", lambda m: _g(m, "brake_med", "min"), "{:.0f} mm", ""),
    ("after the Tier 0 trigger, slow", lambda m: _g(m, "brake_slow", "after_mm"), "{:.0f} mm", ""),
    ("after the Tier 0 trigger, med", lambda m: _g(m, "brake_med", "after_mm"), "{:.0f} mm", ""),
    ("set calibrated when braking", lambda m: {1: "yes", 0: "NO (t0 higher)"}.get(_g(m, "brake_slow", "wcal"), "-"),
     "", ""),
    ("spin slip, creep", lambda m: _g(m, "spin_creep", "slip_pct"), "{:.1f}%", SLIP_COST),
    ("spin slip, slow", lambda m: _g(m, "spin_slow", "slip_pct"), "{:.1f}%", SLIP_COST),
    ("straight-line drift, slow", lambda m: m.get("straight_dpm"), "{:+.1f} deg/m", DRIFT_COST),
    ("speed ripple, rear left", lambda m: _g(m, "ripple", "L", "pct"), "{:.1f}%", RIPPLE_COST),
    ("speed ripple, rear right", lambda m: _g(m, "ripple", "R", "pct"), "{:.1f}%", RIPPLE_COST),
    ("once per wheel turn, left", lambda m: _turn(m, "L"), "", RIPPLE_COST),
    ("once per wheel turn, right", lambda m: _turn(m, "R"), "", RIPPLE_COST),
    ("time to 360, creep", lambda m: _g(m, "spin_creep", "t360"), "{:.1f} s", T360_COST),
    ("time to 360, slow", lambda m: _g(m, "spin_slow", "t360"), "{:.1f} s", T360_COST),
    ("spin creep: STALL EVTs / stuck", lambda m: "-" if not m.get("spin_creep") else
     f"{m['spin_creep']['stalls']} / {m['spin_creep']['stuck_s']:.1f} s", "", ""),
]


def ordered(reports, names):
    """Set A first, then set B, when the two runs are one of each; otherwise as given."""
    pairs = list(zip(reports, names))
    if len(pairs) == 2 and {r.metrics.get("set") for r, _ in pairs} == {"A", "B"}:
        pairs.sort(key=lambda p: p[0].metrics.get("set"))
    return pairs


def table(reports, names):
    """Header and rows of cells: label, one per run, then B - A and the cost when there are two runs."""
    two = len(reports) == 2
    head = [""] + [f"set {r.metrics.get('set') or '?'} ({n})" for r, n in zip(reports, names)]
    if two:
        head += ["B - A" if [r.metrics.get("set") for r in reports] == ["A", "B"] else "2nd - 1st", "cost"]
    rows = []
    for label, fn, fmt, cost in COMPARE:
        vals = [fn(r.metrics) for r in reports]
        cells = [label] + [_f(v, fmt) if not isinstance(v, str) else v for v in vals]
        if two:
            num = all(isinstance(v, (int, float)) for v in vals)
            cells += [_f(vals[1] - vals[0], "{:+" + fmt[2:].lstrip("+")) if num and fmt else "", cost]
        rows.append(cells)
    rows.append(["result"] + [r.verdict() for r in reports] + (["", ""] if two else []))
    return head, rows


def compare_text(reports, names):
    pairs = ordered(reports, names)
    head, rows = table([r for r, _ in pairs], [n for _, n in pairs])
    widths = [max(len(c[i]) for c in [head] + rows[:-1]) + 2 for i in range(len(head))]
    lines = ["".join(c.ljust(wd) for c, wd in zip(head, widths)).rstrip()]
    for cells in rows:
        lines.append("".join(c.ljust(wd) for c, wd in zip(cells, widths)).rstrip())
    lines.append("")
    lines += notes_lines([r for r, _ in pairs])
    return "\n".join(lines)


def notes_lines(reports):
    out = []
    for r in reports:
        ns = r.metrics.get("notes") or []
        out.append(f"Notes, set {r.metrics.get('set')}:" + (" none" if not ns else ""))
        out += [f"  {cid}: {text}" for cid, text in ns]
    return out


def md_cell(s):
    return str(s).replace("|", "/")


def markdown(reports, names, today=None):
    pairs = ordered(reports, names)
    reps, ids = [r for r, _ in pairs], [n for _, n in pairs]
    head, rows = table(reps, ids)
    by_set = {r.metrics.get("set"): (r, n) for r, n in pairs}
    out = ["# Wheel decision", "",
           f"Written by `pi/tools/wheel_trial.py --compare` on {today or datetime.date.today().isoformat()}, from the "
           "wheel trial runs below (docs/wheel_trial_test_sheet.md). Regenerate it the same way; do not edit the "
           "numbers by hand.", "",
           "Decided 2026-10-30: set B (75 mm soft rubber, foam-stuffed) is the chosen set. Set A (the hard wheels, "
           "tape off) is the baseline and the backup. This is not an A/B contest: set B has one hard gate (the creep "
           "spin reaches 360 by the gyro with no STALL), everything else is reported with what it costs.", "",
           "## Runs", ""]
    for ws in ("A", "B"):
        if ws in by_set:
            r, n = by_set[ws]
            out.append(f"- Set {ws} ({ROLES[ws]}): `{n}`. {r.verdict()}.")
    out += ["", "## Numbers", "", "| " + " | ".join(md_cell(c) or "measure" for c in head) + " |",
            "|" + "---|" * len(head)]
    out += ["| " + " | ".join(md_cell(c) for c in cells) + " |" for cells in rows]
    out += ["", "## Calibration", ""]
    for ws in ("A", "B"):
        if ws in by_set:
            m = by_set[ws][0].metrics
            out.append(f"- Set {ws}: ticks/mm by tape {_f(m.get('tpm_tape3') or m.get('tpm_tape'), '{:.3f}')} (ToF "
                       f"{_f(m.get('tpm_tof'), '{:.3f}')}, reference only; saved: {m.get('saved', 'no')}), ticks/deg at "
                       f"creep {_f(_g(m, 'spin_creep', 'tpd'), '{:.3f}')}, at slow "
                       f"{_f(_g(m, 'spin_slow', 'tpd'), '{:.3f}')} (saved: {m.get('yaw_saved', 'no')}).")
    out += ["", "## Notes from the runs", ""]
    for r in reps:
        ns = r.metrics.get("notes") or []
        out.append(f"Set {r.metrics.get('set')}:" + (" none" if not ns else ""))
        out += [f"- {cid}: {text}" for cid, text in ns]
        out.append("")
    return "\n".join(out)


def keep_corrections(old_text, new_text):
    """The hand-written '## Corrections' section of the file being replaced (up to the next '## ' heading), put back
    after the generated text, so regenerating the numbers never loses it."""
    if not old_text or "\n## Corrections" not in "\n" + old_text:
        return new_text
    start = ("\n" + old_text).index("\n## Corrections")
    rest = old_text[start:]
    nxt = rest.find("\n## ", 1)
    section = rest if nxt < 0 else rest[:nxt]
    return new_text.rstrip("\n") + "\n\n" + section.strip("\n") + "\n"


def find_runs(args):
    def path(a):
        p = Path(a)
        p = p if p.exists() else RUNS_DIR / a
        return p / "bridge.log" if p.is_dir() else p
    if args:
        return [path(a) for a in args]
    out = []
    for ws in ("A", "B"):
        runs = sorted(d for d in RUNS_DIR.glob(f"*-trial{ws}") if (d / "bridge.log").exists())
        if runs:
            out.append(runs[-1] / "bridge.log")
    if not out:
        raise SystemExit(f"no *-trialA or *-trialB run with a bridge.log in {RUNS_DIR}")
    return out


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("runs", nargs="*", help="run IDs, run folders or bridge.logs (default: newest trialA and trialB)")
    ap.add_argument("--md", help="also write the comparison as markdown to this file (two runs)")
    args = ap.parse_args(argv)
    cr = load_criteria()
    paths = find_runs(args.runs)
    reps = [analyze(p.read_text(errors="replace"), cr) for p in paths]
    for p, r in zip(paths, reps):
        print(f"\n=== {p.parent.name}  (wheel set {r.metrics.get('set')}, {r.role})")
        print(r.text())
    if len(reps) > 1:
        print("\n=== side by side")
        print(compare_text(reps, [p.parent.name for p in paths]))
        if args.md:
            md = Path(args.md)
            old = md.read_text() if md.exists() else ""
            md.write_text(keep_corrections(old, markdown(reps, [p.parent.name for p in paths])))
            print(f"\nwrote {args.md}")
    elif args.md:
        print(f"\n--md needs two runs (one per set); {args.md} not written")
    return 0 if all(r.passed for r in reps) else 1


if __name__ == "__main__":
    sys.exit(main())
