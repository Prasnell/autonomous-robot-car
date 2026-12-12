#!/usr/bin/env python3
"""YOLO live check (Demo 3, docs/find_orange_test_sheet.md part B): an orange on the floor at 0.5, 1.0, 1.5 and 2.0 m,
straight ahead and about 20 degrees left and right, with the camera and the real detector; then outward from 2.0 m
straight ahead until it is no longer detected.

Positions are from the front tyres: d is straight ahead along the car's axis to the orange's middle; the side marks
are 20 degrees off at the camera lens (35 mm behind the tyres), so (d + 35) x tan 20 to the side of the axis
(195, 377, 559 and 741 mm). The car does not move. At each mark: 3 s of frames (about 30 at 10 Hz), YOLO on each,
the orange's detection rate, its median bearing and distance (ground plane, robot/vision.py; the ToF fused inside
its centre cone when the ESP32 is connected).

Judged (pi/config/exit_criteria.yaml block yolo_check):
  detected   on at least detect_min of the frames
  bearing    within bearing_tol_deg of 0 or +-20 (left positive)
  distance   ground plane within dist_tol_frac of the true lens-to-middle distance, at the side marks (outside the
             ToF cone); straight ahead it is reported (the ToF may cover it)
  range      the longest distance straight ahead still detected on detect_min of the frames (reported)
Every sampled frame is saved (frames/, detections.jsonl): recorded data for replays.

Usage (robotd stopped: demo_down.sh; the YOLO venv):
  pi/tools/vpython pi/tools/yolo_check.py              # camera and ESP32 (ToF)
  pi/tools/vpython pi/tools/yolo_check.py --no-esp32   # camera only
  python3 pi/tools/yolo_check.py --analyze RUN         # judge an earlier run again (no YOLO needed)
  python3 pi/tools/test_yolo_check.py                  # against a simulated camera and detector
"""

import argparse
import json
import math
import statistics
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
sys.path.insert(0, str(Path(__file__).resolve().parent))
import yaml  # noqa: E402

from robot import wheels  # noqa: E402
from robot.runs import RUNS_DIR, PiClock, new_run  # noqa: E402

CRITERIA = Path(__file__).resolve().parents[1] / "config" / "exit_criteria.yaml"
TAG = "yolocheck"
LABEL = "orange"
DISTANCES = (500, 1000, 1500, 2000)
SIDES = (("ahead", 0.0), ("left", 20.0), ("right", -20.0))
RANGE_STEPS = (2250, 2500, 2750, 3000, 3500, 4000)
LENS_BEHIND_MM = wheels.camera_to_front_mm(wheels.BASE_SET)     # 35 (set B's; robot/wheels.py)


def load_criteria(path=CRITERIA):
    return yaml.safe_load(Path(path).read_text())["yolo_check"]


def side_offset(d, deg):
    """Mark's offset from the car's axis, mm, left positive."""
    return (d + LENS_BEHIND_MM) * math.tan(math.radians(deg))


def true_dist(d, deg):
    """Lens to the orange's middle on the floor."""
    return (d + LENS_BEHIND_MM) / math.cos(math.radians(deg))


def mark_name(d, side):
    return f"{side}_{d}"


class Check:
    def __init__(self, cam, detector, ask, run_dir, cr, tof=None, clock=None):
        from robot.lens import Lens
        self.cam, self.detector, self.ask, self.run_dir, self.cr = cam, detector, ask, run_dir, cr
        self.tof, self.clock = tof, clock or PiClock()
        self.lens = Lens()
        self.log = open(run_dir / "detections.jsonl", "a", buffering=1)
        self.notes = open(run_dir / "marks.jsonl", "a", buffering=1)
        (run_dir / "frames").mkdir(exist_ok=True)
        self.last_n = 0

    def sample(self, name, seconds):
        """seconds of frames: YOLO, fusion, saved. Returns the per-frame records."""
        import cv2
        from robot.vision import Obj, fuse
        end = time.monotonic() + seconds
        recs = []
        while time.monotonic() < end:
            frame, n, t = self.cam.get()
            if frame is None or n == self.last_n:
                time.sleep(0.01)
                continue
            self.last_n = n
            tof = self.tof() if self.tof else None
            objs = []
            for cls, conf, box in self.detector(frame):
                b = self.lens.bearing_deg((box[0] + box[2]) / 2, (box[1] + box[3]) / 2)
                objs.append(fuse(Obj(cls, conf, box, b), self.lens, tof, t))
            fname = f"{t:08d}.jpg"
            cv2.imwrite(str(self.run_dir / "frames" / fname), frame, [cv2.IMWRITE_JPEG_QUALITY, 85])
            rec = {"schema": "detections/1", "t_pi": t, "frame": fname, "mark": name, "heading_deg": None,
                   "tof": None if tof is None else {"c": tof["c"]}, "objects": [o.record() for o in objs], "tags": [],
                   "ms": {}}
            self.log.write(json.dumps(rec) + "\n")
            recs.append(rec)
            time.sleep(0.09)            # about 10 Hz, as robotd's vision loop
        return recs

    def mark(self, d, side, deg):
        name = mark_name(d, side)
        off = side_offset(d, deg)
        where = "on the axis" if deg == 0 else f"{abs(off):.0f} mm to the car's {side.upper()} of the axis"
        print(f"\n  SETUP: the orange's middle {d} mm straight ahead of the front tyres, {where} (mark {name}). "
              "Hands out of view.")
        a = self.ask("Press Enter when the orange is there (s skips this mark) ", f"place:{name}").strip().lower()
        if a == "s":
            self.notes.write(json.dumps({"mark": name, "skipped": True}) + "\n")
            return None
        self.notes.write(json.dumps({"mark": name, "d": d, "deg": deg, "offset_mm": round(off),
                                     "true_mm": round(true_dist(d, deg))}) + "\n")
        recs = self.sample(name, self.cr["sample_s"])
        r = judge_mark(recs, d, deg, self.cr)
        print("  " + r["line"])
        return r

    def close(self):
        self.log.close()
        self.notes.close()


def orange_of(rec):
    os_ = [o for o in rec["objects"] if o["class"] == LABEL]
    return max(os_, key=lambda o: o["conf"]) if os_ else None


def judge_mark(recs, d, deg, cr):
    """One mark's numbers and rows."""
    seen = [o for o in (orange_of(r) for r in recs) if o is not None]
    rate = len(seen) / len(recs) if recs else 0.0
    want = true_dist(d, deg)
    out = {"d": d, "deg": deg, "frames": len(recs), "rate": rate, "true_mm": want, "rows": []}
    name = f"{'ahead' if deg == 0 else 'left' if deg > 0 else 'right'} {d} mm"
    det_ok = rate >= cr["detect_min"]
    out["rows"].append((f"{name}: detected", "PASS" if det_ok else "FAIL",
                        f"{len(seen)} of {len(recs)} frames ({rate * 100:.0f}%, need {cr['detect_min'] * 100:.0f}%)"))
    if seen:
        b = statistics.median(o["bearing_deg"] for o in seen)
        g = [o["ground_mm"] for o in seen if o.get("ground_mm") is not None]
        f = [o["dist_mm"] for o in seen if o.get("dist_mm") is not None]
        gm = statistics.median(g) if g else None
        out.update(bearing=b, ground=gm, fused=statistics.median(f) if f else None,
                   src=statistics.mode(o["dist_src"] for o in seen) if seen else None,
                   conf=statistics.median(o["conf"] for o in seen))
        out["rows"].append((f"{name}: bearing", "PASS" if abs(b - deg) <= cr["bearing_tol_deg"] else "FAIL",
                            f"{b:+.1f} deg, want {deg:+.0f} +/- {cr['bearing_tol_deg']}"))
        err = None if gm is None else gm / want - 1
        dist_txt = (f"ground {gm:.0f} mm, true {want:.0f} ({err * 100:+.1f}%)" if gm is not None else
                    "no ground-plane distance (the bottom out of view or beyond 2.5 m)")
        if out.get("fused") is not None and out.get("src") == "tof":
            dist_txt += f"; fused {out['fused']:.0f} from the ToF"
        if deg == 0:
            out["rows"].append((f"{name}: distance", "INFO", dist_txt + " (inside the ToF cone: reported)"))
        else:
            ok = err is not None and abs(err) <= cr["dist_tol_frac"]
            out["rows"].append((f"{name}: distance", "PASS" if ok else "FAIL",
                                dist_txt + f", need within {cr['dist_tol_frac'] * 100:.0f}%"))
    out["line"] = "; ".join(f"{s} {n.split(': ')[1]} {t}" for n, s, t in out["rows"])
    return out


def analyze(run_dir, cr):
    """Every mark of a run from its logs: (rows, range_mm)."""
    recs = [json.loads(ln) for ln in (run_dir / "detections.jsonl").read_text().splitlines() if ln.strip()]
    marks = [json.loads(ln) for ln in (run_dir / "marks.jsonl").read_text().splitlines() if ln.strip()]
    rows, longest = [], None
    for m in marks:
        if m.get("skipped"):
            rows.append((f"{m['mark'].replace('_', ' ')} mm", "SKIPPED", "skipped at the prompt"))
            continue
        r = judge_mark([x for x in recs if x.get("mark") == m["mark"]], m["d"], m["deg"], cr)
        if m["mark"].startswith("range_"):
            ok = r["rate"] >= cr["detect_min"]
            rows.append((f"range {m['d']} mm", "INFO", f"{r['rate'] * 100:.0f}% of frames"
                         + (f", conf {r['conf']:.2f}" if r.get("conf") else "")))
            if ok and (longest is None or m["d"] > longest):
                longest = m["d"]
        else:
            rows += r["rows"]
            if m["deg"] == 0 and r["rate"] >= cr["detect_min"] and (longest is None or m["d"] > longest):
                longest = m["d"]
    rows.append(("longest range straight ahead", "INFO", f"{longest} mm from the front tyres" if longest else
                 "never detected straight ahead"))
    return rows, longest


def print_rows(rows):
    for n, s, t in rows:
        print(f"{s:<8}{n}: {t}")
    bad = [n for n, s, _ in rows if s == "FAIL"]
    print("YOLO CHECK: ALL PASS" if not bad else f"YOLO CHECK: {len(bad)} FAIL")
    return not bad


def main(argv=None, ask=input, runs_dir=None, cam=None, detector=None, tof=None, cr=None):
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--no-esp32", action="store_true", help="camera only (no ToF fusion)")
    ap.add_argument("--port", default=None, help="the ESP32 serial port (default the robot's)")
    ap.add_argument("--analyze", metavar="RUN", help="judge an earlier run again")
    ap.add_argument("--no-range", action="store_true", help="skip the range steps beyond 2 m")
    args = ap.parse_args(argv)
    cr = cr or load_criteria()
    if args.analyze:
        p = Path(args.analyze)
        p = p if p.exists() else (Path(runs_dir) if runs_dir else RUNS_DIR) / args.analyze
        rows, _ = analyze(p, cr)
        return 0 if print_rows(rows) else 1
    run_id, run_dir = new_run(TAG, {"tool": "yolo_check", "args": vars(args)}, frames=False,
                              **({"runs_dir": runs_dir} if runs_dir else {}))
    print(f"run_id={run_id}  folder={run_dir}")
    clock = PiClock()
    br = None
    if cam is None:
        from robot.camera import Camera
        cam = Camera(clock)
    if detector is None:
        from robot.vision import Detector
        print("loading the detector (pi/config/vision.yaml) ...")
        detector = Detector()
    if tof is None and not args.no_esp32:
        from robot.bridge import Bridge
        from robot.protocol import DEFAULT_PORT
        br = Bridge(args.port or DEFAULT_PORT, run_dir / "bridge.log", clock)
        br.go_remote()

        def tof():
            t = br.last_tof
            return None if t is None else {"c": t[1]["c"], "t_pi": t[0]}
    print("\nSETUP card: docs/find_orange_test_sheet.md part B. Car still on the floor, the marks taped beforehand. "
          "The orange is moved; the car is not.")
    chk = Check(cam, detector, ask, run_dir, cr, tof, clock)
    try:
        for d in DISTANCES:
            for side, deg in SIDES:
                chk.mark(d, side, deg)
        if not args.no_range:
            print("\n  RANGE: straight ahead from 2.0 m outward, until it is no longer detected.")
            misses = 0
            for d in RANGE_STEPS:
                name = f"range_{d}"
                print(f"\n  SETUP: the orange's middle {d} mm straight ahead of the front tyres, on the axis.")
                a = ask("Press Enter when it is there (s ends the range steps) ", f"place:{name}").strip().lower()
                if a == "s":
                    break
                chk.notes.write(json.dumps({"mark": name, "d": d, "deg": 0.0, "true_mm": round(true_dist(d, 0))})
                                + "\n")
                r = judge_mark(chk.sample(name, cr["sample_s"]), d, 0.0, cr)
                print(f"  {d} mm: {r['rate'] * 100:.0f}% of frames")
                misses = misses + 1 if r["rate"] < cr["detect_min"] else 0
                if misses:
                    break
    except KeyboardInterrupt:
        print("\nInterrupted")
    finally:
        chk.close()
        if br:
            br.close(stop=True)
        if hasattr(cam, "close"):
            cam.close()
    rows, longest = analyze(run_dir, cr)
    print(f"\n=== {run_id}  (python3 pi/tools/yolo_check.py --analyze {run_id})")
    ok = print_rows(rows)
    (run_dir / "summary.json").write_text(json.dumps({"rows": rows, "longest_mm": longest}, indent=1))
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
