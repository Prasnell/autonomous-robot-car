#!/usr/bin/env python3
"""Stage 06a speed sweep: VEL at each preset, then a step change, logging target vs measured wheel speed.

Runs on the bridge (pi/robot/bridge.py). For each segment it refreshes `VEL <t> <t> 1000` every 250 ms
(so the target is continuous and the wheels stop by themselves if the Pi stalls) and polls STATUS every
50 ms; ST carries the measured speeds vl / vr (stage 06a firmware). Segments:
  creep 130, slow 275, med 420, fast 555 mm/s   (hold 3 s wheels up, 2 s on the floor)
  step: 200 -> 420 -> 200 mm/s, 2 s each, without stopping
  stall (wheels up by default): you hold the left rear wheel, VEL 130 130 2000 must end in EVT STALL
Between segments: STOP and a short rest. On the floor it waits for Enter before each segment so you can
put the car back; it needs about 2 m of clear straight floor per segment (fast: 1.1 m).

Every serial line goes to ~/runs/<run_id>/bridge.log, with `NOTE event=phase seg=<name> target=<mm/s>`
at each target change and `NOTE event=seg_end` after each segment. pi/tools/check_s06a.py runs at the end.

Usage:
  python3 pi/tools/s06a_speed.py --surface up       # wheels up first
  python3 pi/tools/s06a_speed.py --surface floor    # then on the floor (add --stall to wedge a wheel)
  python3 pi/tools/s06a_speed.py --surface up --port /tmp/fake_esp32 --auto-yes   # against the fake
"""

import argparse
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import check_s06a  # noqa: E402
from robot.bridge import Bridge, BridgeError  # noqa: E402
from robot.protocol import DEFAULT_PORT  # noqa: E402
from robot.runs import PiClock, new_run  # noqa: E402

PRESETS = [("creep", 130), ("slow", 275), ("med", 420), ("fast", 555)]
STEP = [200, 420, 200]
VEL_REFRESH_S = 0.25
VEL_MS = 1000
POLL_S = 0.05
REST_S = 0.8                    # after STOP: brake hold (300 ms) and the wheels at rest


def auto_yes(prompt):
    a = "y" if "y/n" in prompt else ""
    print(prompt + a)
    return a


def hold(br, seg, target, seconds):
    """Hold one target for `seconds`: VEL refreshed every 250 ms, STATUS every 50 ms. Returns the last VEL."""
    br.note(event="phase", seg=seg, target=target)
    t0 = time.monotonic()
    next_vel = t0
    last = None
    while (now := time.monotonic()) - t0 < seconds:
        if now >= next_vel:
            last = br.send(f"VEL {target} {target} {VEL_MS}")
            next_vel += VEL_REFRESH_S
        br.send("STATUS")
        time.sleep(max(0.0, min(next_vel, now + POLL_S) - time.monotonic()))
        if last is not None and last.evt is not None and last.evt["kind"] not in ("CANCELLED", "DONE"):
            print(f"    {seg}: VEL ended by EVT {last.evt['kind']}")
            break
    return last


def end_segment(br, seg):
    br.note(event="seg_end", seg=seg)       # before the STOP: the judged window ends here
    br.send("STOP")
    t0 = time.monotonic()
    while time.monotonic() - t0 < REST_S:
        br.send("STATUS")
        time.sleep(POLL_S * 2)


def summary(br, mark):
    """Mean measured L/R over the last second of ST lines since `mark`."""
    st = [(t, m) for t, _, m in br.entries_since(mark) if m and m["type"] == "ST"]
    if not st:
        return "no ST"
    t_end = st[-1][0]
    late = [m for t, m in st if t >= t_end - 1000]
    return (f"measured L {sum(m['vl'] for m in late) / len(late):.0f}, "
            f"R {sum(m['vr'] for m in late) / len(late):.0f} mm/s (last second)")


def main(argv=None, ask=input, runs_dir=None):
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--surface", choices=("up", "floor"), required=True, help="wheels up, or on the floor")
    ap.add_argument("--port", default=DEFAULT_PORT)
    ap.add_argument("--hold", type=float, help="seconds per preset (default 3 wheels up, 2 on the floor)")
    stall = ap.add_mutually_exclusive_group()
    stall.add_argument("--stall", action="store_true", help="run the stall test (default wheels up only)")
    stall.add_argument("--no-stall", action="store_true", help="skip the stall test")
    ap.add_argument("--auto-yes", action="store_true", help="press Enter for every prompt (fake ESP32 only)")
    ap.add_argument("--tag", default="s06a")
    args = ap.parse_args(argv)
    if args.auto_yes:
        ask = auto_yes
    hold_s = args.hold or (3.0 if args.surface == "up" else 2.0)
    do_stall = args.stall or (args.surface == "up" and not args.no_stall)
    floor = args.surface == "floor"

    extra = {"tool": "s06a_speed", "port": args.port, "args": vars(args)}
    run_id, run_dir = new_run(args.tag, extra, frames=False, **({"runs_dir": runs_dir} if runs_dir else {}))
    print(f"run_id={run_id}  log={run_dir / 'bridge.log'}")
    br = Bridge(args.port, run_dir / "bridge.log", PiClock())
    ok = False
    try:
        hello = br.go_remote()
        print(f"ESP32: {hello[1]}")
        br.note(event="sweep_start", surface=args.surface, hold_s=hold_s, stall=int(do_stall))
        print(f"\nSpeed sweep, {'on the FLOOR' if floor else 'wheels UP'}. E-stop in hand.")
        if not floor:
            ask("Press Enter to start (all four wheels turn forward, getting faster) ")
        for name, target in PRESETS:
            if floor:
                ask(f"\n{name} {target} mm/s for {hold_s:.0f} s ({target * hold_s / 1000:.1f} m). "
                    "Car pointing at clear floor? Press Enter ")
            mark = br.mark()
            hold(br, name, target, hold_s)
            end_segment(br, name)
            print(f"  {name:5s} target {target} mm/s: {summary(br, mark)}")
        if floor:
            ask(f"\nstep 200 -> 420 -> 200 mm/s, 2 s each ({sum(STEP) * 2 / 1000:.1f} m). Clear floor? Press Enter ")
        mark = br.mark()
        for target in STEP:
            hold(br, "step", target, 2.0)
        end_segment(br, "step")
        print(f"  step  200 -> 420 -> 200: {summary(br, mark)}")
        if do_stall:
            print("\nStall test: hold the LEFT REAR wheel still" + (" (wedge something against it)" if floor else
                  " with your hand") + ". The wheels then get creep power for at most about 1 s.")
            ask("Holding it? Press Enter ")
            br.note(event="phase", seg="stall", target=130)
            v = br.send("VEL 130 130 2000")
            br.wait_done(v, 2.5)
            print(f"  stall: {'EVT ' + v.evt['kind'] if v.evt else 'no EVT'} "
                  f"{'(as expected)' if v.evt and v.evt['kind'] == 'STALL' else '(expected STALL)'}")
            end_segment(br, "stall")
            ask("Let go of the wheel. Press Enter ")
        br.note(event="sweep_end")
        ok = True
    except BridgeError as e:
        print(f"FAILED: {e}")
    except KeyboardInterrupt:
        print("\nInterrupted")
    finally:
        br.close(stop=True)

    rep = check_s06a.analyze((run_dir / "bridge.log").read_text(errors="replace"), check_s06a.load_criteria())
    print(f"\npython3 pi/tools/check_s06a.py {run_id}")
    print(rep.text())
    print("ALL PASS" if rep.passed else "NOT PASSED")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
