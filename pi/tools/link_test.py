#!/usr/bin/env python3
"""Stage 05 link test: Pi to ESP32 over the header UART, wheels up.

Phases, in this order, each optional:
  --checks    scripted checks (a) to (d). Before each step it says what you should see and waits
              for Enter. After (c) and (d) it asks y/n whether the wheels matched.
  soak        HB every 100 ms, MODE REMOTE, then a slow VEL refreshed every 250 ms and a STATUS
              every second, for --minutes (default 10). Every reply is tracked. --minutes 0 skips it.
  --watchdog  software watchdog test: VEL 200 200 3000 plus a STATUS in one write, then the Pi
              sends nothing at all (no HB, no STATUS) for 1.5 s. The ESP32 should send EVT 0 WATCHDOG
              about 500 ms after that STATUS (both times from its own clock, the ST and EVT ms fields)
              and cancel the VEL. Then the heartbeat resumes and it checks the ESP32 stayed IDLE.
  --watchdog-wire  the same test by pulling the wire at Pi pin 8 instead: the heartbeat becomes a
              STATUS poll every 100 ms with the VEL refreshing, so every line the ESP32 gets is
              answered with its own time. Instead of --watchdog, not with it.

The heartbeat runs from start to end. Every serial line, both directions, goes to
~/runs/<run_id>/bridge.log as `<t_pi> TX|RX <line>` (docs/logging.md), with `<t_pi> NOTE ...`
markers around each phase for pi/tools/check_s05.py, which runs on the log at the end.

Usage:
  python3 pi/tools/link_test.py --checks --watchdog   # the full stage 05 run
  python3 pi/tools/link_test.py                       # 10-minute soak only
  python3 pi/tools/link_test.py --checks-only         # checks (a) to (d) only, no soak, no watchdog
  python3 pi/tools/link_test.py --port /tmp/fake_esp32 --checks --watchdog --auto-yes   # against pi/sim/fake_esp32.py
"""

import argparse
import sys
import time
from pathlib import Path


sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import check_s05  # noqa: E402
from robot.bridge import Bridge, BridgeError  # noqa: E402
from robot.protocol import BAUD, DEFAULT_PORT, HB_MS  # noqa: E402
from robot.runs import PiClock, new_run  # noqa: E402

VEL_REFRESH_MS = 250            # soak: a new VEL this often...
VEL_MS = 1000                   # ...each lasting this long, so the wheels stop by themselves if the Pi stalls
STATUS_MS = 1000                # soak: STATUS this often
PROGRESS_S = 30

LinkError = BridgeError


def echo(t, line, m):
    """Print the RX lines worth seeing live: garbled lines, REJ, and EVTs other than CANCELLED and DONE."""
    if m is None:
        print(f"  RX not a known message: {line!r}")
    elif m["type"] == "REJ" or (m["type"] == "EVT" and (m["seq"] == 0 or m["kind"] not in ("CANCELLED", "DONE"))):
        print(f"  RX {line}")


def is_evt(seq, *kinds):
    return lambda m: m["type"] == "EVT" and m["seq"] == seq and (not kinds or m["kind"] in kinds)


def auto_yes(prompt):
    """--auto-yes: Enter for every prompt, y for the visual checks. Logged as auto=1; check_s05 accepts
    automatic answers only from the fake ESP32."""
    a = "y" if "y/n" in prompt else ""
    print(prompt + a)
    return a


auto_yes.auto = True


def go_remote(link):
    hello = link.go_remote()
    print(f"ESP32: {hello[1]}")


# ---------------- Scripted checks ----------------

STEPS = {
    "a": ("VEL 200 200 3000, then STOP 1 s later",
          "both sides turn forward for about 1 s, then stop. Expect EVT CANCELLED for the VEL."),
    "b": ("VEL 200 200 3000, then VEL 300 300 1000 1 s later",
          "both sides forward, a little faster after 1 s, stopping about 2 s after the start. "
          "Expect EVT CANCELLED for the first, EVT DONE for the second."),
    "c": ("VEL -200 -200 700",
          "all four wheels turn BACKWARD for about 0.7 s. Expect EVT DONE with negative dist."),
    "d": ("VEL 200 -200 3000",
          "LEFT wheels forward, RIGHT wheels backward, for 3 s (a clockwise pivot). "
          "Expect EVT DONE with negative deg."),
}

QUESTIONS = {
    "c": "Left front, left rear, right front and right rear all turning backward? y/n: ",
    "d": "Left front and left rear turning forward, right front and right rear turning backward? y/n: ",
}


def run_step(link, step, ask):
    what, see = STEPS[step]
    print(f"\n({step}) {what}\n    You should see: {see}")
    ask(f"    Press Enter to run ({step}) ")
    mark = link.mark()
    link.note(event="check_start", step=step)
    if step == "a":
        v = link.cmd("VEL 200 200 3000")
        time.sleep(1.0)
        s = link.cmd("STOP")
        link.wait_for(is_evt(v), 1.0, mark)
        time.sleep(0.5)
        st = link.cmd("STATUS")
        link.wait_for(lambda m: m["type"] == "ST", 0.5, mark)
        seqs = {v, s, st}
    elif step == "b":
        v1 = link.cmd("VEL 200 200 3000")
        time.sleep(1.0)
        v2 = link.cmd("VEL 300 300 1000")
        link.wait_for(is_evt(v2), 2.0, mark)
        seqs = {v1, v2}
    else:
        v = link.cmd(STEPS[step][0])
        link.wait_for(is_evt(v), 4.0, mark)
        seqs = {v}
    time.sleep(0.4)                         # brake hold, so the next step starts from rest
    link.note(event="check_end", step=step)
    for l in link.lines_for(seqs, mark):
        print(f"    RX {l}")
    if step in ("c", "d"):
        while True:
            a = ask("    " + QUESTIONS[step]).strip().lower()
            if a in ("y", "n"):
                break
        link.note(event="answer", step=step, wheels_ok=a, **({"auto": 1} if getattr(ask, "auto", False) else {}))


def run_checks(link, ask):
    print("\nScripted checks, wheels up. Heartbeat is running.")
    for step in "abcd":
        run_step(link, step, ask)


# ---------------- Soak ----------------

def run_soak(link, minutes, speed, ask):
    print(f"\nSoak: VEL {speed} {speed} {VEL_MS} every {VEL_REFRESH_MS} ms and STATUS every {STATUS_MS} ms "
          f"for {minutes} min. The wheels turn forward the whole time.")
    ask("Press Enter to start the soak (Ctrl+C stops it early) ")
    link.note(event="soak_start", minutes=minutes, speed=speed)
    t0 = time.monotonic()
    end = t0 + minutes * 60
    next_vel = next_st = t0
    next_prog = t0 + PROGRESS_S
    try:
        while (now := time.monotonic()) < end:
            if now >= next_vel:
                link.cmd(f"VEL {speed} {speed} {VEL_MS}")
                next_vel += VEL_REFRESH_MS / 1000
            if now >= next_st:
                link.cmd("STATUS")
                next_st += STATUS_MS / 1000
            if now >= next_prog:
                s = link.stats
                print(f"  {now - t0:5.0f} s  sent {s['sent']}  answered {s['answered']}  "
                      f"unanswered {link.unanswered()}  late {s['late']} (max {s['max_ack']} ms)  "
                      f"REJ {s['rej']}  TOF {s['tof']}  garbled {s['garbled']}")
                next_prog += PROGRESS_S
            time.sleep(max(0.0, min(next_vel, next_st, end) - time.monotonic()))
    except KeyboardInterrupt:
        print("\nSoak stopped early")
    link.cmd("STOP")
    time.sleep(0.5)
    link.note(event="soak_end")


# ---------------- Watchdog ----------------

def last_st_before(link, mark, trip):
    last = None
    for _, _, m in link.entries_since(mark):
        if m is trip[2]:
            return last
        if m and m["type"] == "ST":
            last = m
    return last


def check_idle_after(link, label):
    """After the trip: the ESP32 must be IDLE and refuse a VEL."""
    mark = link.mark()
    link.cmd("STATUS")
    st = link.wait_for(lambda m: m["type"] == "ST", 1.0, mark)
    v = link.cmd("VEL 200 200 500")
    r = link.wait_for(lambda m: m["type"] in ("ACK", "REJ") and m["seq"] == v, 1.0, mark)
    print(f"    RX {st[1] if st else 'no ST'}\n    VEL after {label}: {r[1] if r else 'no reply'} "
          f"(expect REJ {v} mode, wheels stay still)")
    time.sleep(0.6)


def run_watchdog(link, silence_ms, ask):
    print(f"\nWatchdog test, wheels up: VEL 200 200 3000, then the Pi goes completely silent for {silence_ms} ms.")
    print("    You should see: wheels start, then stop about half a second later. EVT 0 WATCHDOG arrives,\n"
          "    the VEL is cancelled, and after the heartbeat resumes the ESP32 stays IDLE and refuses a VEL.")
    ask("    Press Enter to start ")
    link.note(event="watchdog_start", method="silence")
    link.pause_heartbeat()
    time.sleep(0.15)                        # an HB already on its way finishes before the last line
    mark = link.mark()
    link.cmd("VEL 200 200 3000", "STATUS")  # one write: the ST says when the ESP32 got the last line
    t0 = time.monotonic()
    st = link.wait_for(lambda m: m["type"] == "ST", 0.3, mark)
    link.note(event="silence_start")
    time.sleep(max(0.0, t0 + silence_ms / 1000 - time.monotonic()))
    link.note(event="silence_end")
    link.resume_heartbeat()
    trip = link.wait_for(lambda m: m["type"] == "EVT" and m["seq"] == 0 and m["kind"] == "WATCHDOG", 0.0, mark)
    link.note(event="resumed")
    if not st:
        print("    No ST reply before the silence, so the trip time cannot be measured")
    if trip:
        last = last_st_before(link, mark, trip)
        gap = trip[2]["ms"] - last["ms"] if last else None
        print(f"    RX {trip[1]}  ({gap} ms after the last line the ESP32 got)")
    else:
        print(f"    No EVT 0 WATCHDOG during {silence_ms} ms of silence")
        link.cmd("STOP")
    check_idle_after(link, "the silence")
    link.note(event="watchdog_end")


def run_watchdog_wire(link, speed, ask):
    print("\nWatchdog test, wheels up. The heartbeat now runs as a STATUS poll every 100 ms, with the VEL "
          "still refreshing,\nso every line the ESP32 gets is answered with its own time.")
    print("    You should see: wheels turning. Pull the wire at Pi pin 8 (TX, goes to ESP32 GPIO 16).\n"
          "    About half a second later the wheels stop and EVT 0 WATCHDOG arrives. Leave GND and pin 10 in.")
    ask("    Press Enter to start, then pull the wire within 60 s ")
    link.pause_heartbeat()
    link.note(event="watchdog_start", method="wire")
    mark = link.mark()
    trip = None
    tick = 0
    nxt = time.monotonic()
    end = nxt + 60
    while time.monotonic() < end:
        if tick % 3 == 0:
            link.cmd(f"VEL {speed} {speed} {VEL_MS}", "STATUS")   # one write: the ST answers the VEL too
        else:
            link.cmd("STATUS")
        tick += 1
        nxt += HB_MS / 1000
        trip = link.wait_for(lambda m: m["type"] == "EVT" and m["seq"] == 0 and m["kind"] == "WATCHDOG",
                              max(0.0, nxt - time.monotonic()), mark)
        if trip:
            break
    link.resume_heartbeat()
    if not trip:
        print("    No EVT 0 WATCHDOG within 60 s")
        link.cmd("STOP")
        link.note(event="watchdog_end")
        return
    last_st = last_st_before(link, mark, trip)
    gap = trip[2]["ms"] - last_st["ms"] if last_st else None
    print(f"    RX {trip[1]}  ({gap} ms after the last answered line)")
    ask("    Put the wire back in Pi pin 8, then press Enter ")
    link.note(event="wire_reconnected")
    check_idle_after(link, "reconnect")
    link.note(event="watchdog_end")


# ---------------- Main ----------------

def main(argv=None, ask=input, runs_dir=None):
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--port", default=DEFAULT_PORT)
    ap.add_argument("--minutes", type=float, default=10.0, help="soak length, 0 skips the soak (default 10)")
    ap.add_argument("--speed", type=int, default=200, help="soak and watchdog VEL speed in mm/s (default 200)")
    ap.add_argument("--checks", action="store_true", help="scripted checks (a) to (d) before the soak")
    ap.add_argument("--checks-only", action="store_true", help="scripted checks only: no soak, no watchdog")
    wd = ap.add_mutually_exclusive_group()
    wd.add_argument("--watchdog", action="store_true", help="watchdog test after the soak: the Pi goes silent")
    wd.add_argument("--watchdog-wire", action="store_true", help="watchdog test by pulling the Pi pin 8 wire")
    ap.add_argument("--auto-yes", action="store_true",
                    help="answer every prompt (Enter, and y to the visual checks). For the fake ESP32 only")
    ap.add_argument("--tag", default="s05")
    args = ap.parse_args(argv)
    if args.checks_only:
        if args.watchdog or args.watchdog_wire:
            ap.error("--checks-only runs no watchdog test")
        args.checks, args.minutes = True, 0
    if args.auto_yes:
        if args.watchdog_wire:
            ap.error("--auto-yes cannot pull a wire; use --watchdog")
        ask = auto_yes

    cr = check_s05.load_criteria()
    extra = {"tool": "link_test", "port": args.port, "baud": BAUD, "args": vars(args)}
    run_id, run_dir = new_run(args.tag, extra, frames=False, **({"runs_dir": runs_dir} if runs_dir else {}))
    print(f"run_id={run_id}  log={run_dir / 'bridge.log'}")
    link = Bridge(args.port, run_dir / "bridge.log", PiClock(), ack_max_ms=cr["ack_max_ms"], on_line=echo)
    ok = False
    try:
        go_remote(link)
        if args.checks:
            run_checks(link, ask)
        if args.minutes > 0:
            run_soak(link, args.minutes, args.speed, ask)
        if args.watchdog:
            run_watchdog(link, cr["watchdog_silence_ms"], ask)
        if args.watchdog_wire:
            run_watchdog_wire(link, args.speed, ask)
        ok = True
    except LinkError as e:
        print(f"FAILED: {e}")
    except KeyboardInterrupt:
        print("\nInterrupted")
    finally:
        link.close(stop=True)

    rep = check_s05.analyze((run_dir / "bridge.log").read_text(errors="replace"), cr)
    print(f"\npython3 pi/tools/check_s05.py {run_id}")
    print(rep.text())
    print("ALL PASS" if rep.passed else "NOT PASSED (a phase you did not run shows as not run)")
    if args.checks_only:
        print(f"To combine with an earlier soak and watchdog: python3 pi/tools/check_s05.py <earlier run_id> {run_id}")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
