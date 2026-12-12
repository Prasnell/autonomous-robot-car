#!/usr/bin/env python3
"""Tests for pi/sim/fake_esp32.py, driven through pi/robot/bridge.py (so they test the bridge too).

Each case checks one robot_v21 behavior: replies, REJ reasons, the backward cap, Tier 0 from a
scripted obstacle and from a ToF stall, the watchdog, GRID, AUTO, and from stage 06 the motion commands
(DRIVE, TURN, ARC, UNTIL), preemption, timeouts, DOCK, POSE, ST fields and the speed-scaled Tier 0, and from
stage 04 the IMU (boot bias, gyro heading, IMU ON / OFF / ZERO / POLL, read failures and EVT 0 IMU), and from
fw 2.3.0 the wheel sets (WHEELS, refusals; fw 2.4.5 set C and ST pl pr il ir, a reboot keeps the set, units and the scaled Tier 0 on set B); fw 2.3.1 the
yaw calibration per set (WHEELS YAW, TURN and ARC refused without it, a TURN on set B with slip after saving it);
fw 2.4.0 gyro-based motion (TURN and ARC end on the gyro, the wheel travel cap, the DRIVE heading hold against a
drifting body, the gyro lost mid-move, EVT hs / de); fw 2.4.1 a gyro turn after a stray encoder edge (slow start); fw 2.4.3 / 2.4.4 IMU SCALE.
Run: python3 pi/sim/test_fake_esp32.py   (about 1 minute)
"""

import math
import sys
import tempfile
import threading
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from robot import wheels  # noqa: E402
from robot.bridge import Bridge  # noqa: E402
from robot.lens import Lens  # noqa: E402
from robot.runs import PiClock  # noqa: E402
import sim.fake_esp32 as fe  # noqa: E402
from sim.fake_esp32 import FakeEsp32, Scene  # noqa: E402

failures = []


def check(label, ok, detail=""):
    print(f"[{'ok' if ok else 'WRONG'}] {label}" + (f": {detail}" if detail else ""))
    if not ok:
        failures.append(label)


def session(scene=None, **kw):
    fake = FakeEsp32(scene, **kw)
    tmp = tempfile.TemporaryDirectory()
    br = Bridge(fake.port, Path(tmp.name) / "bridge.log", PiClock())
    return fake, br, tmp


def done(c, br, t=1.0):
    br.wait_done(c, t)
    return c


def end(fake, br, tmp):
    br.close(stop=True)
    fake.close()
    tmp.cleanup()


def test_boot_retry():
    """Job 4 (2026-10-30): a tool started while the ESP32 boots. MODE REMOTE is lost, the boot HELLO mode=IDLE comes
    1.3 s later (session 20261030-090000-s04); go_remote waits for it and sends MODE REMOTE again."""
    fake, br, tmp = session(boot_ms=1300)
    try:
        t = time.monotonic()
        err = None
        try:
            h = br.go_remote()
        except Exception as e:                               # noqa: BLE001
            h, err = None, e
        log = (Path(tmp.name) / "bridge.log").read_text()
        check("booting ESP32: go_remote retries after the boot HELLO and ends in REMOTE",
              h is not None and h[2]["mode"] == "REMOTE" and "event=go_remote_retry attempt=1 why=boot_HELLO_mode=IDLE"
              in log and log.count("MODE REMOTE") == 2, f"{err} {h}")
        check("...within the boot time plus one round trip (under 3 s)", time.monotonic() - t < 3.0,
              f"{time.monotonic() - t:.1f} s")
    finally:
        end(fake, br, tmp)
    fake, br, tmp = session()
    try:
        fake.boot_ms = 10 ** 9                               # never answers: fails after 3 tries with the reason
        try:
            br.go_remote(timeout_s=0.3, boot_s=0.3)
            msg = ""
        except Exception as e:                               # noqa: BLE001
            msg = str(e)
        check("silent ESP32: go_remote gives up after 3 tries, says why", "failed 3 times" in msg
              and "no reply" in msg, msg)
    finally:
        end(fake, br, tmp)


def test_replies():
    fake, br, tmp = session()
    try:
        c = done(br.send("VEL 200 200 500"), br)
        check("VEL in IDLE is REJ mode", c.reply and c.reply["reason"] == "mode", str(c.reply))
        br.go_remote()
        check("HELLO after MODE REMOTE", br.hello and br.hello[1]["mode"] == "REMOTE")
        for body, reason in (("VEL 200 200", "bad_args"), ("VEL 200 200 0", "bad_args"),
                             ("VEL 200 200 3001", "bad_args"), ("VEL 2x0 200 500", "bad_args"),
                             ("VEL -300 -300 1000", "backward_cap"), ("FLY 100 slow", "bad_verb"),
                             ("MODE FAST", "bad_args"), ("STOP now", "bad_args"), ("1 2 3 4 5 6 7 8", "bad_args")):
            c = done(br.send(body), br)
            check(f"{body!r} -> REJ {reason}", c.reply and c.reply["type"] == "REJ" and c.reply["reason"] == reason,
                  str(c.reply))
        c = done(br.send("STATUS"), br)
        check("STATUS -> ACK + ST", c.acked and c.st and c.st["mode"] == "REMOTE" and c.st["cmd"] == 0, str(c.st))
        c = done(br.send("GRID"), br)
        check("GRID -> 64 values, row 7 is the floor", c.grid and len(c.grid["grid"]) == 64
              and c.grid["grid"][56] == 550, str(c.grid and c.grid["grid"][:8]))
        tof = br.wait_until(lambda: br.last_tof, 0.5)
        check("TOF stream in REMOTE", tof and tof[1]["c"] == 2000, str(tof))

        v = done(br.send("VEL 200 200 1000"), br, 2.0)
        ran = v.evt and v.evt["dist"]
        check("VEL DONE after its time, dist close to commanded (speed controlled)", v.evt and v.evt["kind"] == "DONE"
              and 175 <= ran <= 225, str(v.evt))   # includes the start-up overshoot
        v1 = br.send("VEL 200 200 3000")
        br.wait_reply(v1)
        time.sleep(0.3)
        time.sleep(0.5)
        c = done(br.send("STATUS"), br)
        check("ST shows the VEL in flight and measured speeds near 200", c.st["cmd"] == v1.seq
              and 180 <= c.st["vl"] <= 220 and 180 <= c.st["vr"] <= 220, str(c.st))
        b = done(br.send("BRAKE"), br)
        br.wait_evt(v1, 0.5)
        check("BRAKE: ACK, VEL CANCELLED", b.acked and v1.evt and v1.evt["kind"] == "CANCELLED", str(v1.evt))
        p = done(br.send("VEL 200 -200 1000"), br, 2.0)
        check("pivot clockwise: negative deg", p.evt and p.evt["deg"] < -50 and abs(p.evt["dist"]) <= 15, str(p.evt))

        # 140 mm by command is allowed; open-loop wheels spinning 1.5x faster than asked reach 150 mm first.
        fake.speed_scale, fake.speed_control = 1.5, False
        c = done(br.send("VEL -200 -200 700"), br, 2.0)
        check("backward cap enforced on the encoders while running", c.evt and c.evt["kind"] == "DONE"
              and -160 <= c.evt["dist"] <= -150, str(c.evt))
        fake.speed_scale, fake.speed_control = 1.0, True

        m = done(br.send("MODE AUTO"), br)
        hello = br.wait_until(lambda: br.hello[1]["mode"] == "AUTO", 0.5)
        c = done(br.send("VEL 200 200 500"), br)
        check("AUTO: HELLO mode=AUTO, VEL is REJ mode", m.acked and hello and c.reply["reason"] == "mode")
    finally:
        end(fake, br, tmp)


def test_tier0():
    # Obstacle 100 mm away in column 7 only (outside the center columns) from 1.0 s to 1.6 s,
    # then a ToF stall from 2.5 s to 3.2 s.
    scene = Scene(obstacles=[(1.0, 1.6, 100, 7, 7)], stalls=[(2.5, 3.2)])
    fake, br, tmp = session(scene)
    try:
        br.go_remote()
        time.sleep(max(0.0, 0.6 - fake.ms() / 1000))
        v = done(br.send("VEL 200 200 3000"), br, 3.0)
        check("Tier 0 near from any column, center still reported, min= the zone that fired",
              v.evt and v.evt["kind"] == "TIER0" and v.evt["why"] == "near" and v.evt["center"] == 2000
              and v.evt.get("min") == 100 and 950 <= v.evt["ms"] <= 1100, str(v.evt))
        b = done(br.send("VEL -200 -200 500"), br, 1.5)
        check("backward is not stopped by Tier 0 near", b.evt and b.evt["kind"] == "DONE", str(b.evt))
        time.sleep(max(0.0, 2.3 - fake.ms() / 1000))
        v = done(br.send("VEL 200 200 3000"), br, 3.0)
        check("Tier 0 stale when frames stop for 250 ms", v.evt and v.evt["kind"] == "TIER0" and v.evt["why"] == "stale"
              and 2650 <= v.evt["ms"] <= 2800, str(v.evt))   # last frame before 2.5 s, plus 250 ms
    finally:
        end(fake, br, tmp)


def test_stall():
    # Left wheel held from 1.0 s to 3.0 s.
    fake, br, tmp = session(Scene(wheel_stalls=[(1.0, 3.0, "L")]))
    try:
        br.go_remote()
        time.sleep(max(0.0, 1.0 - fake.ms() / 1000))
        v = br.send("VEL 130 130 3000")
        t_sent = fake.ms()
        br.wait_done(v, 2.0)
        took = v.evt and v.evt["ms"] - t_sent
        check("held wheel: EVT STALL 500 to 600 ms after the VEL", v.evt and v.evt["kind"] == "STALL"
              and 500 <= took <= 620, f"{v.evt} after {took} ms")
        # Refreshing the VEL every 250 ms must not keep restarting the stall timer.
        time.sleep(max(0.0, 1.9 - fake.ms() / 1000))
        last = None
        t0 = fake.ms()
        while fake.ms() - t0 < 1000 and not (last and last.evt):
            last = br.send("VEL 130 130 1000")
            time.sleep(0.25)
        br.wait_done(last, 1.0)
        kinds = [c.evt["kind"] for c in br.done if c.verb == "VEL" and c.evt and c.t >= 0][-4:]
        check("held wheel with the VEL refreshed: still EVT STALL", "STALL" in kinds, str(kinds))
        time.sleep(max(0.0, 3.2 - fake.ms() / 1000))
        v = done(br.send("VEL 130 130 1000"), br, 2.0)
        check("wheel free again: VEL DONE, no STALL", v.evt and v.evt["kind"] == "DONE", str(v.evt))
    finally:
        end(fake, br, tmp)


def test_slow_stall():
    # Left wheel dragging at 4% of its speed from 1.0 to 3.0 s (6 to 22 mm/s as the controller raises the PWM to 255:
    # at least 15 ticks/s, so the tick rule never fires), then at 40% from 3.5 to 5.5 s (the controller gets it over
    # 25% of target).
    fake, br, tmp = session(Scene(wheel_stalls=[(1.0, 3.0, "L", 0.04), (3.5, 5.5, "L", 0.4)]))
    try:
        br.go_remote()
        time.sleep(max(0.0, 1.0 - fake.ms() / 1000))
        v = br.send("VEL 130 130 3000")
        t_sent = fake.ms()
        br.wait_done(v, 2.0)
        took = v.evt and v.evt["ms"] - t_sent
        check("wheel dragging at 4%: EVT STALL 800 to 950 ms after the VEL (300 ms grace + 500 ms)",
              v.evt and v.evt["kind"] == "STALL" and 800 <= took <= 950, f"{v.evt} after {took} ms")
        time.sleep(max(0.0, 3.6 - fake.ms() / 1000))
        v = done(br.send("VEL 130 130 1500"), br, 2.5)
        check("wheel dragging at 40%: VEL DONE, no STALL", v.evt and v.evt["kind"] == "DONE", str(v.evt))
    finally:
        end(fake, br, tmp)


def test_watchdog():
    fake, br, tmp = session()
    try:
        br.go_remote()
        br.pause_heartbeat()
        time.sleep(0.15)
        mark = br.mark()
        v, s = br.send("VEL 200 200 3000", "STATUS")
        br.wait_done(s, 0.3)
        trip = br.wait_for(lambda m: m["type"] == "EVT" and m["seq"] == 0 and m["kind"] == "WATCHDOG", 1.5, mark)
        br.resume_heartbeat()
        gap = trip and trip[2]["ms"] - s.st["ms"]
        check("watchdog trips 500 to 520 ms after the last line", trip and 500 <= gap <= 520, f"{gap} ms")
        check("watchdog cancels the VEL", v.evt and v.evt["kind"] == "CANCELLED")
        c = done(br.send("STATUS"), br)
        check("IDLE after the trip, until a new MODE REMOTE", c.st and c.st["mode"] == "IDLE")
        check("bridge saw one watchdog trip", len(br.watchdog_trips) == 1)
    finally:
        end(fake, br, tmp)


def near(v, want, tol):
    return v is not None and abs(v - want) <= tol


def test_motion():
    fake, br, tmp = session()
    try:
        c = done(br.send("DRIVE 100 slow"), br)
        check("DRIVE in IDLE is REJ mode", c.reply and c.reply["reason"] == "mode", str(c.reply))
        br.go_remote()
        for body, reason in (("DRIVE 0 slow", "bad_args"), ("DRIVE 100 warp", "bad_args"), ("DRIVE 3001 slow", "bad_args"),
                             ("DRIVE 100", "bad_args"), ("DRIVE -151 creep", "backward_cap"), ("TURN 0 slow", "bad_args"),
                             ("TURN 361 slow", "bad_args"), ("ARC 299 90 slow", "bad_args"), ("ARC 400 0 slow", "bad_args"),
                             ("UNTIL 10 slow 500", "bad_args"), ("UNTIL 300 slow 0", "bad_args"), ("DOCK MAYBE", "bad_args"),
                             ("POSE SET 1 2", "bad_args"), ("POSE MOVE", "bad_args")):
            c = done(br.send(body), br)
            check(f"{body!r} -> REJ {reason}", c.reply and c.reply["type"] == "REJ" and c.reply["reason"] == reason,
                  str(c.reply))
        c = done(br.send("POSE RESET"), br)
        check("POSE RESET -> ACK", c.acked)
        for body, key, want, tol in (("DRIVE 300 med", "dist", 300, 15), ("DRIVE -100 creep", "dist", -100, 10),
                                     ("TURN 90 slow", "deg", 90, 4), ("TURN -45 creep", "deg", -45, 3)):
            d = done(br.send(body), br, 6.0)
            check(f"{body}: EVT DONE, {key} close to {want}", d.evt and d.evt["kind"] == "DONE" and near(d.evt[key], want, tol),
                  str(d.evt))
        a = done(br.send("ARC 400 90 slow"), br, 8.0)
        check("ARC 400 90 slow: DONE, deg near 90, dist near 628 (R x angle)", a.evt and a.evt["kind"] == "DONE"
              and near(a.evt["deg"], 90, 5) and near(a.evt["dist"], 628, 60), str(a.evt))
        st = done(br.send("STATUS"), br).st
        # 300 forward, 100 back, turns in place, then the quarter arc of radius 400 from heading 45: about
        # x = 200 + 400 (sin 135 - sin 45) = 200, y = 400 (cos 45 - cos 135) = 566
        check("pose after the sequence: x near 200, y near 566, h near 135", near(st["x"], 200, 40)
              and near(st["y"], 566, 40) and near(st["h"], 135, 6), str(st))
        c = done(br.send("POSE SET 1000 -500 45"), br)
        st = done(br.send("STATUS"), br).st
        check("POSE SET -> ST x=1000 y=-500 h=45", c.acked and (st["x"], st["y"], st["h"]) == (1000, -500, 45), str(st))

        d1 = br.send("DRIVE 2000 slow")
        time.sleep(0.4)
        st = done(br.send("STATUS"), br).st
        check("ST during a DRIVE: cmd, preset, t0 scaled for slow", st["cmd"] == d1.seq and st["preset"] == "slow"
              and 195 <= st["t0"] <= 210, str(st))
        t1 = br.send("TURN 30 slow")
        br.wait_done(t1, 4.0)
        check("TURN preempts DRIVE: DRIVE CANCELLED, TURN DONE", d1.evt and d1.evt["kind"] == "CANCELLED"
              and t1.evt and t1.evt["kind"] == "DONE", f"{d1.evt} / {t1.evt}")
        d2 = br.send("DRIVE 2000 fast")
        time.sleep(0.3)
        s1 = done(br.send("STOP"), br)
        br.wait_evt(d2, 0.5)
        check("STOP preempts DRIVE: CANCELLED", s1.acked and d2.evt and d2.evt["kind"] == "CANCELLED", str(d2.evt))
        time.sleep(0.5)

        u = done(br.send("UNTIL 300 slow 250"), br, 4.0)
        check("UNTIL with nothing ahead stops at max_mm: DONE why=max, dist near 250", u.evt and u.evt["kind"] == "DONE"
              and u.evt["why"] == "max" and near(u.evt["dist"], 250, 15), str(u.evt))

        c = done(br.send("DOCK ON"), br)
        st = done(br.send("STATUS"), br).st
        check("DOCK ON: ACK, ST dock=1", c.acked and st["dock"] == 1, str(st))
        c = done(br.send("DRIVE 100 slow"), br)
        check("DOCK then a slow DRIVE: REJ dock_needs_creep", c.reply and c.reply["reason"] == "dock_needs_creep", str(c.reply))
        st = done(br.send("STATUS"), br).st
        check("the refused command used DOCK up: ST dock=0", st["dock"] == 0, str(st))
        done(br.send("DOCK ON"), br)
        c = done(br.send("TURN 30 creep"), br)
        check("DOCK then TURN creep: REJ dock_needs_creep (DRIVE forward or UNTIL only)",
              c.reply and c.reply["reason"] == "dock_needs_creep", str(c.reply))
        done(br.send("DOCK ON"), br)
        done(br.send("DOCK OFF"), br)
        st = done(br.send("STATUS"), br).st
        check("DOCK OFF disarms", st["dock"] == 0, str(st))
    finally:
        end(fake, br, tmp)


def test_no_cal_and_timeout():
    fake, br, tmp = session(calibrated=False)
    try:
        br.go_remote()
        c = done(br.send("DRIVE 100 slow"), br)
        v = done(br.send("VEL 130 130 300"), br, 1.5)
        check("no yaw calibration: DRIVE is REJ no_cal, VEL still runs", c.reply and c.reply["reason"] == "no_cal"
              and v.evt and v.evt["kind"] == "DONE", f"{c.reply} / {v.evt}")
    finally:
        end(fake, br, tmp)
    # Wheels at 8% of their speed (44 mm/s at full PWM, above the 25% of creep that STALL needs):
    # DRIVE 300 creep (timeout 300 / 130 x 2 s + 1.5 s = 6115 ms) cannot finish.
    fake, br, tmp = session(speed_scale=0.08)
    try:
        br.go_remote()
        d = br.send("DRIVE 300 creep")
        br.wait_reply(d)
        t_ack = fake.ms()
        br.wait_done(d, 8.0)
        took = d.evt and d.evt["ms"] - t_ack
        check("slow wheels: EVT TIMEOUT about 6.1 s after the DRIVE, no STALL", d.evt and d.evt["kind"] == "TIMEOUT"
              and 6000 <= took <= 6250, f"{d.evt} after {took} ms")
    finally:
        end(fake, br, tmp)


def test_scaled_tier0():
    # Wheels up, so obstacles stay where they are:
    #   2.0 to 3.5 s: 220 mm ahead. Under fast's threshold (258), over creep's (175).
    #   5.0 to 5.06 s: 200 mm for at most one frame (a ToF dip).
    fake, br, tmp = session(Scene(obstacles=[(2.0, 3.5, 220, 2, 5), (5.0, 5.06, 200, 2, 5)]))
    try:
        br.go_remote()
        time.sleep(max(0.0, 1.2 - fake.ms() / 1000))
        v = done(br.send("VEL 555 555 3000"), br, 3.0)
        check("fast, something at 220 mm: TIER0 near with t0 about 258", v.evt and v.evt["kind"] == "TIER0"
              and v.evt["why"] == "near" and 250 <= v.evt["t0"] <= 265 and v.evt["center"] == 220, str(v.evt))
        time.sleep(max(0.0, 2.3 - fake.ms() / 1000))
        v = done(br.send("VEL 130 130 1000"), br, 2.0)
        check("creep, same 220 mm: no Tier 0 (threshold 175)", v.evt and v.evt["kind"] == "DONE", str(v.evt))
        time.sleep(max(0.0, 4.0 - fake.ms() / 1000))
        v = done(br.send("VEL 555 555 2000"), br, 3.0)
        check("fast through a one-frame dip to 200 mm: no Tier 0 (two frames needed)", v.evt and v.evt["kind"] == "DONE",
              str(v.evt))
    finally:
        end(fake, br, tmp)


def test_until_and_dock():
    # Wheels down: the obstacle gets closer as the car drives. A wall 700 mm ahead from the start.
    scene = Scene(obstacles=[(0.0, 1e9, 700, 0, 7)], wheels_up=False)
    fake, br, tmp = session(scene)
    try:
        br.go_remote()
        u = done(br.send("UNTIL 300 slow 2000"), br, 5.0)
        check("UNTIL 300 slow toward a wall at 700: DONE why=tof, about 400 mm driven", u.evt and u.evt["kind"] == "DONE"
              and u.evt["why"] == "tof" and 360 <= u.evt["dist"] <= 420, str(u.evt))
        c = done(br.send("UNTIL 60 creep 1000"), br, 6.0)
        # Two frames under 175 in a row (about 80 ms apart in the fake): the car covers about 20 mm meanwhile,
        # which is the latency TIER0_LATENCY_MS budgets for. It must still stop clear of the 150 mm hard line.
        check("UNTIL 60 creep without DOCK: Tier 0 (t0 175) stops it 150 to 180 mm out", c.evt and c.evt["kind"] == "TIER0"
              and 150 <= c.evt["center"] <= 180 and 170 <= c.evt["t0"] <= 180, str(c.evt))
        done(br.send("DOCK ON"), br)
        c = done(br.send("UNTIL 125 creep 1000"), br, 6.0)
        tof = br.wait_until(lambda: br.last_tof, 0.3)
        check("DOCK ON, UNTIL 125 creep (75 mm stand-off + 50 mm setback): DONE why=tof, ends 110 to 135 mm from the "
              "wall", c.evt and c.evt["kind"] == "DONE" and c.evt["why"] == "tof" and 110 <= tof[1]["c"] <= 135,
              f"{c.evt}, TOF c={tof[1]['c']}")
        done(br.send("DOCK ON"), br)
        c = done(br.send("UNTIL 40 creep 1000"), br, 6.0)
        check("DOCK ON, UNTIL 40 creep (aiming past the backstop): Tier 0 at 80 fires, ToF 65 to 80 mm",
              c.evt and c.evt["kind"] == "TIER0" and c.evt["t0"] == 80 and 65 <= c.evt["center"] <= 80, str(c.evt))
        d = done(br.send("DRIVE 30 creep"), br, 3.0)
        check("after the docked command, Tier 0 is back at 150: a creep DRIVE is stopped", d.evt and d.evt["kind"] == "TIER0"
              and d.evt["t0"] == 150, str(d.evt))
        b = done(br.send("DRIVE -100 creep"), br, 3.0)
        check("backing away is allowed", b.evt and b.evt["kind"] == "DONE" and near(b.evt["dist"], -100, 10), str(b.evt))
    finally:
        end(fake, br, tmp)


def imu_evt(br, since, state, timeout_s):
    return br.wait_for(lambda m: m["type"] == "EVT" and m["seq"] == 0 and m["kind"] == "IMU" and m["state"] == state,
                       timeout_s, since)


def near_deg(v, want, tol):
    return v is not None and abs((v - want + 180) % 360 - 180) <= tol


def test_imu():
    # Body turned 90 left by hand at 3-4 s, IMU reads failing at 9-9.5 s.
    fake, br, tmp = session(Scene(on_stand=True, hand_turns=[(3.0, 4.0, 90)], imu_fails=[(9.0, 9.5)]))
    try:
        mark = br.mark()
        br.go_remote()
        c = done(br.send("STATUS"), br)
        check("boot: imu=init, heading from the encoders, i2c scan in ST", c.st["imu"] == "init" and c.st["hs"] == "enc"
              and c.st["i2c"] == "0x33,0x6A" and c.st["imuon"] == 1, str(c.st))
        e = imu_evt(br, mark, "ok", 3.5)
        check("still 2.5 s: EVT 0 IMU ok=1 state=ok why=bias_ready", e and e[2]["ok"] == 1 and e[2]["why"] == "bias_ready",
              str(e))
        time.sleep(0.1)                         # the first healthy cycle still uses the encoders (no change to take yet)
        c = done(br.send("STATUS"), br)
        check("then ST imu=ok hs=gyro, decimals parsed as floats", c.st["imu"] == "ok" and c.st["hs"] == "gyro"
              and isinstance(c.st["hg"], float) and isinstance(c.st["he"], float), str(c.st))
        time.sleep(max(0.0, 4.3 - (time.monotonic() - fake.t0)))
        c = done(br.send("STATUS"), br)
        check("hand turn 90 left: hg and h +90, he 0", near(c.st["hg"], 90, 1) and near(c.st["h"], 90, 1)
              and near(c.st["he"], 0, 0.5), str(c.st))
        done(br.send("IMU ZERO"), br)
        c = done(br.send("STATUS"), br)
        check("IMU ZERO: hg 0, the pose keeps h 90", near(c.st["hg"], 0, 0.2) and near(c.st["h"], 90, 1), str(c.st))
        done(br.send("IMU OFF"), br)
        v = done(br.send("TURN 90 slow"), br, 5.0)
        c = done(br.send("STATUS"), br)
        check("IMU OFF, TURN 90 on the stand: hs=enc, h and he follow the encoders, hg stays (body still)",
              c.st["hs"] == "enc" and near_deg(c.st["h"], 90 + v.evt["deg"], 2) and near(c.st["he"], v.evt["deg"], 2)
              and near(c.st["hg"], 0, 0.5), f"{v.evt} {c.st}")
        done(br.send("IMU ON"), br)
        v = done(br.send("TURN -90 slow"), br, 5.0)
        c = done(br.send("STATUS"), br)
        check("IMU ON, TURN -90 on the stand: the gyro sees no turn, so h does not move", c.st["hs"] == "gyro"
              and near_deg(c.st["h"], 90 + 90, 3) and near(c.st["hg"], 0, 0.5), f"{v.evt} {c.st}")
        check("fw 2.4.0: ...and the TURN ends on the wheel travel cap: EVT TIMEOUT hs=gyro, encoders about 1.5 x 90",
              v.evt and v.evt["kind"] == "TIMEOUT" and v.evt.get("hs") == "gyro" and -150 <= v.evt.get("de", 0) <= -130,
              str(v.evt))
        for body in ("IMU", "IMU MAYBE", "IMU POLL", "IMU ZERO NOW", "IMU POLL ZERO"):
            c = done(br.send(body), br)
            check(f"{body!r} -> REJ bad_args", c.reply and c.reply["reason"] == "bad_args", str(c.reply))
        e = imu_evt(br, mark, "bad", 9.6 - (time.monotonic() - fake.t0) + 0.5)
        m1 = br.mark()
        check("reads failing: EVT 0 IMU ok=0 state=bad why=reads", e and e[2]["ok"] == 0 and e[2]["why"] == "reads", str(e))
        c = done(br.send("STATUS"), br)
        check("while bad: hs=enc, ifl counts the failed reads", c.st["hs"] == "enc" and c.st["imu"] == "bad"
              and c.st["ifl"] >= 5, str(c.st))
        e = imu_evt(br, m1, "ok", 3.0)
        check("reads back: retried, EVT 0 IMU ok=1 why=recovered", e and e[2]["why"] == "recovered", str(e))
        m2 = br.mark()
        done(br.send("IMU POLL OFF"), br)
        e = imu_evt(br, m2, "paused", 0.5)
        c = done(br.send("STATUS"), br)
        check("IMU POLL OFF: state paused, no IMU reads, hs=enc", e and c.st["imu"] == "paused" and c.st["irn"] == 0
              and c.st["hs"] == "enc", str(c.st))
        done(br.send("IMU POLL ON"), br)
        e = imu_evt(br, m2, "ok", 0.5)
        check("IMU POLL ON: ok again (bias kept)", e is not None, str(e))
    finally:
        end(fake, br, tmp)
    fake, br, tmp = session(imu=False)
    try:
        br.go_remote()
        c = done(br.send("STATUS"), br)
        check("no IMU: imu=none, i2c 0x33 only, heading from the encoders", c.st["imu"] == "none"
              and c.st["i2c"] == "0x33" and c.st["hs"] == "enc", str(c.st))
    finally:
        end(fake, br, tmp)


def st_of(br):
    return done(br.send("STATUS"), br).st


def mean_t0(br, secs):
    """ST t0 over the last part of a running VEL, polled at 10 Hz."""
    vals = []
    end_t = time.monotonic() + secs
    while time.monotonic() < end_t:
        st = st_of(br)
        if st and st["cmd"]:
            vals.append(st["t0"])
        time.sleep(0.1)
    return sum(vals) / len(vals) if vals else None


def test_wheels_pi():
    lens = Lens()
    wheels.set_active("A")
    d_a = lens.ground_distance(320, 300)
    wheels.set_active("B")
    d_b = lens.ground_distance(320, 300)
    wheels.set_active("A")
    check("Lens follows the wheel set: the same pixel row is farther with the camera 3 mm higher (3.4%, B 73.5 loaded)",
          d_a and d_b and abs(d_b / d_a - 90.0 / 87.0) < 1e-9, f"A {d_a:.1f} B {d_b:.1f}")
    check("wheels.note: a HELLO without wheels= (fw before 2.3.0) means the base set A",
          not wheels.note({"type": "HELLO", "fw": "2.2.1-imu"}) and wheels.active() == "A"
          and wheels.note({"type": "ST", "wheels": "B"}) and wheels.active() == "B"
          and wheels.note({"type": "HELLO"}) and wheels.active() == "A")


def test_wheels():
    flash = {}
    fake, br, tmp = session(flash=flash)
    try:
        time.sleep(0.3)                                      # the boot HELLO (mode=IDLE) goes out first
        br.go_remote()
        h = br.hello
        check("HELLO wheels=A tpd=7.006 ycal=1 (nothing saved: set A uses the car's yaw calibration)",
              h and h[1].get("wheels") == "A" and h[1].get("tpd") == 7.006 and h[1].get("ycal") == 1, str(h))
        st = st_of(br)
        check("ST wheels=A tpm=2.29 wcal=1 tpd=7.006 ycal=1, el / er counts", st["wheels"] == "A" and st["tpm"] == 2.29
              and st["wcal"] == 1 and "el" in st and "er" in st and st["tpd"] == 7.006 and st["ycal"] == 1, str(st))
        for body in ("WHEELS", "WHEELS D", "WHEELS CAL B", "WHEELS CAL B x", "WHEELS CAL B 5.0", "WHEELS CAL B 1.0",
                     "WHEELS CAL D 2.1"):
            c = done(br.send(body), br)
            check(f"{body!r} -> REJ bad_args", c.reply and c.reply.get("reason") == "bad_args", str(c.reply))
        v = br.send("VEL 200 200 2000")
        br.wait_reply(v)
        c = done(br.send("WHEELS B"), br)
        check("WHEELS while a command runs: REJ busy", c.reply and c.reply.get("reason") == "busy", str(c.reply))
        done(br.send("STOP"), br)
        time.sleep(0.4)

        c = done(br.send("WHEELS B"), br)
        st = st_of(br)
        check("WHEELS B: ACK, ST wheels=B tpm=2.103 (2.29 x 67.5 / 73.5) wcal=0", c.acked and st["wheels"] == "B"
              and st["tpm"] == 2.103 and st["wcal"] == 0, str(st))
        check("Pi side follows ST: set B, camera 90 mm and ToF 123 mm up (A's 87 / 120 plus 3)",
              wheels.active() == "B" and wheels.camera_height_mm() == 90.0 and wheels.tof_height_mm() == 123.0,
              f"{wheels.active()} {wheels.camera_height_mm()} {wheels.tof_height_mm()}")
        for body in ("DRIVE 200 slow", "TURN 90 slow", "ARC 400 90 slow", "UNTIL 300 creep 500"):
            c = done(br.send(body), br)
            check(f"set B uncalibrated: {body!r} -> REJ uncalibrated", c.reply and c.reply.get("reason") == "uncalibrated",
                  str(c.reply))
        c = done(br.send("VEL -300 -300 1000"), br)
        check("set B uncalibrated: the backward cap REJ still comes first", c.reply
              and c.reply.get("reason") == "backward_cap", str(c.reply))

        # Uncalibrated: Tier 0's measured speed is divided by 0.85, so a creep VEL's t0 is above creep's 175.
        fake.mounted = "B"
        v = br.send("VEL 130 130 2500")
        br.wait_reply(v)
        time.sleep(1.0)
        t0_uncal = mean_t0(br, 1.0)
        br.wait_evt(v, 2.0)
        check("set B uncalibrated: VEL runs, and its ST t0 is above A's creep 175 (never weaker on a guess)",
              v.evt and v.evt["kind"] == "DONE" and t0_uncal is not None and t0_uncal >= 177, f"t0 {t0_uncal}")
        c = done(br.send("STOP"), br)
        check("set B uncalibrated: STOP works", c.acked)

        # Fast toward something at 220 mm on set B: the scaled Tier 0 still stops it (t0 about 258 or more).
        fake.scene.obstacles.append((fake.ms() / 1000, 1e9, 220, 2, 5))
        time.sleep(0.2)
        v = done(br.send("VEL 555 555 2000"), br, 2.5)
        check("set B uncalibrated: fast VEL with a target at 220 mm stopped by the scaled Tier 0", v.evt
              and v.evt["kind"] == "TIER0" and v.evt["why"] == "near" and v.evt["t0"] >= 255, str(v.evt))
        fake.scene.obstacles.clear()
        time.sleep(0.6)

        c = done(br.send("WHEELS CAL B 2.10"), br)
        st = st_of(br)
        check("WHEELS CAL B 2.10: ACK, ST tpm=2.1 wcal=1", c.acked and st["tpm"] == 2.1 and st["wcal"] == 1, str(st))
        p0 = (fake.wl.pos + fake.wr.pos) / 2
        d = done(br.send("DRIVE 300 slow"), br, 5.0)
        true_mm = (fake.wl.pos + fake.wr.pos) / 2 - p0
        check("set B calibrated (true 2.10): DRIVE 300 accepted, EVT dist and the true travel within 5% of 300",
              d.evt and d.evt["kind"] == "DONE" and abs(d.evt["dist"] - 300) <= 15 and abs(true_mm - 300) <= 15,
              f"{d.evt} true {true_mm:.0f} mm")
        v = br.send("VEL 275 275 2500")
        br.wait_reply(v)
        time.sleep(1.2)
        p1, t1 = (fake.wl.pos + fake.wr.pos) / 2, time.monotonic()
        st = st_of(br)
        time.sleep(0.8)
        true_v = ((fake.wl.pos + fake.wr.pos) / 2 - p1) / (time.monotonic() - t1)
        t0_cal = mean_t0(br, 0.3)
        br.wait_evt(v, 2.0)
        check("set B calibrated: slow VEL measured and true speed both near 275 (within 6%)",
              abs(st["vl"] - 275) <= 17 and abs(true_v - 275) <= 17, f"vl {st['vl']} true {true_v:.0f}")
        check("set B calibrated: slow VEL t0 about 203 (as on A)", t0_cal is not None and 198 <= t0_cal <= 210,
              f"t0 {t0_cal}")

        # fw 2.3.1: set B has ticks/mm now but no yaw calibration: TURN and ARC refused, DRIVE and UNTIL not.
        time.sleep(0.4)
        st = st_of(br)
        check("set B, no yaw calibration: ST tpd=6.425 (7.006 x 2.10 / 2.29, the estimate) ycal=0",
              st["tpd"] == 6.425 and st["ycal"] == 0, str(st))
        done(br.send("IMU OFF"), br)                         # no gyro to end them: refused as in fw 2.3.1
        for body in ("TURN 90 slow", "ARC 400 90 slow"):
            c = done(br.send(body), br)
            check(f"set B, no yaw calibration, IMU OFF: {body!r} -> REJ uncalibrated",
                  c.reply and c.reply.get("reason") == "uncalibrated", str(c.reply))
        done(br.send("IMU ON"), br)
        while fake.imu_state != "ok":
            time.sleep(0.1)
        hg0 = st_of(br)["hg"]
        t = done(br.send("TURN 90 slow"), br, 6.0)
        time.sleep(0.4)
        turned = (st_of(br)["hg"] - hg0 + 180) % 360 - 180
        check("fw 2.4.0: set B, no yaw calibration, gyro ready: TURN 90 accepted, ends on the gyro within 4 deg",
              t.acked and t.evt and t.evt["kind"] == "DONE" and t.evt.get("hs") == "gyro" and abs(turned - 90) <= 4,
              f"{t.evt} gyro {turned:+.1f}")
        u = done(br.send("UNTIL 300 creep 100"), br, 3.0)
        check("set B, no yaw calibration: UNTIL accepted (ticks/mm only)", u.acked, str(u.reply))
        time.sleep(0.4)
        for body in ("WHEELS YAW B", "WHEELS YAW B x", "WHEELS YAW B 3.8", "WHEELS YAW B 9.7", "WHEELS YAW D 7"):
            c = done(br.send(body), br)
            check(f"{body!r} -> REJ bad_args (range 0.60 to 1.50 x 6.425)",
                  c.reply and c.reply.get("reason") == "bad_args", str(c.reply))
        fake.scene.slip = 0.10                               # B's soft tyres: the body turns 10% less than the wheels
        c = done(br.send("WHEELS YAW B 4.0"), br)            # fw 2.4.0: 0.62 x the estimate, inside 0.60
        check("fw 2.4.0: WHEELS YAW B 4.0 (0.62 x 6.425, under 2.3.1's 0.80) accepted", c.acked, str(c.reply))
        c = done(br.send("WHEELS YAW B 7.138"), br)          # 3.059 mm/deg x 2.10 / 0.9, what the trial measures
        st = st_of(br)
        check("WHEELS YAW B 7.138: ACK, ST tpd=7.138 ycal=1", c.acked and st["tpd"] == 7.138 and st["ycal"] == 1,
              str(st))
        while fake.imu_state != "ok":
            time.sleep(0.1)
        hg0 = st_of(br)["hg"]
        t = done(br.send("TURN 90 slow"), br, 6.0)
        time.sleep(0.4)
        turned = (st_of(br)["hg"] - hg0 + 180) % 360 - 180
        check("set B with its yaw calibration and 10% slip: TURN 90 ends with the body (gyro) within 5 deg of 90",
              t.evt and t.evt["kind"] == "DONE" and abs(turned - 90) <= 5, f"{t.evt} gyro {turned:+.1f}")
    finally:
        end(fake, br, tmp)

    check("flash after the session: set B, tB 2.10, dB 7.138", flash == {"set": "B", "tB": 2.1, "dB": 7.138},
          str(flash))
    fake, br, tmp = session(flash=flash)                     # reboot: a new ESP32 with the same flash
    try:
        time.sleep(0.3)
        br.go_remote()
        h = br.hello
        check("reboot: HELLO wheels=B", h and h[1].get("wheels") == "B", str(h))
        st = st_of(br)
        check("reboot: ST wheels=B tpm=2.1 wcal=1 tpd=7.138 ycal=1 (the measured values kept)", st["wheels"] == "B"
              and st["tpm"] == 2.1 and st["wcal"] == 1 and st["tpd"] == 7.138 and st["ycal"] == 1, str(st))
        c = done(br.send("WHEELS YAW B 0"), br)
        st = st_of(br)
        check("WHEELS YAW B 0 forgets it: ycal=0, back to the estimate", c.acked and st["ycal"] == 0
              and st["tpd"] == 6.425, str(st))
        c = done(br.send("WHEELS CAL B 0"), br)
        st = st_of(br)
        check("WHEELS CAL B 0 forgets it: back to 2.103, uncalibrated", c.acked and st["tpm"] == 2.103
              and st["wcal"] == 0, str(st))
        done(br.send("WHEELS A"), br)
        st = st_of(br)
        d = done(br.send("DRIVE 100 slow"), br, 4.0)
        check("WHEELS A: wheels=A tpm=2.29 wcal=1, DRIVE accepted", st["wheels"] == "A" and st["tpm"] == 2.29
              and d.evt and d.evt["kind"] == "DONE", f"{st['wheels']} {st['tpm']} {d.evt}")
        done(br.send("MODE AUTO"), br)
        c = done(br.send("WHEELS B"), br)
        check("WHEELS in AUTO: REJ mode", c.reply and c.reply.get("reason") == "mode", str(c.reply))
    finally:
        end(fake, br, tmp)

    fake, br, tmp = session(calibrated=False)                # no "car" calibration: no encoder signs either
    try:
        time.sleep(0.3)
        br.go_remote()
        c = done(br.send("WHEELS YAW A 7.0"), br)
        check("WHEELS YAW without the car's yaw calibration: REJ no_cal", c.reply and c.reply.get("reason") == "no_cal",
              str(c.reply))
    finally:
        end(fake, br, tmp)


def test_wheels_c():
    """fw 2.4.5: set C (REV DUO 90 mm, omni fronts) next to a calibrated set B, as on the car on 2026-12-04."""
    flash = {"set": "B", "tB": 2.062, "dB": 5.748}
    fake, br, tmp = session(flash=flash, mounted="C")
    try:
        time.sleep(0.3)
        br.go_remote()
        st = st_of(br)
        check("set C: starts on the saved set B, 2.062 ticks/mm, 5.748 ticks/deg, both calibrated",
              st["wheels"] == "B" and st["tpm"] == 2.062 and st["wcal"] == 1 and st["tpd"] == 5.748 and st["ycal"] == 1,
              str(st))
        check("fw 2.4.5: ST pl pr il ir, all 0 at rest", all(st.get(k) == 0 for k in ("pl", "pr", "il", "ir")), str(st))
        c = done(br.send("WHEELS C"), br)
        st = st_of(br)
        check("WHEELS C: ACK, ST wheels=C tpm=1.684 (2.062 x 73.5 / 90) wcal=0", c.acked and st["wheels"] == "C"
              and st["tpm"] == 1.684 and st["wcal"] == 0, str(st))
        check("set C: yaw estimate from the rear track, 1.684 x 100 x pi / 180 = 2.939, no yaw calibration",
              st["tpd"] == 2.939 and st["ycal"] == 0, str(st))
        check("Pi side follows ST: set C, camera 96 mm and ToF 132 mm up (measured, wheels.yaml)",
              wheels.active() == "C" and wheels.camera_height_mm() == 96.0 and wheels.tof_height_mm() == 132.0,
              f"{wheels.active()} {wheels.camera_height_mm()} {wheels.tof_height_mm()}")
        d = done(br.send("DRIVE 200 slow"), br)
        check("set C uncalibrated: DRIVE refused (REJ uncalibrated) until WHEELS CAL C",
              d.reply and d.reply.get("reason") == "uncalibrated", str(d.reply))
        for body in ("WHEELS CAL C 2.2", "WHEELS CAL C 1.3", "WHEELS YAW C 5.748", "WHEELS YAW C 1.7"):
            c = done(br.send(body), br)
            check(f"{body!r} -> REJ bad_args (ticks/mm 0.80 to 1.25 x 1.684, ticks/deg 0.60 to 1.50 x 2.939)",
                  c.reply and c.reply.get("reason") == "bad_args", str(c.reply))
        v = br.send("VEL 275 275 1500")
        time.sleep(0.8)
        st = st_of(br)
        done(v, br, 2.0)
        check("set C, VEL 275: ST pl / pr carry the PWM written, at or above the running floor 150 - 4 (fw 2.4.6)",
              st["pl"] >= 146 and st["pr"] >= 146 and -40 <= st["il"] <= 40 and -40 <= st["ir"] <= 40, str(st))
        time.sleep(0.4)
        c = done(br.send("WHEELS CAL C 1.70"), br)
        y = done(br.send("WHEELS YAW C 3.086"), br)
        st = st_of(br)
        check("WHEELS CAL C 1.70 and YAW C 3.086: ACK, calibrated", c.acked and y.acked and st["tpm"] == 1.7
              and st["wcal"] == 1 and st["tpd"] == 3.086 and st["ycal"] == 1, str(st))
        c = done(br.send("WHEELS B"), br)
        st = st_of(br)
        check("back to B in one command: WHEELS B -> wheels=B tpm=2.062 tpd=5.748, both calibrated", c.acked
              and st["wheels"] == "B" and st["tpm"] == 2.062 and st["wcal"] == 1 and st["tpd"] == 5.748
              and st["ycal"] == 1, str(st))
        check("set B's saved values untouched by set C's (flash tB 2.062, dB 5.748; tC, dC apart)",
              flash.get("tB") == 2.062 and flash.get("dB") == 5.748 and flash.get("tC") == 1.70
              and flash.get("dC") == 3.086, str(flash))
        check("Pi side back on B: camera 90, ToF 123 (base A plus the radius difference, unchanged)",
              wheels.active() == "B" and wheels.camera_height_mm() == 90.0 and wheels.tof_height_mm() == 123.0,
              f"{wheels.camera_height_mm()} {wheels.tof_height_mm()}")
    finally:
        end(fake, br, tmp)
        wheels.set_active("A")


def test_wheels_c_stop():
    """fw 2.4.6: set C's stop (slide after the wheels lock), Tier 0 per set, its running floor and ARC's moving
    half-track, as in the HELLO the Pi mirrors; set B's numbers unchanged."""
    tpm, ht = fe.TRUE_TPM["C"], fe.TRUE_HALF_TRACK_MM["C"]
    flash = {"set": "C", "tC": tpm, "dC": tpm * ht * math.pi / 180, "tB": 2.062, "dB": 5.748}
    # wheels up: something 180 mm ahead from 4 to 6 s, under set C's creep threshold (about 192), over set B's (175)
    fake, br, tmp = session(Scene(obstacles=[(4.0, 6.0, 180, 2, 5)]), flash=flash)
    try:
        hello = br.go_remote()[2]
        check("fw 2.4.6 HELLO on set C: t0x=9 slide=5.0, and the Pi mirrors them",
              hello.get("t0x") == 9 and hello.get("slide") == 5.0 and wheels.tier0_extra_mm() == 9
              and abs(wheels.slide_mm(100) - 5.0) < 1e-9, str(hello))
        st = st_of(br)
        check("set C at rest: ST t0 = 150 + 9", st["t0"] == 159, str(st["t0"]))
        v = br.send("VEL 130 130 1500")
        t0 = mean_t0(br, 1.2)
        done(v, br, 2.0)
        want = 159 + fe.stop_mm(130, "C") + 130 * fe.TIER0_LATENCY_MS / 1000
        check(f"set C creep: ST t0 about {want:.0f} (159 + coast 5 + slide 8 + latency 20), set B's 175 + 17",
              t0 is not None and abs(t0 - want) <= 8, f"{t0}")
        time.sleep(max(0.0, 4.3 - fake.ms() / 1000))
        v = done(br.send("VEL 130 130 1000"), br, 2.0)
        check("set C creep, something at 180 mm: Tier 0 (set B's 175 would let it through)",
              v.evt and v.evt["kind"] == "TIER0" and v.evt["t0"] >= 185, str(v.evt))
        time.sleep(max(0.0, 6.3 - fake.ms() / 1000))
        c = done(br.send("DRIVE 600 slow"), br, 6.0)
        check("set C DRIVE 600 slow: DONE, braked early by the slide (encoders under 600, over 540)",
              c.evt and c.evt["kind"] == "DONE" and 540 <= c.evt["dist"] < 600, str(c.evt))
        lim = fe.motion_timeout_ms("ARC", "slow", 500, -90, 0, fe.mm_per_deg(fake.tpd(), fake.wheel_tpm()), 0.40)
        check("set C ARC 500 -90 slow: timeout on the moving half-track (100 / 0.40, outer path 1178 mm)",
              lim == fe.motion_timeout_ms("ARC", "slow", 500, -90, 0, fe.mm_per_deg(fake.tpd(), fake.wheel_tpm()) / 0.40),
              str(lim))
        a = br.send("ARC 500 -90 slow")
        time.sleep(0.1)
        ratio = fake.vel["ratio"] if fake.vel else None
        done(a, br, 15.0)
        h = fake.half_track_move()
        check("set C ARC: inner / outer wheel speed from the moving half-track, (500 - h) / (500 + h) with h about 260",
              ratio is not None and abs(ratio - (500 - h) / (500 + h)) < 1e-6 and 240 < h < 280, f"{ratio} {h}")
        check("set C ARC: ends DONE at -90 (wheels up, on the encoders: their yaw x 0.40)", a.evt and a.evt["kind"] == "DONE" and a.evt["deg"] == -90,
              str(a.evt))
        time.sleep(0.4)
        done(br.send("WHEELS B"), br)
        done(br.send("MODE REMOTE"), br)
        time.sleep(0.3)
        st = st_of(br)
        check("set B: ST t0 at rest 150, the Pi mirrors 0 and 0 (fw 2.4.6 changes nothing on B)",
              st["t0"] == 150 and wheels.tier0_extra_mm() == 0 and wheels.slide_mm(275) == 0, str(st["t0"]))
    finally:
        end(fake, br, tmp)
        wheels.set_active("A")


def test_wheels_c_start():
    """fw 2.4.7 (run 20261205-090200-demo: five creep back-ups ended 16 to 53 mm short at 200 to 330 mm/s): on set C a
    short creep DRIVE starts on the kick and the running floor, stays near creep and ends at its distance, backward
    with no slide allowance; set B keeps the old start (PWM up to about 180) and its distances as on fw 2.4.6."""
    tpm, ht = fe.TRUE_TPM["C"], fe.TRUE_HALF_TRACK_MM["C"]
    flash = {"set": "C", "tC": tpm, "dC": tpm * ht * math.pi / 180, "tB": 2.062, "dB": 5.748}
    fake, br, tmp = session(flash=flash)

    def run(cmd, t=4.0):
        peak = {"v": 0.0, "pwm": 0}
        stop = threading.Event()

        def watch():
            while not stop.is_set():
                peak["v"] = max(peak["v"], abs(fake.wl.v), abs(fake.wr.v))
                peak["pwm"] = max(peak["pwm"], abs(fake.pwm_l), abs(fake.pwm_r))
                time.sleep(0.005)
        th = threading.Thread(target=watch, daemon=True)
        th.start()
        c = done(br.send(cmd), br, t)
        stop.set()
        th.join()
        time.sleep(0.5)
        return c.evt or {}, peak
    try:
        br.go_remote()
        for cmd, want in (("DRIVE -130 creep", -130), ("DRIVE -63 creep", -63), ("DRIVE -50 creep", -50),
                          ("DRIVE 100 creep", 100), ("DRIVE 150 creep", 150)):
            evt, peak = run(cmd)
            check(f"set C {cmd}: DONE within 6 mm of {want} (2.4.6 on the fake: -130 ended -124, -63 -42), true speed at most "
                  f"150 mm/s, PWM at most the start floor 173",
                  evt.get("kind") == "DONE" and abs(evt.get("dist", 999) - want) <= 6 and peak["v"] <= 150
                  and peak["pwm"] <= 173, f"{evt.get('dist')} {peak['v']:.0f} mm/s pwm {peak['pwm']}")
        evt, peak = run("DRIVE 600 slow", 6.0)
        check("set C DRIVE 600 slow (forward): the slide allowance stays, DONE short of 600, over 540; no kick above "
              "creep (the old start: PWM over the start floor 173)",
              evt.get("kind") == "DONE" and 540 <= evt.get("dist", 0) < 600 and peak["pwm"] > 173,
              f"{evt} pwm {peak['pwm']}")
        done(br.send("WHEELS B"), br)
        done(br.send("MODE REMOTE"), br)
        time.sleep(0.3)
        evt, peak = run("DRIVE -63 creep")
        check("set B DRIVE -63 creep: the old start (PWM over 173, as fw 2.4.6) and the fake's 2.4.6 distance (-68)",
              evt.get("kind") == "DONE" and evt.get("dist") == -68 and peak["pwm"] > 173, f"{evt} pwm {peak['pwm']}")
    finally:
        end(fake, br, tmp)
        wheels.set_active("A")


def true_yaw(fake):
    """The fake body's real turn since boot from the wheels (slip and drift included), deg."""
    sc = fake.scene
    mpd = 7.006 / 2.29
    return ((fake.wr.pos - fake.wl.pos) / 2 / mpd * (1 - sc.slip)
            + sc.drift * (fake.wl.pos + fake.wr.pos) / 2 / 1000)


def wait_imu_ok(fake):
    t = time.monotonic() + 6
    while fake.imu_state != "ok" and time.monotonic() < t:
        time.sleep(0.1)
    return fake.imu_state == "ok"


def test_gyro_motion():
    """fw 2.4.0: TURN and ARC end on the gyro, the travel cap, the DRIVE heading hold, the gyro lost mid-move."""
    fake, br, tmp = session(Scene(slip=0.25))               # wheels down, the body turns 25% less than the wheels
    try:
        br.go_remote()
        check("gyro ready after the boot bias", wait_imu_ok(fake))
        for body, want in (("TURN 90 slow", 90), ("TURN -45 creep", -45), ("TURN 180 med", 180)):
            y0 = true_yaw(fake)
            t = done(br.send(body), br, 8.0)
            time.sleep(0.4)
            turned = true_yaw(fake) - y0
            check(f"slip 25%, gyro: {body!r} DONE hs=gyro, the body within 3 deg; de larger than deg (encoders over-read)",
                  t.evt and t.evt["kind"] == "DONE" and t.evt.get("hs") == "gyro" and abs(turned - want) <= 3
                  and abs(t.evt.get("de", 0)) > abs(t.evt["deg"]), f"{t.evt} body {turned:+.1f}")
        y0 = true_yaw(fake)
        a = done(br.send("ARC 400 90 slow"), br, 8.0)
        time.sleep(0.4)
        turned = true_yaw(fake) - y0
        check("slip 25%, gyro: ARC 400 90 slow DONE hs=gyro, the body within 4 deg", a.evt and a.evt["kind"] == "DONE"
              and a.evt.get("hs") == "gyro" and abs(turned - 90) <= 4, f"{a.evt} body {turned:+.1f}")
        done(br.send("IMU OFF"), br)
        y0 = true_yaw(fake)
        t = done(br.send("TURN 90 slow"), br, 8.0)
        time.sleep(0.4)
        turned = true_yaw(fake) - y0
        check("slip 25%, IMU OFF: TURN 90 on the encoders (hs=enc) comes out short, about 67 deg",
              t.evt and t.evt.get("hs") == "enc" and 60 <= turned <= 74, f"{t.evt} body {turned:+.1f}")
    finally:
        end(fake, br, tmp)

    # fw 2.4.1, run 20261031-090200-s06floor: one stray encoder edge a few seconds before a turn (a hand on the car
    # while measuring) made the start speed estimate read about 1 mm/s; 2.4.0's coast / speed came out at seconds
    # and TURN -90 slow braked after a few degrees (EVT deg=-7). 2.4.0 fails these (deg -6 to -9).
    fake, br, tmp = session(Scene())
    try:
        br.go_remote()
        wait_imu_ok(fake)
        for side, body, want in (("R", "TURN -90 slow", -90), ("L", "TURN 90 slow", 90), ("R", "ARC 400 -90 slow", -90)):
            fake.scene.nudges.append((time.monotonic() - fake.t0 + 0.1, side))
            time.sleep(4.1)                                 # the edge 4 s old at the start: about 1 mm/s
            y0 = true_yaw(fake)
            t = done(br.send(body), br, 8.0)
            time.sleep(0.4)
            turned = true_yaw(fake) - y0
            check(f"slow start (stray {side} edge 4 s before): {body!r} DONE hs=gyro, the body within 3 deg",
                  t.evt and t.evt["kind"] == "DONE" and t.evt.get("hs") == "gyro" and abs(turned - want) <= 3
                  and abs(t.evt["deg"] - want) <= 3, f"{t.evt} body {turned:+.1f}")
    finally:
        end(fake, br, tmp)

    # The gyro goes bad 1 s into a 180 creep turn (about 42 deg/s): it finishes on the encoders, hs=lost.
    fake, br, tmp = session(Scene())
    try:
        br.go_remote()
        wait_imu_ok(fake)
        y0 = true_yaw(fake)
        t_s = time.monotonic() - fake.t0
        fake.scene.imu_fails.append((t_s + 1.0, t_s + 30))
        t = done(br.send("TURN 180 creep"), br, 12.0)
        time.sleep(0.4)
        turned = true_yaw(fake) - y0
        check("gyro lost mid-TURN: DONE hs=lost, finished on the encoders, the body within 5 deg of 180",
              t.evt and t.evt["kind"] == "DONE" and t.evt.get("hs") == "lost" and abs(turned - 180) <= 5,
              f"{t.evt} body {turned:+.1f}")
        c = done(br.send("STATUS"), br)
        check("...the IMU is bad now", c.st["imu"] == "bad", str(c.st))
        d = done(br.send("DRIVE 100 slow"), br, 4.0)
        check("...DRIVE while bad: hs=enc", d.evt and d.evt.get("hs") == "enc", str(d.evt))
    finally:
        end(fake, br, tmp)

    # A body that pulls left 9 deg/m (set B's slow drift on 2026-10-30) while the encoders say straight.
    fake, br, tmp = session(Scene(drift=9.0))
    try:
        br.go_remote()
        wait_imu_ok(fake)
        y0, p0 = true_yaw(fake), fake.pose[:2]
        d = done(br.send("DRIVE 1000 slow"), br, 8.0)
        time.sleep(0.4)
        turned = true_yaw(fake) - y0
        check("drift 9 deg/m, gyro: DRIVE 1000 slow DONE hs=gyro, the body ends within 1.5 deg of its start heading",
              d.evt and d.evt["kind"] == "DONE" and d.evt.get("hs") == "gyro" and abs(turned) <= 1.5
              and abs(d.evt["dist"] - 1000) <= 20, f"{d.evt} body {turned:+.1f}")
        check("...the encoders saw the correction (de about -9: right side slowed less than the left)",
              d.evt and d.evt.get("de", 0) <= -5, str(d.evt))
        u = done(br.send("UNTIL 300 slow 800"), br, 8.0)
        time.sleep(0.4)
        check("drift 9 deg/m, gyro: UNTIL 800 (max) holds the heading too", u.evt and u.evt.get("hs") == "gyro"
              and abs(u.evt["deg"]) <= 2, str(u.evt))
        done(br.send("IMU OFF"), br)
        y0 = true_yaw(fake)
        d = done(br.send("DRIVE 1000 slow"), br, 8.0)
        time.sleep(0.4)
        turned = true_yaw(fake) - y0
        check("drift 9 deg/m, IMU OFF: DRIVE 1000 on the encoders drifts about 9 deg (the 'before' behaviour)",
              d.evt and d.evt.get("hs") == "enc" and 7 <= turned <= 11, f"{d.evt} body {turned:+.1f}")
    finally:
        end(fake, br, tmp)


def test_imu_scale():
    """fw 2.4.3: IMU SCALE <f> (0.95 to 1.05, saved in flash), HELLO gscale= / ST gs=, and a commanded pivot's reported
    heading scaled by it: the gyro heading's change over a TURN 180 is 0.994 x the body's real turn after IMU SCALE
    0.994, 1.000 x before. The ratio, not where the turn stops, so the gyro's own stop tolerance does not enter."""
    flash = {}

    def pivot_ratio(br, fake):
        y0, h0 = true_yaw(fake), st_of(br)["hg"]
        t = done(br.send("TURN 180 slow"), br, 10.0)
        time.sleep(0.4)
        turned, hg = true_yaw(fake) - y0, st_of(br)["hg"] - h0
        hg += 360 * round((turned - hg) / 360)              # hg is wrapped to +-180; the turn is about 180
        return t, turned, hg

    fake, br, tmp = session(flash=flash)
    try:
        time.sleep(0.3)
        br.go_remote()
        check("HELLO gscale=1.0 and ST gs=1.0 with nothing saved",
              br.hello and br.hello[1].get("gscale") == 1.0 and st_of(br)["gs"] == 1.0, str(br.hello))
        check("fw 2.4.4: HELLO t0lat=150 (2.4.2's 340 not adopted)", br.hello[1].get("t0lat") == 150, str(br.hello))
        for body in ("IMU SCALE", "IMU SCALE x", "IMU SCALE 0.949", "IMU SCALE 1.051", "IMU SCALE nan",
                     "IMU SCALE 1.0 2"):
            c = done(br.send(body), br)
            check(f"{body!r} -> REJ bad_args", c.reply and c.reply.get("reason") == "bad_args", str(c.reply))
        check("...nothing saved by a refused IMU SCALE", "gs" not in flash, str(flash))
        check("gyro ready after the boot bias", wait_imu_ok(fake))
        t, turned, hg = pivot_ratio(br, fake)
        check("scale 1.000: TURN 180 DONE hs=gyro, gyro heading change / body turn 1.000 +- 0.0015",
              t.evt and t.evt["kind"] == "DONE" and t.evt.get("hs") == "gyro" and abs(hg / turned - 1.0) <= 0.0015,
              f"{t.evt} body {turned:+.2f} hg {hg:+.2f}")
        v = br.send("VEL 200 200 2000")
        br.wait_reply(v)
        c = done(br.send("IMU SCALE 0.994"), br)
        check("IMU SCALE while a command runs: REJ busy", c.reply and c.reply.get("reason") == "busy", str(c.reply))
        done(br.send("STOP"), br)
        time.sleep(0.4)
        c = done(br.send("IMU SCALE 0.994"), br)
        check("IMU SCALE 0.994: ACK, ST gs=0.994, saved in flash", c.acked and st_of(br)["gs"] == 0.994
              and flash.get("gs") == 0.994, str(flash))
        t, turned, hg = pivot_ratio(br, fake)
        check("scale 0.994: TURN 180 DONE hs=gyro, gyro heading change / body turn 0.994 +- 0.0015 (the body turns "
              "about 1 deg more for the same reported 180)",
              t.evt and t.evt["kind"] == "DONE" and t.evt.get("hs") == "gyro" and abs(hg / turned - 0.994) <= 0.0015,
              f"{t.evt} body {turned:+.2f} hg {hg:+.2f} ratio {hg / turned:.4f}")
        done(br.send("IMU OFF"), br)
        t, turned, hg = pivot_ratio(br, fake)
        check("scale 0.994, IMU OFF: the TURN ends on the encoders (hs=enc), the gyro heading still 0.994 x the body",
              t.evt and t.evt.get("hs") == "enc" and abs(hg / turned - 0.994) <= 0.0015,
              f"{t.evt} body {turned:+.2f} hg {hg:+.2f}")
    finally:
        end(fake, br, tmp)

    fake, br, tmp = session(flash=flash)                     # a reboot: the same flash
    try:
        time.sleep(0.3)
        br.go_remote()
        check("after a reboot: HELLO gscale=0.994 (kept in flash)", br.hello and br.hello[1].get("gscale") == 0.994,
              str(br.hello))
        c = done(br.send("IMU SCALE 1.000"), br)
        check("IMU SCALE 1.000: back to the default", c.acked and st_of(br)["gs"] == 1.0)
    finally:
        end(fake, br, tmp)


def main():
    test_boot_retry()
    test_gyro_motion()
    test_wheels_pi()
    test_wheels()
    test_wheels_c()
    test_wheels_c_stop()
    test_wheels_c_start()
    test_replies()
    test_tier0()
    test_stall()
    test_slow_stall()
    test_watchdog()
    test_motion()
    test_no_cal_and_timeout()
    test_scaled_tier0()
    test_until_and_dock()
    test_imu()
    test_imu_scale()
    print("\nALL TESTS PASSED" if not failures else f"\nFAILED: {failures}")
    return 1 if failures else 0


if __name__ == "__main__":
    sys.exit(main())
