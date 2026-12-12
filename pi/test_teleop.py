#!/usr/bin/env python3
"""The phone joystick (semantic stage 3): robot/teleop.py, robotd's teleop ops, pi/tools/joystick.py and
check_s3_joystick.py. No hardware.

  unit    config (defaults, unknown key, back_mm over the ESP32's 150 mm cap refused, a dead-man over 500 ms
          refused); the sectors (up drives, sideways and the diagonals pivot, a full pull back backs up, a light
          one does not); drive straight holds the heading (a drift to the left steers right); the trim; pivots right
          and left; the slew; never a net-backward VEL (random sticks); speed caps (med under --max-speed 275 is 275;
          the outer wheel never over the speed chosen); one back-up per pull, a stop first when moving
  fake    the fake ESP32 with wheel set B's turn factors, robotd at --max-speed 420 with simulated tags and camera, a
          wide box 3 m ahead. In order: a behaviour running refuses teleop; unarmed until centred; drive at slow;
          other motion ops and another page refused (teleop_active); release stops; drive at med and release;
          pivots right and left; heading hold and trim; back-ups (one per pull, cancelled by release); the 300 ms
          dead-man (and no motion until centred again); Tier 0 at the box; then through joystick.py's HTTP page:
          the page, a camera frame, a stick stream, the page hidden (beacon release), the idle end, the STOP
          button (the session ends, other ops work again). check_s3_joystick on the run: ALL PASS
  cap     robotd at --max-speed 275: med is capped at 275 on the wire

Run: python3 pi/test_teleop.py [unit|fake|cap]   (fake about 75 s, cap about 10 s; run the fake cases alone, CLAUDE.md)
"""

import json
import math
import random
import sys
import tempfile
import threading
import time
import urllib.request
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(HERE / "tools"))
sys.path.insert(0, str(HERE / "sim"))
from robot import teleop  # noqa: E402
from robot.control import SOCKET_NAME, Client  # noqa: E402

failures = []
TURN_B = (1.0, 0.15)                # set B: about all of a pivot, 15% of a turn while driving forward


def check(label, ok, detail=""):
    print(f"[{'ok' if ok else 'WRONG'}] {label}" + (f": {detail}" if detail else ""))
    if not ok:
        failures.append(label)


# ---------------------------------------------------------------- unit
def refused(tmp, text):
    p = Path(tmp) / "t.yaml"
    p.write_text(text)
    try:
        teleop.load(p)
        return False
    except ValueError:
        return True


def test_unit(tmp):
    cfg = teleop.load(Path(tmp) / "none.yaml")
    check("unit config: a missing file gives the defaults", cfg == teleop.DEFAULTS)
    check("unit config: the shipped teleop.yaml loads", isinstance(teleop.load(), dict))
    check("unit config: an unknown key is refused", refused(tmp, "dead_zon: 0.1\n"))
    check("unit config: back_mm 200 (over the ESP32's 150 mm cap) is refused", refused(tmp, "back_mm: 200\n"))
    check("unit config: deadman_ms 800 (over the 500 ms watchdog) is refused", refused(tmp, "deadman_ms: 800\n"))
    check("unit config: release_stop coast is refused", refused(tmp, "release_stop: coast\n"))

    sec = lambda x, y: teleop.sector(x, y, cfg)[0]       # noqa: E731
    check("unit sectors: centre, up, up-right 20 deg, sideways, diagonals, full and light pull back",
          [sec(0.05, 0.05), sec(0, 1), sec(0.34, 0.94), sec(1, 0), sec(-0.7, 0.7), sec(0.8, -0.6), sec(0, -1),
           sec(0, -0.4)] == ["centre", "drive", "drive", "pivot", "pivot", "pivot", "back", "back_short"],
          str([sec(0.05, 0.05), sec(0, 1), sec(0.34, 0.94), sec(1, 0), sec(-0.7, 0.7), sec(0.8, -0.6), sec(0, -1),
               sec(0, -0.4)]))

    t = teleop.Teleop(cfg, 275)
    d = None
    for _ in range(20):
        d = t.step(0.05, 0, 1, 90.0)
    check("unit drive: full push at slow, straight: both wheels 275", d.kind == "vel" and d.vl == d.vr == 275, str(d))
    d = t.step(0.05, 0, 1, 93.0)                         # drifted 3 deg left of the held 90
    check("unit hold: drifted left, steers right (left wheel faster)", d.vl > d.vr, f"{d.vl} {d.vr}")
    check("unit cap: the outer wheel never over the speed chosen", max(d.vl, d.vr) <= 275, f"{d.vl} {d.vr}")
    t = teleop.Teleop(cfg, 275)
    hold0 = None
    for i in range(40):
        d = t.step(0.05, 0.3, 0.95, 90.0)                # in the drive cone, a little right
        hold0 = hold0 if hold0 is not None else t.hold
    check("unit trim: a little right inside the cone moves the held heading right, at most trim_lead_deg ahead",
          t.hold < 90 and 90 - t.hold <= cfg["trim_lead_deg"] + 1e-6 and d.vl > d.vr, f"hold {t.hold:.1f}")
    t = teleop.Teleop(cfg, 420)
    for _ in range(20):
        d = t.step(0.05, 1, 0, 0.0)
    check("unit pivot right: left wheel forward, right back, pivot_max_mm_s", (d.vl, d.vr) == (200, -200), str(d))
    for _ in range(20):
        d = t.step(0.05, -1, 0, 0.0)
    check("unit pivot left: right wheel forward", (d.vl, d.vr) == (-200, 200), str(d))
    t = teleop.Teleop(cfg, 130)
    for _ in range(20):
        d = t.step(0.05, 1, 0, 0.0)
    check("unit pivot at creep: never above the speed chosen", (d.vl, d.vr) == (130, -130), str(d))
    t = teleop.Teleop(cfg, 420)
    d = t.step(0.05, 0, 1, 0.0)
    check("unit slew: the first tick moves each wheel at most wheel_slew_mm_s2 x dt",
          d.vl <= cfg["wheel_slew_mm_s2"] * 0.05 + 1, str(d))
    rng = random.Random(3)
    t = teleop.Teleop(cfg, 420)
    worst = 0
    for _ in range(3000):
        a, r = rng.uniform(-math.pi, math.pi), rng.uniform(0, 1)
        d = t.step(rng.uniform(0.02, 0.12), r * math.sin(a), r * math.cos(a), rng.uniform(-180, 180))
        if d.kind == "vel":
            worst = min(worst, d.vl + d.vr)
            if max(abs(d.vl), abs(d.vr)) > 420:
                worst = -9999
        elif d.kind in ("stop", "back"):
            t.stopped()
    check("unit random sticks: no net-backward VEL, no wheel over the cap", worst >= 0, str(worst))
    check("unit speed: med under --max-speed 275 is 275; creep stays 130",
          teleop.speed_of("med", 275) == 275 and teleop.speed_of("creep", 275) == 130)
    t = teleop.Teleop(cfg, 275)
    for _ in range(10):
        t.step(0.05, 0, 1, 0.0)
    kinds = [t.step(0.05, 0, -1, 0.0).kind for _ in range(30)]
    check("unit back: moving, a pull stops first, waits, then exactly one back-up for a held pull",
          kinds[0] == "stop" and kinds.count("back") == 1 and kinds.index("back") > 1, str(kinds[:12]))
    t.step(0.05, 0, 0, 0.0)
    kinds = [t.step(0.05, 0, -1, 0.0).kind for _ in range(5)]
    check("unit back: after the stick left the back sector, a new pull backs up again", kinds.count("back") == 1,
          str(kinds))
    t = teleop.Teleop(cfg, 275)
    kinds = [t.step(0.05, 0, -1, 0.0) for _ in range(2)]
    check("unit back: the back-up is a DRIVE of back_mm (never more than 150)",
          kinds[0].kind == "back" and kinds[0].mm == cfg["back_mm"] <= 150 and kinds[0].preset == cfg["back_preset"])


# ---------------------------------------------------------------- fake
class Stick:
    """The page's stream, from a thread: teleop_stick at 15 Hz with the position set."""

    def __init__(self, path, owner, hz=15):
        self.c = Client(path, timeout_s=5)
        self.owner, self.period = owner, 1 / hz
        self.x = self.y = 0.0
        self.speed = None
        self.seq = 0
        self.on = threading.Event()
        self.quit = False
        self.last = None
        self.th = threading.Thread(target=self.run, daemon=True)
        self.th.start()

    def send(self, x=None, y=None):
        self.seq += 1
        args = {"owner": self.owner, "x": self.x if x is None else x, "y": self.y if y is None else y, "seq": self.seq}
        if self.speed:
            args["speed"] = self.speed
        self.last = self.c.call("teleop_stick", **args)
        return self.last

    def run(self):
        while not self.quit:
            if self.on.is_set():
                self.send()
            time.sleep(self.period)

    def set(self, x, y):
        self.x, self.y = x, y

    def close(self):
        self.quit = True
        self.th.join(timeout=2)
        self.c.close()


def tx(bridge, verb, since=0):
    out = []
    for line in bridge.splitlines():
        p = line.split()
        if len(p) >= 4 and p[1] == "TX" and p[3] == verb and int(p[0]) >= since:
            out.append((int(p[0]), p[4:]))
    return out


def clog(rig):
    return rig.log("controller.log") if (rig.d.run_dir / "controller.log").exists() else ""


def stops(rig):
    return [ln for ln in clog(rig).splitlines() if " teleop event=stop " in ln]


def wait(cond, s):
    end = time.monotonic() + s
    while time.monotonic() < end:
        if cond():
            return True
        time.sleep(0.02)
    return cond()


def http(port, path, body=None):
    req = urllib.request.Request(f"http://127.0.0.1:{port}{path}", method="GET" if body is None else "POST",
                                 data=None if body is None else json.dumps(body).encode(),
                                 headers={"Content-Type": "application/json"})
    with urllib.request.urlopen(req, timeout=5) as r:
        data = r.read()
        return r.status, r.headers.get("Content-Type"), data


def test_fake(tmp):
    from sim.sim_world import Box, WorldScene
    from test_go_to_tag import Rig
    import check_s3_joystick
    import joystick
    start = (3500.0, 0.0, 180.0)                     # facing -x; the box's near face about 3 m ahead of the front
    wall = Box(150, 0, width=6000, depth=150, height=300, name="wall")   # a wall across the room
    rig = Rig(tmp, start, scene=WorldScene(turn=TURN_B), boxes=[wall], args=["--max-speed", "420"])
    sock = rig.state / SOCKET_NAME
    truth = rig.world.truth
    srv = None
    try:
        # a behaviour running: teleop refused
        other = Client(sock, timeout_s=30)        # its own connection: the rig's client waits for the turn
        th = threading.Thread(target=other.call, args=("turn",), kwargs={"deg": 360, "preset": "creep"}, daemon=True)
        th.start()
        time.sleep(0.4)
        r = rig.call("teleop_start", owner="pageA")
        check("fake: a move running refuses teleop_start (busy, stop it first)",
              not r["ok"] and r["error"] == "busy" and "stop it first" in r["detail"], str(r))
        rig.call("stop", why="test")
        th.join(timeout=10)
        time.sleep(0.5)

        r = rig.call("teleop_start", owner="pageA", speed="slow")
        check("fake: teleop_start: active, mine, not armed yet", r["ok"] and r["result"]["active"] and
              r["result"]["mine"] and r["result"]["armed"] is False, str(r)[:200])
        st = Stick(sock, "pageA")
        p0 = list(truth.pose)
        st.set(0, 1)
        st.on.set()
        time.sleep(0.7)
        check("fake: unarmed (stick never centred): no motion", math.dist(p0[:2], truth.pose[:2]) < 5,
              f"moved {math.dist(p0[:2], truth.pose[:2]):.0f} mm")
        st.set(0, 0)
        time.sleep(0.3)
        st.set(0, 1)
        time.sleep(2.0)
        moved = math.dist(p0[:2], truth.pose[:2])
        check("fake: centred once, then full push at slow drives forward", moved > 300, f"{moved:.0f} mm")
        for op, kw in (("drive", {"mm": 100}), ("go_home", {}), ("follow_path", {"waypoints": [[500, 0]], "frame": "car"}),
                       ("turn", {"deg": 30})):
            r = rig.call(op, **kw)
            check(f"fake exclusive: {op} during teleop refused (teleop_active)",
                  not r["ok"] and r["error"] == "teleop_active", str(r)[:160])
        r = rig.call("status")
        check("fake: status works during teleop, behavior teleop", r["ok"] and r["result"]["behavior"] == "teleop"
              and r["result"]["teleop"]["session"], str(r.get("result", {}).get("teleop")))
        r = rig.call("teleop_start", owner="pageB")
        check("fake exclusive: another page's start refused (teleop_active)", not r["ok"] and r["error"] == "teleop_active")
        r = rig.call("teleop_stick", owner="pageB", x=0, y=1, seq=99)
        check("fake exclusive: another page's stick refused", not r["ok"] and r["error"] == "teleop_active")

        # release stops (slow)
        n0 = len(stops(rig))
        st.set(0, 0)
        p1 = list(truth.pose)
        time.sleep(0.8)
        new = stops(rig)[n0:]
        check("fake release: one stop why=release with BRAKE", len(new) == 1 and "why=release" in new[0]
              and "cmd=BRAKE" in new[0], str(new))
        check("fake release: the car stopped within 70 mm", math.dist(p1[:2], truth.pose[:2]) < 70,
              f"{math.dist(p1[:2], truth.pose[:2]):.0f} mm")

        # med
        st.speed = "med"
        st.set(0, 1)
        time.sleep(1.6)
        b = rig.log("bridge.log")
        vmax = max((int(a[0]) for _, a in tx(b, "VEL")), default=0)
        check("fake speed: med on the wire, never over 420", 300 < vmax <= 420, str(vmax))
        st.set(0, 0)
        time.sleep(0.8)
        st.speed = "slow"

        # pivots
        h0 = truth.pose[2]
        st.set(1, 0)
        time.sleep(1.5)
        st.set(0, 0)
        time.sleep(0.5)
        dr = (truth.pose[2] - h0 + 180) % 360 - 180
        h1 = truth.pose[2]
        st.set(-1, 0)
        time.sleep(1.5)
        st.set(0, 0)
        time.sleep(0.5)
        dl = (truth.pose[2] - h1 + 180) % 360 - 180
        check("fake turn mapping: sideways right pivots right, left pivots left (over 40 deg each in 1.5 s)",
              dr < -40 and dl > 40, f"right {dr:+.0f} deg, left {dl:+.0f} deg")
        # back to about straight at the wall, then heading hold and trim
        r = rig.call("teleop_state", owner="pageA")
        hh = truth.pose[2]
        st.set(0, 1)
        time.sleep(1.5)
        dh = (truth.pose[2] - hh + 180) % 360 - 180
        check("fake heading hold: straight for 1.5 s turns under 3 deg", abs(dh) < 3, f"{dh:+.1f}")
        hh = truth.pose[2]
        st.set(0.3, 0.95)
        time.sleep(1.5)
        dt_ = (truth.pose[2] - hh + 180) % 360 - 180
        st.set(0, 0)
        time.sleep(0.6)
        check("fake trim: a little right inside the drive cone turns right, gently (1 to 15 deg in 1.5 s)",
              -15 < dt_ < -1, f"{dt_:+.1f}")

        # back-ups
        t_b = rig.d.clock.ms()
        x0 = list(truth.pose)
        st.set(0, -1)
        time.sleep(2.5)
        back1 = math.dist(x0[:2], truth.pose[:2])
        st.set(0, 0)
        time.sleep(0.3)
        st.set(0, -1)
        time.sleep(0.6)
        st.set(0, 0)                             # released mid back-up: stops it
        time.sleep(0.6)
        b = rig.log("bridge.log")
        drives = tx(b, "DRIVE", t_b)
        backward_vel = [a for _, a in tx(b, "VEL") if int(a[0]) + int(a[1]) < 0]
        check("fake reverse: one DRIVE -100 creep per pull (2 pulls, held 2.5 s and 0.6 s)",
              [a[:2] for _, a in drives] == [["-100", "creep"], ["-100", "creep"]], str(drives))
        check("fake reverse: the first back-up went about 100 mm", 80 <= back1 <= 120, f"{back1:.0f} mm")
        check("fake reverse: never a net-backward VEL", not backward_vel, str(backward_vel[:3]))
        check("fake reverse: release mid back-up stops it", any("why=release" in s and "backing=1" in s
                                                                for s in stops(rig)), "")

        # dead-man
        st.set(0, 1)
        time.sleep(1.0)
        n0 = len(stops(rig))
        st.on.clear()                            # the phone's Wi-Fi goes
        pdm = list(truth.pose)
        time.sleep(0.9)
        new = stops(rig)[n0:]
        since = [int(s.split("since_ms=")[1].split()[0]) for s in new if "why=deadman" in s]
        check("fake dead-man: no stick update for 300 ms stops the car (within 380 ms)",
              len(since) == 1 and 300 <= since[0] <= 380, str(new))
        check("fake dead-man: the car stopped", math.dist(pdm[:2], truth.pose[:2]) < 250,
              f"{math.dist(pdm[:2], truth.pose[:2]):.0f} mm since the last update")
        p2 = list(truth.pose)
        st.on.set()                              # back, stick still held forward
        time.sleep(0.8)
        check("fake dead-man: updates back with the stick held: no motion until centred",
              math.dist(p2[:2], truth.pose[:2]) < 5, f"{math.dist(p2[:2], truth.pose[:2]):.0f} mm")

        # Tier 0 at the wall
        st.set(0, 0)
        time.sleep(0.3)
        st.set(0, 1)
        hit = wait(lambda: (st.last or {}).get("result", {}).get("tier0", {}).get("n", 0) >= 1, 20)
        r = st.last["result"]
        check("fake Tier 0: driving at the wall, Tier 0 stops it; teleop disarms", hit and r["armed"] is False
              and any("why=tier0" in s for s in stops(rig)), str(r.get("tier0")))
        t_hit = rig.d.clock.ms()
        time.sleep(0.8)
        late = tx(rig.log("bridge.log"), "VEL", t_hit)
        check("fake Tier 0: stick still held forward: no VEL until centred", not late, str(late[:3]))
        for _ in range(2):                       # pull back away from it, twice, then turn round
            st.set(0, 0)
            time.sleep(0.3)
            st.set(0, -1)
            time.sleep(1.5)
        st.set(0, 0)
        time.sleep(0.3)
        st.set(1, 0)
        time.sleep(2.2)
        st.set(0, 0)
        time.sleep(0.5)
        st.on.clear()
        r = rig.call("teleop_end", owner="pageA")
        check("fake: teleop_end ends the session with why end", r["ok"] and r["result"]["why"] == "end", str(r)[:200])
        r = rig.call("drive", mm=50, preset="creep")
        check("fake: after the session other motion ops work again", r["ok"], str(r)[:160])

        # the HTTP page
        srv = joystick.make_server(rig.state, port=0, host="127.0.0.1")
        port = srv.server_address[1]
        threading.Thread(target=srv.serve_forever, daemon=True).start()
        code, ctype, page = http(port, "/")
        check("fake page: GET / is the joystick page", code == 200 and b"STOP" in page and b"stick_hz" in page)
        code, ctype, jpg = http(port, "/frame.jpg")
        check("fake page: GET /frame.jpg is a JPEG from robotd's camera", code == 200 and ctype == "image/jpeg"
              and jpg[:2] == b"\xff\xd8", f"{code} {ctype} {len(jpg)} bytes")
        tmp_yaml = Path(tmp) / "teleop_idle.yaml"
        tmp_yaml.write_text("idle_end_s: 5\n")
        teleop.CONFIG, old_cfg = tmp_yaml, teleop.CONFIG
        try:
            _, _, d = http(port, "/start", {"owner": "pageC", "speed": "slow"})
            d = json.loads(d)
        finally:
            teleop.CONFIG = old_cfg
        check("fake page: POST /start starts a session", d["ok"] and d["result"]["mine"], str(d)[:160])
        seq = 0
        for x, y, n in ((0, 0, 3), (0, 1, 15)):
            for _ in range(n):
                seq += 1
                http(port, "/stick", {"owner": "pageC", "x": x, "y": y, "seq": seq})
                time.sleep(0.066)
        n0 = len(stops(rig))
        seq += 1
        http(port, "/release", {"owner": "pageC", "seq": seq, "why": "page_hidden"})
        new = stops(rig)[n0:]
        check("fake page closed: the page's beacon release stops the car at once (why=page_hidden)",
              len(new) == 1 and "why=page_hidden" in new[0], str(new))
        ok = wait(lambda: not rig.call("teleop_state")["result"]["active"], 7)
        r = rig.call("teleop_state")["result"]
        check("fake page closed: no updates for idle_end_s: the session ends (why idle)",
              ok and r.get("ended", {}).get("why") == "idle", str(r.get("ended")))
        _, _, d = http(port, "/start", {"owner": "pageC"})
        for _ in range(3):
            seq += 1
            http(port, "/stick", {"owner": "pageC", "x": 0, "y": 0, "seq": seq})
        for _ in range(10):
            seq += 1
            http(port, "/stick", {"owner": "pageC", "x": 0, "y": 1, "seq": seq})
            time.sleep(0.066)
        t_stop = rig.d.clock.ms()
        _, _, d = http(port, "/stop", {})
        d = json.loads(d)
        time.sleep(0.3)
        r = rig.call("teleop_state")["result"]
        b = rig.log("bridge.log")
        check("fake STOP button: STOP on the wire, the session ends (stopped by joystick)",
              d["ok"] and tx(b, "STOP", t_stop) and r.get("ended", {}).get("why") == "stopped"
              and r["ended"].get("stopped_by") == "joystick", str(r.get("ended")))
        r = rig.call("teleop_stick", owner="pageC", x=0, y=1, seq=seq + 1)
        check("fake STOP button: later stick updates are refused (not_active)", not r["ok"] and r["error"] == "not_active")
        r = rig.call("camera_frame", width=640, quality=85)
        check("fake camera_frame: a 640 wide frame fits the socket line", r["ok"] and r["result"]["width"] == 640
              and len(r["result"]["jpeg_b64"]) <= 48000, str({k: v for k, v in r.get("result", {}).items()
                                                               if k != "jpeg_b64"}))
        st.close()
    finally:
        if srv is not None:
            srv.shutdown()
            srv.server_close()
        run_dir = rig.close()
    rep = check_s3_joystick.analyze_dir(run_dir, check_s3_joystick.load_criteria())
    print(rep.text())
    check("fake: check_s3_joystick on the run: ALL PASS", rep.passed)


def test_cap(tmp):
    from test_go_to_tag import Rig
    rig = Rig(tmp, (3500.0, 0.0, 180.0), args=["--max-speed", "275"])
    try:
        r = rig.call("teleop_start", owner="pageA", speed="med")
        check("cap: --max-speed 275: med offered as 275", r["ok"] and r["result"]["speeds"]["med"] == 275
              and r["result"]["vcap"] == 275, str(r)[:200])
        st = Stick(rig.state / SOCKET_NAME, "pageA")
        st.on.set()
        time.sleep(0.3)
        st.set(0, 1)
        time.sleep(1.5)
        st.set(0.4, 0.9)
        time.sleep(1.0)
        st.set(0, 0)
        time.sleep(0.4)
        st.close()
        rig.call("teleop_end", owner="pageA")
        vels = [(int(a[0]), int(a[1])) for _, a in tx(rig.log("bridge.log"), "VEL")]
        top = max((max(abs(a), abs(b)) for a, b in vels), default=0)
        check("cap: no wheel over 275 on the wire (steering included)", vels and 250 <= top <= 275, str(top))
    finally:
        rig.close()


def main():
    which = sys.argv[1:] or ["unit", "fake", "cap"]
    for w in which:
        with tempfile.TemporaryDirectory() as tmp:
            {"unit": test_unit, "fake": test_fake, "cap": test_cap}[w](tmp)
    print("ALL OK" if not failures else f"FAILED: {failures}")
    return 0 if not failures else 1


if __name__ == "__main__":
    sys.exit(main())
