"""Teleop: the phone joystick's stick to wheel commands (semantic stage 3, 2026-11-11). Pure logic, no I/O: robotd's
teleop runner (pi/robotd.py, op_teleop_*) feeds it the stick and the heading and sends what it decides.

The stick: x right, y up, each -1 to 1 (pi/tools/joystick.py's circle). Its sectors (pi/config/teleop.yaml):
  - centre (radius under dead_zone): stop. The runner sends release_stop at once, not this module.
  - drive (within drive_cone_deg of straight up): straight ahead with the heading held on the gyro, as go_home.
    Speed by the push, from creep to the speed chosen on the page (capped by robotd --max-speed). The sideways part
    is a trim: it moves the held heading at up to trim_rate_dps, never more than trim_lead_deg ahead of the car. Wheel
    set B turns only 12 to 19% of a commanded turn while driving forward, so the trim is gentle on purpose.
  - back (within back_cone_deg of straight down, pulled past back_push): one DRIVE backward of back_mm per pull,
    stopping first if moving. Pulling again needs the stick out of the back sector in between. Never a backward VEL:
    the ESP32 caps each command at 150 mm, and a stream of backward VELs would chain that into any length.
  - pivot (everything else, the diagonals included): a turn on the spot, right for x > 0, by VEL (+w, -w), w from
    creep at a light push to pivot_max_mm_s at a full one (never above the speed chosen). Set B pivots about 100%.
Each wheel's command moves toward its target at most wheel_slew_mm_s2 (drive to pivot is a short blend, not a jolt);
stops are never ramped. A VEL whose wheels sum to less than 0 (net backward) is never produced.
"""

import math
from dataclasses import dataclass, field
from pathlib import Path

import yaml

CONFIG = Path(__file__).resolve().parents[1] / "config" / "teleop.yaml"
SPEEDS = {"creep": 130, "slow": 275, "med": 420}        # docs/protocol.md presets the page offers (fast is not)
BACK_CAP_MM = 150                                       # docs/protocol.md: the ESP32's backward cap per command
CHOICES = {"speed_default": tuple(SPEEDS), "back_preset": ("creep", "slow"), "release_stop": ("brake", "stop")}
LIMITS = {   # (lowest, highest) allowed for numbers: never weaker than the safety invariants (CLAUDE.md)
    "dead_zone": (0.05, 0.5), "drive_cone_deg": (5, 60), "back_cone_deg": (10, 80), "back_push": (0.2, 1.0),
    "pivot_max_mm_s": (130, 420), "wheel_slew_mm_s2": (200, 5000), "steer_mm_s_per_deg": (0, 30),
    "steer_max_frac": (0, 0.6), "trim_rate_dps": (0, 90), "trim_lead_deg": (0, 45), "back_mm": (20, BACK_CAP_MM),
    "deadman_ms": (100, 500), "idle_end_s": (5, 600), "tick_ms": (20, 100), "vel_ms": (100, 500),
    "log_idle_every": (1, 100),
}
DEFAULTS = {
    "dead_zone": 0.15, "drive_cone_deg": 30, "back_cone_deg": 45, "back_push": 0.6,
    "speed_default": "slow", "pivot_max_mm_s": 200, "wheel_slew_mm_s2": 1200,
    "steer_mm_s_per_deg": 6, "steer_max_frac": 0.3, "trim_rate_dps": 20, "trim_lead_deg": 10,
    "back_mm": 100, "back_preset": "creep",
    "release_stop": "brake", "deadman_ms": 300, "idle_end_s": 60, "tick_ms": 50, "vel_ms": 300, "log_idle_every": 10,
}
CREEP_MM_S = SPEEDS["creep"]
BACK_SETTLE_S = 0.3             # stopped for a back-up: wait this long before the DRIVE starts


def load(path=None):
    """The tuning (pi/config/teleop.yaml unless path): DEFAULTS overridden by the yaml. Raises ValueError on an unknown key or a bad value. The deadman
    stays at most 500 ms (the ESP32 watchdog's own limit) and back_mm at most the ESP32's 150 mm cap."""
    cfg = dict(DEFAULTS)
    try:
        got = yaml.safe_load(Path(path or CONFIG).read_text()) or {}
    except OSError:
        got = {}
    for k, v in got.items():
        if k not in DEFAULTS:
            raise ValueError(f"teleop.yaml: unknown setting {k!r}")
        if k in CHOICES:
            if v not in CHOICES[k]:
                raise ValueError(f"teleop.yaml: {k} must be one of {CHOICES[k]}")
        elif isinstance(v, bool) or not isinstance(v, (int, float)):
            raise ValueError(f"teleop.yaml: {k} must be a number")
        elif not LIMITS[k][0] <= v <= LIMITS[k][1]:
            raise ValueError(f"teleop.yaml: {k} must be {LIMITS[k][0]} to {LIMITS[k][1]}")
        cfg[k] = v
    return cfg


def wrap(a):
    return (a + 180) % 360 - 180


def speed_of(name, max_speed):
    """The page's speed choice in mm/s, capped by robotd --max-speed."""
    if name not in SPEEDS:
        raise ValueError(f"speed must be one of {list(SPEEDS)}")
    return min(SPEEDS[name], max_speed)


def sector(x, y, cfg):
    """(sector, radius, angle from straight up in degrees, 0 to 180) of a stick position. Sectors: centre, drive,
    back, pivot."""
    r = min(1.0, math.hypot(x, y))
    a = math.degrees(math.atan2(abs(x), y))
    if r < cfg["dead_zone"]:
        return "centre", r, a
    if a <= cfg["drive_cone_deg"]:
        return "drive", r, a
    if 180 - a <= cfg["back_cone_deg"]:
        return ("back" if r >= cfg["back_push"] else "back_short"), r, a
    return "pivot", r, a


def push(r, cfg):
    """0 at the dead zone's edge to 1 at the rim."""
    dz = cfg["dead_zone"]
    return max(0.0, min(1.0, (r - dz) / (1 - dz)))


@dataclass
class Decision:
    kind: str                   # vel, stop (the car must stop now), back (one DRIVE backward), idle (nothing to send)
    vl: int = 0
    vr: int = 0
    mm: int = 0
    preset: str = ""
    why: str = ""
    log: dict = field(default_factory=dict)


class Teleop:
    """One teleop session's stick mapping. step() once per robotd tick; stopped() whenever the car was stopped from
    outside (release, dead-man, Tier 0, a back-up ended)."""

    def __init__(self, cfg, vcap):
        self.cfg = cfg
        self.vcap = float(vcap)
        self.vl = self.vr = 0.0             # the wheel command last decided (after the slew)
        self.mode = "stopped"
        self.hold = None                    # the held heading while driving, degrees (home or odometry frame)
        self.back_ready = True              # a pull into the back sector may start a back-up
        self.back_wait = 0.0                # seconds still to wait, stopped, before the back-up's DRIVE

    @property
    def moving(self):
        return self.vl != 0 or self.vr != 0

    def set_speed(self, vcap):
        self.vcap = float(vcap)

    def stopped(self):
        self.vl = self.vr = 0.0
        self.mode = "stopped"
        self.hold = None

    def _slew(self, tl, tr, dt):
        lim = self.cfg["wheel_slew_mm_s2"] * max(0.0, dt)

        def toward(v, t):
            return t if abs(t - v) <= lim else v + math.copysign(lim, t - v)
        vl, vr = toward(self.vl, tl), toward(self.vr, tr)
        if vl + vr < 0:                     # never a net-backward VEL (the backward cap is per command)
            d = -(vl + vr) / 2
            vl, vr = vl + d, vr + d
        self.vl, self.vr = vl, vr

    def step(self, dt, x, y, h=None):
        """dt: seconds since the last step; (x, y): the stick; h: the heading now (degrees, None when unknown)."""
        cfg = self.cfg
        sec, r, a = sector(x, y, cfg)
        log = {"sx": f"{x:+.2f}", "sy": f"{y:+.2f}", "sec": sec}
        if sec != "back":
            self.back_ready = True
        if sec == "centre":
            self.mode = "stopped"
            return Decision("stop", why="release", log=log) if self.moving else Decision("idle", log=log)
        vmin = min(CREEP_MM_S, self.vcap)
        s = push(r, cfg)
        if sec in ("back", "back_short"):
            if self.moving:
                self.back_wait = BACK_SETTLE_S
                self.stopped()
                self.mode = "back_wait"
                return Decision("stop", why="before_back", log=log)
            if sec == "back_short" or not self.back_ready:
                self.mode = "back_hold"
                return Decision("idle", log=dict(log, note="pull_further" if sec == "back_short" else "release_to_back"))
            if self.back_wait > 0:
                self.back_wait -= dt
                self.mode = "back_wait"
                return Decision("idle", log=log)
            self.back_ready = False
            self.mode = "back"
            return Decision("back", mm=int(cfg["back_mm"]), preset=cfg["back_preset"], log=log)
        self.back_wait = 0.0
        if sec == "drive":
            v = vmin + (self.vcap - vmin) * s
            ux = x / max(r, 1e-6)
            xs = max(-1.0, min(1.0, ux / math.sin(math.radians(max(1.0, cfg["drive_cone_deg"])))))
            cap = cfg["steer_max_frac"] * v
            if h is None:
                steer = -xs * cap               # no heading: the trim steers directly (x right: turn right)
                self.hold = None
            else:
                if self.mode != "drive" or self.hold is None:
                    self.hold = h
                self.hold -= cfg["trim_rate_dps"] * xs * dt
                d = wrap(self.hold - h)
                if abs(d) > cfg["trim_lead_deg"]:
                    self.hold = h + math.copysign(cfg["trim_lead_deg"], d)
                err = wrap(self.hold - h)       # positive: the held heading is to the left
                steer = cfg["steer_mm_s_per_deg"] * err
                log.update(hold=f"{self.hold:.1f}", err=f"{err:+.1f}")
            steer = max(-cap, min(cap, steer))
            v = min(v, self.vcap - abs(steer))  # the outer wheel stays under the speed chosen (and --max-speed)
            self.mode = "drive"
            self._slew(v - steer, v + steer, dt)
            log.update(v=round(v), steer=round(steer))
        else:
            pmax = max(vmin, min(cfg["pivot_max_mm_s"], self.vcap))
            w = vmin + (pmax - vmin) * s
            sgn = 1 if x > 0 else -1            # right: left wheel forward
            self.mode = "pivot"
            self.hold = None
            self._slew(sgn * w, -sgn * w, dt)
            log.update(w=round(w), dir="right" if sgn > 0 else "left")
        return Decision("vel", int(round(self.vl)), int(round(self.vr)), log=log)
