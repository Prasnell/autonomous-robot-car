"""Lift watch (2026-12-06): notice the car being picked up and set down while nothing drives it.

Run 20261206-090300-demo, Pi 400.3 to 410.3 s: the car stood docked at home, cmd 0, and was lifted, carried and set
down somewhere else. The gyro read up to 68 deg/s, a wheel turned in the air (el -70) and both rolled as it touched the
floor (el +422, er +198); the ToF centre went from 127 mm to 741 within 0.6 s. robotd kept the dead-reckoned pose
marked as anchored on the home tag. The still path of the tag pose filter re-anchors in full once the pose is
unanchored (robot/posefilter.py), so all this module has to say is when: picked_up, then set_down, after which robotd
unanchors exactly as it does after an ESP32 reset.

Pure logic, fed one ESP32 line at a time with whether anything drives the car (robotd: the motion lock, a behaviour,
the bench exercise; the replay tool: a motion command between its TX and its EVT, or a behaviour between its
behavior_start and behavior_end). Both robotd and pi/tools/replay_lift.py use this class, so a replay is the live
decision. Every threshold is in pi/config/pose_filter.yaml (lift_*, set_down_*), the gyro's is the pose filter's own
STILL_GZ_DEG_S.

Armed only when nothing has driven the car for lift_quiet_ms (coasting and the slide still turn the wheels). Then any
one of:
  gyro       |gz| above STILL_GZ_DEG_S in ST lines spanning lift_gyro_ms with none below in between
  encoders   either rear count more than lift_enc_ticks from where it stood when the watch armed (ST cmd 0)
  tof_gyro   the ToF centre more than lift_tof_jump_mm from its median over the second before, while the newest ST
             (at most GYRO_FRESH_MS old) has the gyro above STILL_GZ_DEG_S: a person walking past moves the ToF, not
             the gyro
makes picked_up. set_down: ST lines spanning set_down_ms that each say still (|gz| at most STILL_GZ_DEG_S, vl vr 0,
each count within set_down_enc_ticks of the ST before). Anything driving the car while lifted ends it at once
(set_down why=command): the car is on the floor again, wherever that is.
"""

import collections
import statistics

from .posefilter import STILL_GZ_DEG_S

GYRO_FRESH_MS = 1500            # tof_gyro: the newest ST's gz counts this long (robotd polls STATUS every second)
TOF_REF_MS = 1000               # tof_gyro: the ToF centre's reference is its median over this long before


class LiftWatch:
    def __init__(self, cfg):
        self.cfg = cfg
        self.lifted = False
        self.last_busy_t = None         # t_pi something last drove the car (None: never, since start)
        self.start_t = None             # t_pi of the first line: the watch waits lift_quiet_ms from there too
        self._clear()

    def _clear(self):
        self.base = None                # (el, er) where the car stood when the watch armed
        self.gz_since = None            # t_pi of the first ST of the current run of gyro readings above threshold
        self.last_gz = None             # (t_pi, gz) of the newest ST
        self.tof_ref = collections.deque()
        self.prev_enc = None            # lifted: (el, er) of the ST before
        self.still_since = None         # lifted: t_pi of the first still ST of the current run
        self.lift = None                # lifted: what picked_up saw, for set_down's summary

    def reset(self, t):
        """The ESP32 rebooted (a HELLO nobody asked for): its counts start again from 0. robotd unanchors for that
        reason already, so a lift in progress is simply forgotten."""
        self.lifted = False
        self.last_busy_t = t
        self._clear()

    def fast(self):
        """True while robotd should ask for an ST every lift_status_ms rather than every second: a gyro reading above
        threshold waits for its confirmation, or the car is up."""
        return self.lifted or self.gz_since is not None

    def _quiet(self, t):
        ref = self.last_busy_t if self.last_busy_t is not None else self.start_t
        return t - ref >= self.cfg["lift_quiet_ms"]

    def _busy(self, t):
        self.last_busy_t = t
        out = []
        if self.lifted:
            out.append(self._set_down(t, "command"))
        self._clear()
        return out

    def st(self, t, m, busy):
        """One ST line (parsed). Returns a list of event dicts ({"event": "picked_up" | "set_down", ...})."""
        if self.start_t is None:
            self.start_t = t
        if busy or int(m.get("cmd", 0) or 0) != 0:
            return self._busy(t)
        gz = float(m.get("gz", 0) or 0)
        el, er = m.get("el"), m.get("er")
        enc = (int(el), int(er)) if el is not None and er is not None else None
        moving = abs(gz) > STILL_GZ_DEG_S
        if self.lifted:
            return self._lifted_st(t, m, gz, enc)
        if not self._quiet(t):
            self.base, self.gz_since, self.last_gz = None, None, (t, gz)
            return []
        self.last_gz = (t, gz)
        if self.base is None and enc is not None:
            self.base = enc
        if moving:
            if self.gz_since is None:
                self.gz_since = t
            elif t - self.gz_since >= self.cfg["lift_gyro_ms"]:
                return [self._picked_up(t, "gyro", gz=round(gz, 1), gyro_ms=t - self.gz_since, enc=enc)]
        else:
            self.gz_since = None
        if enc is not None and self.base is not None:
            de = (enc[0] - self.base[0], enc[1] - self.base[1])
            if max(abs(de[0]), abs(de[1])) > self.cfg["lift_enc_ticks"]:
                return [self._picked_up(t, "encoders", el_d=de[0], er_d=de[1], gz=round(gz, 1), enc=enc)]
        return []

    def tof(self, t, m, busy):
        """One TOF line (parsed). Returns a list of event dicts."""
        if self.start_t is None:
            self.start_t = t
        if busy:
            return self._busy(t)
        c = int(m.get("c", 0) or 0)
        if self.lifted or not self._quiet(t):
            self.tof_ref.clear()
            return []
        while self.tof_ref and t - self.tof_ref[0][0] > TOF_REF_MS:
            self.tof_ref.popleft()
        out = []
        if len(self.tof_ref) >= 3:
            ref = statistics.median(v for _, v in self.tof_ref)
            g = self.last_gz
            if (abs(c - ref) > self.cfg["lift_tof_jump_mm"] and g is not None and t - g[0] <= GYRO_FRESH_MS
                    and abs(g[1]) > STILL_GZ_DEG_S):
                out.append(self._picked_up(t, "tof_gyro", tof_c=c, tof_ref=round(ref), gz=round(g[1], 1),
                                           enc=None))
        self.tof_ref.append((t, c))
        return out

    def _picked_up(self, t, why, enc, **kw):
        self.lifted = True
        quiet = t - (self.last_busy_t if self.last_busy_t is not None else self.start_t)
        self.lift = {"t": t, "base": self.base, "why": why}
        self.prev_enc, self.still_since = enc, None
        self.gz_since = None
        self.tof_ref.clear()
        return {"event": "picked_up", "why": why, **kw, "idle_ms": quiet}

    def _lifted_st(self, t, m, gz, enc):
        d = None
        if enc is not None and self.prev_enc is not None:
            d = max(abs(enc[0] - self.prev_enc[0]), abs(enc[1] - self.prev_enc[1]))
        still = (abs(gz) <= STILL_GZ_DEG_S and int(m.get("vl", 0) or 0) == 0 and int(m.get("vr", 0) or 0) == 0
                 and (d is None or d <= self.cfg["set_down_enc_ticks"]))
        if enc is not None:
            self.prev_enc = enc
        if not still:
            self.still_since = None
            return []
        if self.still_since is None:
            self.still_since = t
            return []
        if t - self.still_since >= self.cfg["set_down_ms"]:
            return [self._set_down(t, "still", enc=enc)]
        return []

    def _set_down(self, t, why, enc=None):
        lift = self.lift or {"t": t, "base": None}
        out = {"event": "set_down", "why": why, "lifted_ms": t - lift["t"]}
        if why == "still":
            out["still_ms"] = t - self.still_since
        base = lift.get("base")
        if enc is not None and base is not None:
            out["el_d"], out["er_d"] = enc[0] - base[0], enc[1] - base[1]
        self.lifted = False
        self._clear()
        self.last_busy_t = t if why == "command" else self.last_busy_t
        return out
