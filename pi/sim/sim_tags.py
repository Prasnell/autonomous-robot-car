"""Simulated AprilTag sightings from the fake ESP32's pose (pi/sim/fake_esp32.py), for robotd's vision loop in tests.

The true pose starts at the fake's pose (set fake.pose to a home-frame pose before robotd starts) and then follows
the fake's wheels (their true travel), so robotd's POSE SET from a biased sighting moves the fake's encoder pose but
not the truth. Each read() gives what the camera would see of each simulated tag from the true pose
(robot/gototag.py sim_view: field of view, the near cut-off of a tag down to the floor, the tag facing the camera),
as robot.tags.Tag objects, the same as TagDetector. Optional distance scale (a tag printed at the wrong size), noise
(fractions of distance, degrees of bearing, degrees of the tag's own tilt: theta_noise swings the pose around the tag as
the real solver does, 2026-10-27), a
frame latency, and hide windows (seconds since the source started) for tag-lost tests.

demo2 (2026-10-25): a tag given as (x, y, heading, height_mm) is raised (the home tag on a box): it leaves the top of the
picture close in (gototag.VFOV_UP_DEG) instead of being cut at the floor. With a world (sim_world.World), boxes hide
a tag when they stand in the camera's line of sight, the true pose is the world's Truth (shared with the fake ToF),
and snapshot() renders a picture of the room for robotd's capture op.
"""

import math
import random
import time

import numpy as np

from robot import wheels
from robot.gototag import NEAR_MM, sim_view
from robot.tags import CAMERA_AHEAD_MM, Tag, load_config
from sim.sim_world import Truth, World

PERIOD_S = 0.1


class SimTagSource:
    def __init__(self, fake, clock, tags, dist_scale=1.0, dist_noise=0.0, bearing_noise=0.0, latency_ms=0, hide=(),
                 near_mm=NEAR_MM, seed=1, world=None, theta_noise=0.0):
        """tags: {printed id: (x_mm, y_mm, heading_deg[, centre height_mm]) of the tag in the home frame}."""
        self.fake, self.clock = fake, clock
        self.tags = {k: tuple(v)[:3] for k, v in dict(tags).items()}
        self.heights = {k: v[3] for k, v in dict(tags).items() if len(v) > 3}
        self.cfg, _ = load_config()
        self.dist_scale = dist_scale
        self.dist_noise, self.bearing_noise, self.latency_ms = dist_noise, bearing_noise, latency_ms
        self.theta_noise = theta_noise
        self.hide = list(hide)                  # (start_s, end_s[, tag id])
        self.near_mm = near_mm
        self.rng = random.Random(seed)
        self.t0 = time.monotonic()
        self.last = 0.0
        self.info = {"device": "sim", "tags": sorted(self.tags)}
        self.world = world or World(Truth(fake))
        self.last_t = None

    @property
    def truth(self):
        """The true pose as a list [x, y, h] (a copy: assign to move the car, as sim_car.py's carry does)."""
        return list(self.world.truth.pose)

    @truth.setter
    def truth(self, pose):
        self.world.truth.carry(pose)

    @property
    def wheels(self):
        return self.world.truth.wheels

    @wheels.setter
    def wheels(self, w):
        self.world.truth.wheels = tuple(w)

    def follow(self):
        return self.world.truth.follow()

    def size(self, tid):
        return float(self.cfg.get(tid, {"size_mm": 162.6})["size_mm"])

    def in_sight(self, car, tid, pose):
        """The camera's line to the tag centre is not blocked by a box."""
        x, y, h = car
        H = math.radians(h)
        cam = (x + CAMERA_AHEAD_MM * math.cos(H), y + CAMERA_AHEAD_MM * math.sin(H), wheels.camera_height_mm())
        z = self.heights.get(tid, self.size(tid) / 2 + 20)
        return not self.world.blocked(cam, (pose[0], pose[1], z))

    def snapshot(self):
        """(t_pi, image) of what the camera sees now: the room as sim_world renders it."""
        car = self.follow()
        tags = [(p[0], p[1], p[2], self.heights.get(t, self.size(t) / 2 + 20), self.size(t))
                for t, p in self.tags.items() if not self.hidden(t)]
        return self.clock.ms(), self.world.render(tags, car)

    def hidden(self, tag_id):
        t = time.monotonic() - self.t0
        return any(a <= t < b and (not rest or rest[0] == tag_id) for a, b, *rest in self.hide)

    def read(self):
        self.follow()
        if time.monotonic() - self.last < PERIOD_S * 0.9:
            return None
        self.last = time.monotonic()
        car = tuple(self.truth)
        out = []
        for tid, pose in self.tags.items():
            v = sim_view(car, pose, near_mm=self.near_mm, height_mm=self.heights.get(tid), size_mm=self.size(tid))
            if v is None or self.hidden(tid) or not self.in_sight(car, tid, pose):
                continue
            k = self.dist_scale * (1 + self.rng.gauss(0, self.dist_noise) if self.dist_noise else 1.0)
            b = v["bearing_deg"] + (self.rng.gauss(0, self.bearing_noise) if self.bearing_noise else 0.0)
            x, y, th = v["pose"]
            if self.theta_noise:
                # the solver's tilt error: theta off, the bearing (camera frame) still right, so the camera's place in
                # the tag frame swings around the tag
                th += self.rng.gauss(0, self.theta_noise)
                a, t = math.radians(th + b), math.radians(th)
                cx, cy = -v["dist_mm"] * math.cos(a), -v["dist_mm"] * math.sin(a)
                x, y = cx - CAMERA_AHEAD_MM * math.cos(t), cy - CAMERA_AHEAD_MM * math.sin(t)
            info = self.cfg.get(tid, {"role": "unknown", "size_mm": 162.6})
            out.append(Tag(tid, info["role"], float(info["size_mm"]), np.zeros((4, 2)), v["dist_mm"] * k, b,
                           v["heading_deg"], (x * k, y * k, th), 0.0))
        return self.clock.ms() - self.latency_ms, sorted(out, key=lambda t: t.distance_mm), {"tags": 0.0}

    def close(self):
        pass


class ReplayTagSource:
    """Recorded sightings of one tag, replayed in their own timing as the camera (2026-10-31, the anchor replay):
    rows [t_pi, dist_mm, bearing_deg, x, y, theta] (pi/sim/recorded/anchor_20261031.json), the car in the tag's
    frame as robot.tags.Tag.pose, from the car standing still. Loops at the end. The fake's pose is not used: the
    car stands where the recording was made."""

    def __init__(self, clock, rows, tag_id=10, size_mm=162.6, role="test_home"):
        self.clock, self.rows, self.tag_id, self.size_mm, self.role = clock, list(rows), tag_id, size_mm, role
        self.k = 0
        self.t0 = time.monotonic()
        self.info = {"device": "replay", "rows": len(self.rows)}

    def read(self):
        r = self.rows[self.k % len(self.rows)]
        lap = self.k // len(self.rows)
        span = self.rows[-1][0] - self.rows[0][0] + 100
        due = (r[0] - self.rows[0][0] + lap * span) / 1000.0
        if time.monotonic() - self.t0 < due:
            return None
        self.k += 1
        _, d, b, x, y, th = r
        tag = Tag(self.tag_id, self.role, self.size_mm, np.zeros((4, 2)), float(d), float(b), 0.0,
                  (float(x), float(y), float(th)), 0.0)
        return self.clock.ms(), [tag], {"tags": 0.0}

    def snapshot(self):
        return None

    def close(self):
        pass
