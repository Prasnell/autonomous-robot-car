"""A simulated room for the fake car: boxes on the floor that the fake ToF sees and that hide tags from the camera,
and a rough camera image (demo2, 2026-10-25). No hardware.

One Truth follows the fake ESP32's wheels (their true travel), so the ToF grid, the tag sightings and the rendered
image all come from the same true pose, whatever robotd's POSE SET does to the fake's encoder pose.

  Box          an upright box on the floor: centre x, y in the home frame, width along its own y, depth along its x,
               height, heading. The home box (the raised home tag on its face) is one of these.
  World.tof_grid()     the 8x8 grid the ToF would read from the true pose: one column per 7.5 degrees (left first, as
                       the fake's l = columns 0 to 3), one row per 7.5 degrees from 47.5 up to -12.5 (ToF 120 mm up,
                       tilted up 17.5). A zone sees a box face when the zone's lower edge meets the face below its top.
                       Row 7 stays the floor (the firmware ignores it); open zones read the background.
  World.blocked()      a straight line from the camera to a tag passes through a box below the box's top
  World.render()       a 640x360 BGR picture: floor, wall, boxes and tags, through a plain pinhole about as wide as the
                       real lens (90 degrees). Enough for a model to tell boxes and tags apart; not the real fisheye.
  WorldScene           a fake_esp32.Scene whose frames come from World.tof_grid() (scripted obstacles still apply)
"""

import math
import threading

import numpy as np

from robot import car, wheels
from sim.fake_esp32 import FAR_MM, Scene

TOF_AHEAD_MM = wheels.TOF_AHEAD_MM      # 155: ToF face ahead of the rear axle (the chassis, every wheel set)
TOF_TILT_DEG = 17.5
ZONE_DEG = 7.5
CAM_AHEAD_MM = 170.0
CAM_HEIGHT_MM = 87.0
IMG_W, IMG_H = 640, 360
IMG_F = IMG_W / 2 / math.tan(math.radians(45))             # pinhole focal length, 90 degrees across


def col_bearing(c):
    """Bearing of ToF column c's centre, left positive (column 0 is the leftmost)."""
    return (3.5 - c) * ZONE_DEG


def row_low_edge(r):
    """Elevation of ToF row r's lower edge, degrees (row 0 is the top)."""
    return TOF_TILT_DEG + 30.0 - (r + 1) * ZONE_DEG


class Box:
    def __init__(self, x, y, width=120, depth=90, height=230, heading=0.0, name="box", color=(60, 110, 170)):
        self.x, self.y, self.w, self.d, self.h, self.heading = float(x), float(y), width, depth, height, heading
        self.name, self.color = name, color

    def corners(self):
        """Four floor corners, counter-clockwise."""
        c, s = math.cos(math.radians(self.heading)), math.sin(math.radians(self.heading))
        out = []
        for dx, dy in ((self.d / 2, self.w / 2), (-self.d / 2, self.w / 2), (-self.d / 2, -self.w / 2),
                       (self.d / 2, -self.w / 2)):
            out.append((self.x + dx * c - dy * s, self.y + dx * s + dy * c))
        return out

    def ray(self, ox, oy, dx, dy):
        """Distance along the unit ray (ox, oy) + t (dx, dy) to this box's outline, or None."""
        best = None
        pts = self.corners()
        for (ax, ay), (bx, by) in zip(pts, pts[1:] + pts[:1]):
            ex, ey = bx - ax, by - ay
            den = dx * ey - dy * ex
            if abs(den) < 1e-9:
                continue
            t = ((ax - ox) * ey - (ay - oy) * ex) / den
            u = ((ax - ox) * dy - (ay - oy) * dx) / den
            if t > 1e-6 and 0 <= u <= 1 and (best is None or t < best):
                best = t
        return best


CAR_REAR_MM, CAR_HALF_WIDTH_MM = -car.REAR_FROM_AXLE_MM, car.HALF_WIDTH_MM   # set B (pi/config/car.yaml)


def car_corners(pose):
    """The active wheel set's outline (robot/car.py: set B 220 wide, rear-most 33 behind the rear axle, front tyres
    205 ahead; set C 215, 48, 212; sim_car.py --wheels makes the simulated car's set the active one) at a rear-axle
    pose."""
    x, y, h = pose
    c, s = math.cos(math.radians(h)), math.sin(math.radians(h))
    front, rear, half = wheels.front_mm(), -car.rear_mm(), car.half_width_mm()
    return [(x + dx * c - dy * s, y + dx * s + dy * c) for dx, dy in
            ((front, half), (rear, half), (rear, -half), (front, -half))]


def _seg_dist(p, a, b):
    ex, ey = b[0] - a[0], b[1] - a[1]
    t = max(0.0, min(1.0, ((p[0] - a[0]) * ex + (p[1] - a[1]) * ey) / (ex * ex + ey * ey)))
    return math.dist(p, (a[0] + t * ex, a[1] + t * ey))


def _inside(p, poly):
    sign = None
    for a, b in zip(poly, poly[1:] + poly[:1]):
        cr = (b[0] - a[0]) * (p[1] - a[1]) - (b[1] - a[1]) * (p[0] - a[0])
        if sign is None:
            sign = cr > 0
        elif (cr > 0) != sign:
            return False
    return True


def outline_gap(a, b):
    """Smallest distance between two convex outlines (corner lists), 0 when they touch or overlap."""
    if any(_inside(p, b) for p in a) or any(_inside(p, a) for p in b):
        return 0.0
    return min(min(_seg_dist(p, q, r) for q, r in zip(b, b[1:] + b[:1])) for p in a) if a else math.inf


def min_gap(pose, boxes):
    """(smallest gap from the car's outline to any of the boxes, that box's name)."""
    car = car_corners(pose)
    best = (math.inf, None)
    for bx in boxes:
        g = min(outline_gap(car, bx.corners()), outline_gap(bx.corners(), car))
        best = min(best, (g, bx.name), key=lambda t: t[0])
    return best


class Truth:
    """The car's true pose (rear axle midpoint, home frame), following the fake's true wheel travel."""

    def __init__(self, fake, pose=None):
        self.fake = fake
        self.lock = threading.Lock()
        self.pose = list(pose if pose is not None else fake.pose)
        self.wheels = (fake.wl.pos, fake.wr.pos)
        self.yaw = fake.body_yaw

    def follow(self):
        """The body turns as the fake's body does (FakeEsp32.body_yaw: Scene.turn, slip and drift), not as the
        wheels say: on set B it turns about 0.15 of the wheels' turn while driving forward (2026-11-01)."""
        with self.lock:
            l, r = self.fake.wl.pos, self.fake.wr.pos
            dl, dr = l - self.wheels[0], r - self.wheels[1]
            self.wheels = (l, r)
            yaw = self.fake.body_yaw
            dh, self.yaw = yaw - self.yaw, yaw
            mid = math.radians(self.pose[2] + dh / 2)
            self.pose[0] += (dl + dr) / 2 * math.cos(mid)
            self.pose[1] += (dl + dr) / 2 * math.sin(mid)
            self.pose[2] = (self.pose[2] + dh + 180) % 360 - 180
            return tuple(self.pose)

    def carry(self, pose):
        with self.lock:
            self.pose = list(pose)
            self.wheels = (self.fake.wl.pos, self.fake.wr.pos)
            self.yaw = self.fake.body_yaw


class World:
    def __init__(self, truth, boxes=(), background_mm=2000, zone_blur=0.4, reads_short=False, zone_fill=0.0):
        """zone_blur: each ToF zone reports the nearest hit over +/- this many zone widths of its centre. 0.4 (the
        default) stays inside the zone's 7.5 degrees; the real zones overlap their neighbours (the 2026-11-01 floor
        runs saw two tissue boxes as 300 to 900 points that closed gaps the car fits through), about 0.7.
        zone_fill (above 0 replaces zone_blur): a zone reports a box only when the box fills at least this share of
        the zone's width, else the background. Run 20261102-090000-demo (329 s): a box edge 113 mm left of the car's
        line filled about a seventh of column 3 at 1 m, and column 3 read 4000; column 2, covered, read the box."""
        self.truth, self.boxes, self.background_mm = truth, list(boxes), background_mm
        self.zone_blur = zone_blur
        self.zone_fill = zone_fill
        # reads_short: box distances come back as the real ToF reads them, short by pi/config/tof_correction.yaml
        # (true = k x reading + b) inside its valid_mm, so the Pi's correction puts them back where they are. Off by default: the older
        # tests were written against true distances.
        self.reads_short = reads_short

    def tof_grid(self, pose=None, floor_mm=550):
        x, y, h = pose or self.truth.follow()
        H = math.radians(h)
        ox, oy = x + TOF_AHEAD_MM * math.cos(H), y + TOF_AHEAD_MM * math.sin(H)
        grid = []
        tof_h = wheels.tof_height_mm()                  # 120 mm on set A (robot/wheels.py)
        for r in range(8):
            for c in range(8):
                if r == 7:
                    grid.append(floor_mm)
                    continue
                best = self.background_mm
                zb = self.zone_blur
                if self.zone_fill > 0:
                    subs = [k / 8 - 0.5 for k in range(9)]                  # across the zone's own width
                else:
                    subs = (-zb, 0.0, zb) if zb <= 0.4 else (-zb, -zb / 2, 0.0, zb / 2, zb)    # the nearest
                hits = 0
                for sub in subs:
                    a = H + math.radians(col_bearing(c) + sub * ZONE_DEG)
                    dx, dy = math.cos(a), math.sin(a)
                    near = None
                    for b in self.boxes:
                        t = b.ray(ox, oy, dx, dy)
                        if t is not None and tof_h + t * math.tan(math.radians(row_low_edge(r))) <= b.h:
                            near = t if near is None else min(near, t)
                    if near is not None:
                        hits += 1
                        best = min(best, near)
                if self.zone_fill > 0 and hits < self.zone_fill * len(subs):
                    best = self.background_mm
                if best < self.background_mm:
                    # the ToF reads the range along the zone's ray, not the horizontal distance: the slant range at
                    # the row's centre elevation, as the Pi undoes it (gohome Memory.observe: x cos(elevation)).
                    # Until 2026-12-07 every row read the horizontal distance, which put the upper rows' points about
                    # 60 mm nearer than a wall in the Pi's memory (pi/tools/replay_pivot_sweep.py: the real car's
                    # memory agrees with its live ToF within -6 to +13 mm)
                    best = best / math.cos(math.radians(row_low_edge(r) + ZONE_DEG / 2))
                if self.reads_short and best < self.background_mm:
                    from robot import tofcal
                    c = tofcal.load()
                    lo, hi = c["valid_mm"]
                    raw = (best - c["b"]) / c["k"]
                    if c["measured"] and lo <= raw <= hi:     # the Pi corrects only inside valid_mm
                        best = raw
                grid.append(int(max(20, min(FAR_MM, best))))
        return grid

    def blocked(self, a, b):
        """a, b: (x, y, z) points. True when a box stands in the way below its top."""
        ax, ay, az = a
        bx, by, bz = b
        L = math.hypot(bx - ax, by - ay)
        if L < 1:
            return False
        dx, dy = (bx - ax) / L, (by - ay) / L
        for box in self.boxes:
            t = box.ray(ax, ay, dx, dy)
            if t is not None and t < L - 5 and az + (bz - az) * t / L <= box.h:
                return True
        return False

    def render(self, tags=(), pose=None):
        """tags: [(x, y, heading, centre height, size)] in the home frame. Returns a BGR image."""
        import cv2
        x, y, h = pose or self.truth.follow()
        H = math.radians(h)
        cx, cy = x + CAM_AHEAD_MM * math.cos(H), y + CAM_AHEAD_MM * math.sin(H)
        img = np.zeros((IMG_H, IMG_W, 3), np.uint8)
        img[:IMG_H // 2] = (205, 205, 200)              # wall
        img[IMG_H // 2:] = (120, 150, 175)              # wooden floor

        def proj(px, py, pz):
            dx, dy = px - cx, py - cy
            fwd = dx * math.cos(H) + dy * math.sin(H)
            left = -dx * math.sin(H) + dy * math.cos(H)
            if fwd < 30:
                return None
            return (IMG_W / 2 - IMG_F * left / fwd, IMG_H / 2 - IMG_F * (pz - CAM_HEIGHT_MM) / fwd), fwd

        items = []
        for b in self.boxes:
            pts = [proj(px, py, pz) for px, py in b.corners() for pz in (0, b.h)]
            if any(p is None for p in pts):
                continue
            items.append((max(p[1] for p in pts), "box", b, [p[0] for p in pts]))
        for tx, ty, th, tz, size in tags:
            T = math.radians(th)
            ux, uy = -math.sin(T), math.cos(T)          # along the tag's face, to its left
            pts = [proj(tx + ux * s, ty + uy * s, tz + v) for s, v in
                   ((-size / 2, size / 2), (size / 2, size / 2), (size / 2, -size / 2), (-size / 2, -size / 2))]
            facing = (cx - tx) * math.cos(T) + (cy - ty) * math.sin(T) > 0
            if facing and all(p is not None for p in pts):
                items.append((min(p[1] for p in pts) - 1, "tag", None, [p[0] for p in pts]))
        for _, kind, b, pts in sorted(items, key=lambda it: -it[0]):        # far first
            poly = np.array(pts, np.float32)
            if kind == "box":
                hull = cv2.convexHull(poly).astype(np.int32)
                cv2.fillConvexPoly(img, hull, b.color)
                cv2.polylines(img, [hull], True, (30, 50, 80), 1, cv2.LINE_AA)
            else:
                q = poly.astype(np.int32)
                cv2.fillConvexPoly(img, q, (20, 20, 20))
                inner = poly.mean(axis=0) + (poly - poly.mean(axis=0)) * 0.5
                cv2.fillConvexPoly(img, inner.astype(np.int32), (235, 235, 235))
                cv2.fillConvexPoly(img, (poly.mean(axis=0) + (poly - poly.mean(axis=0)) * 0.25).astype(np.int32),
                                   (20, 20, 20))
        return img


class WorldScene(Scene):
    """A fake_esp32.Scene whose ToF frames come from a World. Set .world before the fake's first frame matters."""

    def __init__(self, world=None, **kw):
        super().__init__(**kw)
        self.world = world

    def frame(self, t_s, travel_at):
        grid = super().frame(t_s, travel_at)
        if self.world is None:
            return grid
        w = self.world.tof_grid(floor_mm=self.floor_mm)
        return [min(a, b) for a, b in zip(grid, w)]
