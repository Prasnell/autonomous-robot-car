"""Approach to anchor (2026-11-01): with the heading unknown, a spot near enough to the home tag to set it.

The heading is set only from a still window of a tag within anchor_max_mm (robot/posefilter.py, Trusted heading:
2000 mm for test tag 10). From further out, robotd works out a spot in the car's own frame from what is reliable
without a heading: the tag's distance and bearing, the ToF obstacles relative to the car, and the odometry pose the
ESP32 keeps (gyro and encoders). Everything here is in that odometry frame; the waypoints go to follow_path with
frame="car", which needs no anchor.

A spot (the camera's position at the stop):
  - CAMERA_TO_TAG_MM from the tag (1700, then 1600 and 1800; 1400 and 1300 on the second try), inside the limit
    with margin, on a ray from the tag no more than SPREAD_DEG off the line to the car's camera now
  - the car facing the tag there (the path's last segment, APPROACH_MM long, points at it)
  - the tag in clear view: the ray from the camera (camera height) to the tag centre (its height) misses every known
    obstacle's footprint, or passes over it (an obstacle's height when known, else OBSTACLE_H_MM: taller than the
    ray, so any obstacle on the line hides the tag). The home box itself is the target, not an obstacle.
  - reachable: the path passes robotd's own follow_path checks (path_ok), passing an obstacle in the way on the
    side with more room, with a waypoint level with its near face

plan() returns the first spot that passes, or None with the reason (no_clear_spot, hidden). Pure Python: no Claude.
"""

import math

from robot import wheels

CAMERA_TO_TAG_MM = {1: (1700, 1600, 1800), 2: (1400, 1300)}    # per try
SPREAD_DEG = (0, 8, -8, 16, -16, 24, -24)
APPROACH_MM = 400               # the last segment, straight at the tag: the car stops facing it
DIRECT_MM = 700                 # a spot this near and about straight ahead: the one waypoint
DIRECT_DEG = 10
OBSTACLE_H_MM = 300.0           # an obstacle's height when unknown: the ToF does not measure it (Part A's are 230)
OBSTACLE_DEPTH_MM = 100.0       # behind a seen face (a tissue box is 90 deep)
VIEW_MARGIN_MM = 40.0           # the ray must miss a footprint by this much
TARGET_MM = 300.0               # an obstacle within this of the tag is the wall (or box) under it
PASS_MM = 210 + 50              # a side waypoint: this far out from the obstacle's edge (the path rule 210, + 50)
SIDE_MARGIN_MM = 60             # side waypoints this far before the near face and past the back
ROOM_CAP_MM = 800.0
CAMERA_AHEAD_MM = 170.0         # rear axle to the lens (robot/tags.py)


def lens_behind_front_mm():
    """The lens behind the front tyres on the wheel set on the car now: 35 on set B, 42 on set C (robot/wheels.py)."""
    return wheels.front_mm() - CAMERA_AHEAD_MM


def _unit(a):
    return math.cos(a), math.sin(a)


def camera_of(pose):
    x, y, h = pose
    c, s = _unit(math.radians(h))
    return x + CAMERA_AHEAD_MM * c, y + CAMERA_AHEAD_MM * s


def tag_xy(pose, dist_mm, bearing_deg):
    """The tag centre in the odometry frame from a sighting (distance and bearing from the camera)."""
    cx, cy = camera_of(pose)
    c, s = _unit(math.radians(pose[2] + bearing_deg))
    return cx + dist_mm * c, cy + dist_mm * s


def to_car(pose, pts):
    """Odometry-frame points to the car frame of follow_path (x ahead of the front, y left), from pose."""
    x, y, h = pose
    c, s = _unit(math.radians(h))
    front = wheels.front_mm()
    fx, fy = x + front * c, y + front * s
    return [((px - fx) * c + (py - fy) * s, -(px - fx) * s + (py - fy) * c) for px, py in pts]


def footprint(ob, seen_from):
    """An obstacle's floor outline: its seen face (edges_home) and OBSTACLE_DEPTH_MM behind it, away from seen_from."""
    (ax, ay), (bx, by) = ob["edges_home"]
    mx, my = (ax + bx) / 2, (ay + by) / 2
    d = math.hypot(mx - seen_from[0], my - seen_from[1]) or 1.0
    vx, vy = (mx - seen_from[0]) / d * OBSTACLE_DEPTH_MM, (my - seen_from[1]) / d * OBSTACLE_DEPTH_MM
    return [(ax, ay), (bx, by), (bx + vx, by + vy), (ax + vx, ay + vy)]


def _seg_dist(p, a, b):
    ax, ay = a
    dx, dy = b[0] - ax, b[1] - ay
    L = dx * dx + dy * dy
    t = 0.0 if L == 0 else max(0.0, min(1.0, ((p[0] - ax) * dx + (p[1] - ay) * dy) / L))
    return math.hypot(p[0] - ax - t * dx, p[1] - ay - t * dy)


def _inside(p, poly):
    n, inside = len(poly), False
    for i in range(n):
        (x1, y1), (x2, y2) = poly[i], poly[(i + 1) % n]
        if (y1 > p[1]) != (y2 > p[1]) and p[0] < (x2 - x1) * (p[1] - y1) / (y2 - y1) + x1:
            inside = not inside
    return inside


def poly_dist(p, poly):
    if _inside(p, poly):
        return 0.0
    return min(_seg_dist(p, poly[i], poly[(i + 1) % len(poly)]) for i in range(len(poly)))


def view_blocker(cam, tag, cam_h, tag_h, obs, seen_from):
    """The id of the first obstacle that hides the tag centre from a camera at cam, or None."""
    L = math.dist(cam, tag)
    n = max(2, int(L / 20))
    for ob in obs:
        if math.dist((ob["x_mm"], ob["y_mm"]), tag) < TARGET_MM:
            continue
        poly = footprint(ob, seen_from)
        h = float(ob.get("height_mm") or OBSTACLE_H_MM)
        for i in range(1, n):
            f = i / n
            p = (cam[0] + (tag[0] - cam[0]) * f, cam[1] + (tag[1] - cam[1]) * f)
            if cam_h + (tag_h - cam_h) * f < h and poly_dist(p, poly) < VIEW_MARGIN_MM:
                return ob["id"]
    return None


def _side_room(ob, side, others, u):
    """Free room beside ob on side (+1 left of the travel direction u, -1 right), capped at ROOM_CAP_MM."""
    nx, ny = -u[1] * side, u[0] * side
    edge = max(ob["edges_home"], key=lambda e: e[0] * nx + e[1] * ny)
    room = ROOM_CAP_MM
    for o in others:
        if o is ob:
            continue
        for e in o["edges_home"]:
            along = (e[0] - edge[0]) * u[0] + (e[1] - edge[1]) * u[1]
            out = (e[0] - edge[0]) * nx + (e[1] - edge[1]) * ny
            if abs(along) < 500 and out > 0:
                room = min(room, out)
    return room, edge, (nx, ny)


def candidates(pose, tag, tries):
    cam = camera_of(pose)
    base = math.atan2(cam[1] - tag[1], cam[0] - tag[0])
    lens = lens_behind_front_mm()
    for r in CAMERA_TO_TAG_MM.get(tries, ()):
        for sp in SPREAD_DEG:
            a = base + math.radians(sp)
            c = (tag[0] + r * math.cos(a), tag[1] + r * math.sin(a))
            u = ((tag[0] - c[0]) / r, (tag[1] - c[1]) / r)              # facing the tag
            front = (c[0] + lens * u[0], c[1] + lens * u[1])
            yield r, sp, c, u, front


def paths_to(pose, front, u, obs, cam):
    """Waypoint lists (odometry frame, front centre) to front, ending along u: straight, then round each obstacle in
    the way on its roomier side first."""
    q = (front[0] - APPROACH_MM * u[0], front[1] - APPROACH_MM * u[1])
    x, y, h = pose
    here = (x + wheels.front_mm() * math.cos(math.radians(h)), y + wheels.front_mm() * math.sin(math.radians(h)))
    d = math.dist(here, front)
    off = abs((math.degrees(math.atan2(front[1] - here[1], front[0] - here[0]))
               - math.degrees(math.atan2(u[1], u[0])) + 180) % 360 - 180)
    if d < DIRECT_MM and off < DIRECT_DEG:
        yield [front]
        return
    yield [q, front]
    travel = ((q[0] - here[0]) / (math.dist(here, q) or 1), (q[1] - here[1]) / (math.dist(here, q) or 1))
    for ob in sorted(obs, key=lambda o: math.dist(here, (o["x_mm"], o["y_mm"]))):
        along = (ob["x_mm"] - here[0]) * travel[0] + (ob["y_mm"] - here[1]) * travel[1]
        if not 0 < along < math.dist(here, q):
            continue
        sides = []
        for side in (1, -1):
            room, edge, n = _side_room(ob, side, obs, travel)
            swing = (edge[0] - here[0]) * n[0] + (edge[1] - here[1]) * n[1]     # the edge's distance out that side
            sides.append((room, swing, side, edge, n))
        # more room first; with equal room, the side that needs the smaller swing out (the obstacle's nearer edge)
        for room, swing, side, edge, n in sorted(sides, key=lambda t: (-t[0], t[1])):
            # an S out to the side before the obstacle's near face, along it, and an S back: waypoints level with
            # the near face (less a margin) and past its back, out by PASS_MM from its edge on that side
            alongs = [(e[0] - here[0]) * travel[0] + (e[1] - here[1]) * travel[1] for e in ob["edges_home"]]
            lat = (edge[0] - here[0]) * n[0] + (edge[1] - here[1]) * n[1] + PASS_MM
            pts = []
            for a in (min(alongs) - SIDE_MARGIN_MM, min(alongs) + OBSTACLE_DEPTH_MM + SIDE_MARGIN_MM):
                pts.append((here[0] + a * travel[0] + lat * n[0], here[1] + a * travel[1] + lat * n[1]))
            yield [*pts, front]
            yield [*pts, q, front]


def plan(pose, sighting, obs, path_ok, tries=1, cam_h=90.0, tag_h=280.0):
    """The anchor spot from pose (odometry) and the home tag sighting (dist_mm, bearing_deg): a dict with
    waypoints (odometry frame) and waypoints_car (follow_path frame="car"), camera_to_tag_mm, spread_deg, the path's
    obstacle passes; or {"none": why, ...}. obs: robot/obstacles.py clusters placed with pose (x_mm, y_mm, edges_home;
    height_mm when known). path_ok(waypoints) -> None, or a short reason the path is refused (robotd's checks)."""
    if tries not in CAMERA_TO_TAG_MM:
        return {"none": "tries_used", "tries": tries}
    tag = tag_xy(pose, *sighting)
    cam_now = camera_of(pose)
    hidden, refused = 0, []
    for r, sp, cam, u, front in candidates(pose, tag, tries):
        b = view_blocker(cam, tag, cam_h, tag_h, obs, cam_now)
        if b:
            hidden += 1
            continue
        for wps in paths_to(pose, front, u, obs, cam):
            why = path_ok(wps)
            if why is None:
                return {"waypoints": [[round(a), round(b_)] for a, b_ in wps],
                        "waypoints_car": [[round(a), round(b_)] for a, b_ in to_car(pose, wps)],
                        "camera_to_tag_mm": r, "spread_deg": sp, "tries": tries,
                        "spot": [round(cam[0]), round(cam[1])]}
            refused.append(why)
    return {"none": "hidden" if hidden and not refused else "no_clear_spot", "hidden": hidden,
            "refused": refused[:3], "tries": tries}
