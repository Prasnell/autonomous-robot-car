"""Obstacles ahead from one ToF grid (demo2, 2026-10-25): the clusters get_world_state lists, so a model can plan a
path around them from numbers, not only from the picture. Pure logic: robotd sends GRID and passes the 64 values.

The grid (docs/protocol.md GRID): 8x8, row-major, mm, raw. Row 7 (the floor-facing row) is dropped, as the firmware
does (IGNORE_BOTTOM_ROWS = 1); 0 means no target (far). Each column is 7.5 degrees wide, column 0 the leftmost, so
the view is about 30 degrees either side of straight ahead. A column's reading is its nearest zone.

A cluster is a run of neighbouring columns under MAX_MM whose readings differ by at most max(JOIN_MM, JOIN_FRAC).
Per cluster: bearing (centre of its columns, left positive), dist (the nearest reading, as a gap from the front tyres:
the ToF face is the wheel set's setback behind them, wheels.tof_setback_mm()), a rough width (the angle between its
outer columns' centres at that
distance, at least one column; good to about one column, and a cluster at the edge of the view may be wider), where it is relative to the car's front (ahead, left) and, when the pose is known, in the
home frame, and its left and right edge points (seen from the car: the outer columns' readings a quarter zone outside
their centres), the points a path must keep its clearance from. points() gives the hit points the path guard checks
a path against.
"""

import math

from robot import wheels

ZONE_DEG = 7.5
IGNORE_BOTTOM_ROWS = 1
FAR_MM = 4000
MAX_MM = 2000                   # nearer than this counts as an obstacle ahead (a zone is about 260 mm
                                # wide there: positions that far out are rough)
JOIN_MM, JOIN_FRAC = 150, 0.20
EDGE_ZONES = 0.25               # a cluster's edge: a quarter zone outside its outer columns' centres
AHEAD_DEG = 5.0                 # side: "ahead" within this of straight on, else "left" (bearing > 0) or "right"
TOF_AHEAD_MM = wheels.TOF_AHEAD_MM   # ToF face ahead of the rear axle (155, the chassis); the tyres follow the set


def col_bearing(c):
    return (3.5 - c) * ZONE_DEG


def columns(grid):
    """The nearest reading per column, rows 0 to 6, 0 read as far."""
    cols = [FAR_MM] * 8
    for r in range(8 - IGNORE_BOTTOM_ROWS):
        for c in range(8):
            v = grid[r * 8 + c] or FAR_MM
            cols[c] = min(cols[c], v, FAR_MM)
    return cols


def clusters(cols, max_mm=MAX_MM):
    out, cur = [], []
    for c, v in enumerate(cols):
        if v < max_mm and cur and abs(v - cols[cur[-1]]) <= max(JOIN_MM, JOIN_FRAC * min(v, cols[cur[-1]])):
            cur.append(c)
        else:
            if cur:
                out.append(cur)
            cur = [c] if v < max_mm else []
    if cur:
        out.append(cur)
    res = []
    for i, cs in enumerate(out):
        d = min(cols[c] for c in cs)
        b = (col_bearing(cs[0]) + col_bearing(cs[-1])) / 2
        span = max(1, len(cs) - 1) * ZONE_DEG   # outer column centres: zones overlap a little at their edges
        res.append({"id": f"O{i + 1}", "cols": (cs[0], cs[-1]), "tof_mm": d, "bearing_deg": b,
                    "edge_readings": (cols[cs[0]], cols[cs[-1]]),
                    "width_mm": round(2 * d * math.tan(math.radians(span / 2))),
                    "edge": "left" if cs[0] == 0 else ("right" if cs[-1] == 7 else None),
                    "readings": [cols[c] for c in cs]})
    return res


def _tof_point(d, b):
    """A reading d at bearing b: (ahead of the front, left), car frame."""
    return d * math.cos(math.radians(b)) - wheels.tof_setback_mm(), d * math.sin(math.radians(b))


def side_of(bearing_deg):
    """Where an obstacle is as seen from the car now: "left" (positive bearing, CCW, the car's left), "right", or
    "ahead" within AHEAD_DEG. The words the strategist speaks; never from the home frame's y, which flips with the
    car's heading (2026-11-01: facing the tag, home +y is the car's right)."""
    if abs(bearing_deg) <= AHEAD_DEG:
        return "ahead"
    return "left" if bearing_deg > 0 else "right"


def place(cl, pose=None):
    """Adds dist_mm (gap from the front), ahead_mm / left_mm (car frame, from the front centre) and, with a pose,
    x_mm / y_mm in the home frame, of the cluster's nearest face at its centre bearing."""
    ahead, left = _tof_point(cl["tof_mm"], cl["bearing_deg"])
    cl = dict(cl, dist_mm=round(cl["tof_mm"] - wheels.tof_setback_mm()), ahead_mm=round(ahead), left_mm=round(left),
              side=side_of(cl["bearing_deg"]))
    # its left and right edges: the outer columns' readings, a quarter of a zone outside their centres
    (c0, c1), (d0, d1) = cl["cols"], cl["edge_readings"]
    el = _tof_point(d0, col_bearing(c0) + EDGE_ZONES * ZONE_DEG)
    er = _tof_point(d1, col_bearing(c1) - EDGE_ZONES * ZONE_DEG)
    cl["edges_car"] = [[round(v) for v in el], [round(v) for v in er]]
    if pose is not None:
        cl["x_mm"], cl["y_mm"] = (round(v) for v in to_home(pose, ahead, left))
        cl["edges_home"] = [[round(v) for v in to_home(pose, *el)], [round(v) for v in to_home(pose, *er)]]
    return cl


def to_home(pose, ahead, left):
    x, y, h = pose
    H = math.radians(h)
    front = wheels.TOF_AHEAD_MM + wheels.tof_setback_mm()   # the ToF frame's front: the face is on the chassis (155)
    fx, fy = x + front * math.cos(H), y + front * math.sin(H)
    return fx + ahead * math.cos(H) - left * math.sin(H), fy + ahead * math.sin(H) + left * math.cos(H)


def points(cols, pose, max_mm=MAX_MM):
    """Home-frame hit points of every column under max_mm, at the column's centre bearing (a zone only says the
    nearest thing is somewhere in its 7.5 degrees; the path guard is a backup to the model's own margin)."""
    return [to_home(pose, *_tof_point(d, col_bearing(c))) for c, d in enumerate(cols) if d < max_mm]


def lines(cls, max_mm=MAX_MM):
    """world-state text lines for the clusters (already placed)."""
    head = (f"obstacles ahead: (ToF, about 30 deg either side, nearer than {max_mm} mm; dist from the front tyres; "
            "side as seen from the car now: say that one; ahead/left from the front centre)")
    if not cls:
        return [f"obstacles ahead: none nearer than {max_mm} mm (the ToF sees about 30 deg either side)"]
    out = [head]
    for c in cls:
        s = (f"  {c['id']} bearing={c['bearing_deg']:+.0f} dist={c['dist_mm']} side={c['side']} width~{c['width_mm']} "
             f"ahead={c['ahead_mm']} left={c['left_mm']}")
        if "x_mm" in c:
            (lx, ly), (rx, ry) = c["edges_home"]
            s += f" x={c['x_mm']} y={c['y_mm']} edges: left x={lx} y={ly}, right x={rx} y={ry}"
        else:
            (la, ll), (ra, rl) = c["edges_car"]
            s += f" edges: left ahead={la} left={ll}, right ahead={ra} left={rl}"
        if c["edge"]:
            s += f" (runs past the {c['edge']} edge of the view)"
        out.append(s)
    return out
