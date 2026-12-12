"""Semantic landmark selection and shortest routes on recorded, driven trail geometry."""
import heapq
import math
from pathlib import Path

import yaml

CONFIG = Path(__file__).resolve().parents[1] / 'config/navigation.yaml'


def load():
    cfg = yaml.safe_load(CONFIG.read_text())
    from robot.gohome import PRESET_MM_S
    from robot.pathfollow import FIRST_MIN_MM, REACH_MAX_MM, PATH_MAX_MM
    from robot.wheels import front_mm
    for key in ('viewpoint_mm', 'home_viewpoint_mm', 'home_direct_max_deg', 'max_join_mm', 'near_island_mm', 'arrival_mm', 'pass_mm',
                'skip_mm', 'leg_max_mm', 'bearing_tolerance_deg', 'recovery_timeout_s', 'timeout_s', 'lost_route_mm',
                'direct_corridor_mm', 'viewpoint_pass_mm'):
        value = cfg[key]
        if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value) or value <= 0:
            raise ValueError(f'navigation {key} must be a positive finite number')
    for key in ('side_join_mm', 'side_join_saving_mm', 'doorway_trail_mm'):
        value = cfg[key]
        if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value) or value < 0:
            raise ValueError(f'navigation {key} must be a finite number, 0 or more')
    for key in ('home_trail', 'direct'):
        if not isinstance(cfg[key], bool):
            raise ValueError(f'navigation {key} must be true or false')
    if not isinstance(cfg['trail_zones'], list) or not all(isinstance(t, str) and t for t in cfg['trail_zones']):
        raise ValueError('navigation trail_zones must be a list of zone names')
    if not cfg['arrival_mm'] <= cfg['pass_mm'] <= cfg['skip_mm']:
        raise ValueError('navigation needs arrival_mm <= pass_mm <= skip_mm')
    if not cfg['arrival_mm'] <= cfg['viewpoint_pass_mm'] <= cfg['pass_mm']:
        raise ValueError('navigation needs arrival_mm <= viewpoint_pass_mm <= pass_mm')
    if cfg['lost_route_mm'] <= cfg['direct_corridor_mm']:
        raise ValueError('navigation lost_route_mm must be more than direct_corridor_mm')
    if cfg['pivot_preset'] not in ('creep', 'slow'):
        raise ValueError('navigation pivot_preset must be creep or slow')
    if not 0 <= cfg['high_confidence'] <= 1 or cfg['trail_simplify_mm'] < 0:
        raise ValueError('navigation confidence or trail tolerance is out of range')
    if not FIRST_MIN_MM <= cfg['leg_max_mm'] <= min(REACH_MAX_MM-front_mm(), PATH_MAX_MM) :
        raise ValueError('navigation leg length is out of range')
    if cfg['arrival_mm'] < FIRST_MIN_MM/2:
        raise ValueError('navigation arrival tolerance is too small for follow_path minimum residual legs')
    for key in ('open_preset', 'near_preset'):
        if cfg[key] not in PRESET_MM_S:
            raise ValueError(f'unknown navigation {key}')
    if not isinstance(cfg['exclude_terms'], list) or not all(isinstance(t, str) and t for t in cfg['exclude_terms']):
        raise ValueError('navigation exclude_terms must be a list of nonempty strings')
    _check_faces(cfg)
    return cfg


FACE_GAP_MM = (50, 500)         # landmark_faces gap_mm bounds: the DOCK final's 80 mm ToF stop is below, the ToF is good above


def _num(v):
    return not isinstance(v, bool) and isinstance(v, (int, float)) and math.isfinite(v)


def _check_faces(cfg):
    """landmark_faces and the face final's tunables (navigation.yaml)."""
    for key in ('face_settle_mm', 'face_lateral_mm', 'face_sidestep_mm', 'face_look_deg', 'face_tag_wait_s',
                'face_square_deg'):
        if not _num(cfg.get(key)) or cfg[key] <= 0:
            raise ValueError(f'navigation {key} must be a positive finite number')
    faces = cfg.get('landmark_faces') or []
    if not isinstance(faces, list):
        raise ValueError('navigation landmark_faces must be a list')
    seen = set()
    for f in faces:
        if not isinstance(f, dict) or not isinstance(f.get('landmark'), str) or not f['landmark'].strip():
            raise ValueError('navigation landmark_faces: each entry needs a landmark name')
        name = f['landmark'].casefold().strip()
        if name in seen:
            raise ValueError(f'navigation landmark_faces: {f["landmark"]!r} twice')
        seen.add(name)
        if isinstance(f.get('tag'), bool) or not isinstance(f.get('tag'), int):
            raise ValueError(f'navigation landmark_faces {f["landmark"]}: tag must be a printed tag id')
        if not _num(f.get('offset_mm')) or abs(f['offset_mm']) > 2000:
            raise ValueError(f'navigation landmark_faces {f["landmark"]}: offset_mm must be -2000 to 2000')
        if not _num(f.get('gap_mm')) or not FACE_GAP_MM[0] <= f['gap_mm'] <= FACE_GAP_MM[1]:
            raise ValueError(f'navigation landmark_faces {f["landmark"]}: gap_mm must be {FACE_GAP_MM[0]} to '
                             f'{FACE_GAP_MM[1]}')
        if not _num(f.get('approach_mm')) or f['approach_mm'] <= cfg['face_settle_mm']:
            raise ValueError(f'navigation landmark_faces {f["landmark"]}: approach_mm must be more than '
                             'face_settle_mm')


def face_of(landmark, cfg):
    """The landmark_faces entry for a landmark, matched by its (reviewed) label, never its id: ids change when the
    graph is rebuilt. None when it has none."""
    label = str(landmark.get('label', '')).casefold().strip()
    return next((f for f in cfg.get('landmark_faces') or [] if f['landmark'].casefold().strip() == label), None)


def face_points(tag_pose, offset_mm, gap_mm, approach_mm):
    """A tagged face's goal points, every one in the home frame. tag_pose: (x, y, heading) of the tag centre on the
    floor, heading the way its face points (out of the face, docs/world-state.md). In the tag's floor frame (x out
    along the normal, y to the right of someone facing the tag, robot/tags.py) the face point F is (0, offset_mm):
    offset_mm negative is to the left as seen by the car facing the tag.
      F         the face point (the door midline on the face)
      V         the planner's viewpoint: the rear axle approach_mm (lens range) + CAMERA_AHEAD_MM out on the normal
      end       the rear axle at the finish: gap_mm + the set's front point out (wheels.front_mm(), at use time)
      heading   the car's heading facing the face (the tag's heading + 180)"""
    from robot import wheels
    from robot.tags import CAMERA_AHEAD_MM
    tx, ty, th = tag_pose
    h = math.radians(th)
    n = (math.cos(h), math.sin(h))
    right = (-n[1], n[0])
    f = (tx + offset_mm*right[0], ty + offset_mm*right[1])
    out = approach_mm + CAMERA_AHEAD_MM
    end = gap_mm + wheels.front_mm()
    return {'F': f, 'V': (f[0] + out*n[0], f[1] + out*n[1]), 'end': (f[0] + end*n[0], f[1] + end*n[1]),
            'heading_deg': (th + 360) % 360 - 180, 'normal_deg': th, 'tag_pose': tuple(tag_pose),
            'offset_mm': offset_mm, 'gap_mm': gap_mm, 'approach_mm': approach_mm}


KEPT = ('keep', 'rename')       # landmark review decisions that leave a landmark in use


def xy(item):
    return item['x_mm'], item['y_mm']


def landmarks(graph, cfg=None):
    cfg = cfg or load()
    zones = {z['id']: z['name'] for z in graph['zones']}
    membership = {e['to']: e['from'] for e in graph['edges'] if e['kind'] == 'contains'}
    reviewed = bool(graph.get('review'))
    out = []
    for lm in graph['landmarks']:
        # a reviewed graph (pi/tools/landmark_review.py): only the landmarks Prasad kept (or renamed); excluded,
        # merged-away and undecided ones are never a target or an obstacle line
        if reviewed and lm.get('review') not in KEPT:
            continue
        label = lm['label'].casefold()
        if any(term in label for term in cfg['exclude_terms']):
            continue
        low = (lm.get('low_confidence', False) or lm.get('conf', 0) < cfg['high_confidence'])
        zid = lm.get('zone') or membership.get(lm['id'])
        inferred = False
        if zid is None and not low and graph['places']:
            nearest = min(graph['places'], key=lambda p: math.dist(p['pose'][:2], xy(lm)))
            zid = membership.get(nearest['id'])
            inferred = zid is not None
        if low and zid not in zones:
            continue
        if not all(math.isfinite(v) for v in xy(lm)):
            continue
        out.append({**lm, 'zone': zid, 'zone_name': zones.get(zid), 'low_confidence': low,
                    'zone_source': 'nearest_place' if inferred else 'contains'})
    return out


def choose(graph, name, pose, cfg=None, find=False):
    """find: for find_ball, a hiding spot only (a reviewed destination-only landmark, role destination, is where a
    ball cannot be reached: go_to_landmark yes, find_ball no)."""
    if not isinstance(name, str) or not name.strip():
        raise ValueError('landmark_id must be a nonempty id or name')
    candidates = landmarks(graph, cfg)
    if find:
        every = candidates
        candidates = [lm for lm in candidates if lm.get('role') != 'destination']
        try:
            return choose({**graph, 'landmarks': candidates, 'review': None}, name, pose, cfg)
        except ValueError:
            try:
                lm, _ = choose({**graph, 'landmarks': every, 'review': None}, name, pose, cfg)
            except ValueError:
                raise ValueError(f'unknown or non-navigable landmark {name!r}') from None
            raise ValueError(f'landmark {lm["label"]!r} ({lm["id"]}) is a destination only: a ball cannot be '
                             'reached there (go_to_landmark yes, find_ball no)') from None
    query = name.casefold().strip()
    exact = [lm for lm in candidates if lm['id'].casefold() == query]
    if exact:
        return exact[0], 'id'
    zone = None
    for z in sorted(graph['zones'], key=lambda z: -len(z['name'])):
        suffix = ' in the ' + z['name'].casefold()
        if query.endswith(suffix):
            query, zone = query[:-len(suffix)], z['id']
            break
    candidates = [lm for lm in candidates if zone is None or lm['zone'] == zone]
    exact = [lm for lm in candidates if query == lm['label'].casefold()]
    candidates = exact or [lm for lm in candidates if query in lm['label'].casefold().split()
                          or query == ' '.join(lm['label'].casefold().split()[-len(query.split()):])]
    if not candidates or not query:
        raise ValueError(f'unknown or non-navigable landmark {name!r}')
    picked = min(candidates, key=lambda lm: (math.dist(pose[:2], xy(lm)), lm['id']))
    return picked, 'zone' if zone else 'nearest' if len(candidates) > 1 else 'name'


def project(p, a, b):
    d = math.dist(a, b)
    f = max(0, min(1, sum((p[i]-a[i])*(b[i]-a[i]) for i in (0, 1)) / d**2)) if d else 0
    return tuple(a[i] + f*(b[i]-a[i]) for i in (0, 1))


def route(graph, landmark, pose, viewpoint_mm=None, cfg=None):
    """Split trail segments at start projection and viewpoint, then Dijkstra. No visibility shortcuts."""
    from robot.tags import CAMERA_AHEAD_MM
    cfg = cfg or load()
    lens_range = cfg['viewpoint_mm'] if viewpoint_mm is None else viewpoint_mm
    if (isinstance(lens_range, bool) or not isinstance(lens_range, (int, float)) or not math.isfinite(lens_range)
            or lens_range <= 0):
        raise ValueError('viewpoint_mm must be a positive finite distance')
    # viewpoint_mm is the camera lens's range to the landmark once the car faces it (the ball ladder measures
    # lens range). Trail poses are rear-axle poses, and the lens sits CAMERA_AHEAD_MM ahead of the axle.
    radius = lens_range + CAMERA_AHEAD_MM
    places = {p['id']: tuple(p['pose'][:2]) for p in graph['places']}
    segments, seg_edge = [], []
    for e in graph['edges']:
        if e['kind'] != 'trail':
            continue
        poly = [places[e['from']], *map(tuple, e.get('polyline', [])), places[e['to']]]
        for a, b in zip(poly, poly[1:]):
            if a != b:
                segments.append((a, b))
                seg_edge.append((e['from'], e['to']))
    if not segments:
        raise ValueError('no driven trail in house graph')
    joins = side_joins(graph, segments, seg_edge, cfg)
    start_seg = min(range(len(segments)), key=lambda i: math.dist(pose[:2], project(pose, *segments[i])))
    start = project(pose, *segments[start_seg])
    if math.dist(start, pose[:2]) > cfg['max_join_mm']:
        raise ValueError('pose is too far from the recorded trail; start at home or a mapped place')
    target = xy(landmark)
    if landmark['low_confidence']:
        zone = next(z for z in graph['zones'] if z['id'] == landmark['zone'])
        ps = [places[p] for p in zone['places'] if p in places]
        if not ps:
            raise ValueError('landmark zone has no places')
        goals = [min(ps, key=lambda p: math.dist(p, target))]
        method = 'zone_place'
    else:
        # Closest allowed point on each segment: projection outside the radius, or circle intersections.
        goals = []
        for a, b in segments:
            q = project(target, a, b)
            if math.dist(q, target) >= radius:
                goals.append(q)
            dx, dy = b[0]-a[0], b[1]-a[1]
            ax, ay = a[0]-target[0], a[1]-target[1]
            A, B = dx*dx+dy*dy, 2*(ax*dx+ay*dy)
            D = B*B-4*A*(ax*ax+ay*ay-radius*radius)
            if D >= 0:
                for t in ((-B-math.sqrt(D))/(2*A), (-B+math.sqrt(D))/(2*A)):
                    if 0 <= t <= 1:
                        goals.append((a[0]+t*dx, a[1]+t*dy))
        if not goals:
            raise ValueError('no trail viewpoint outside requested landmark range')
        # every point at the nearest allowed range (each crossing of the circle on every segment, both sides of the
        # landmark), then the cheapest along the route below: the first one the route reaches, on the side it arrives
        # from (checked on the 2026-11-23 island route: the first crossing; the far end of the strip
        # was the recovery drive's overshoot, not the viewpoint)
        nearest = min(math.dist(p, target) for p in goals)
        goals = [p for p in goals if math.dist(p, target) <= nearest + 0.01]
        method = 'trail_range'
    adj = {}
    for i, (a, b) in enumerate(segments):
        points = [a, b]
        if i == start_seg:
            points.append(start)
        points.extend(p for p in goals if math.dist(p, project(p, a, b)) < 0.01)
        points.extend(q for _, q, j in joins if j == i)
        points = sorted(set(points), key=lambda p: math.dist(a, p))
        for u, v in zip(points, points[1:]):
            dist = math.dist(u, v)
            adj.setdefault(u, []).append((v, dist))
            adj.setdefault(v, []).append((u, dist))
    join_pairs = set()
    for u, q, _ in joins:
        dist = math.dist(u, q)
        adj.setdefault(u, []).append((q, dist))
        adj.setdefault(q, []).append((u, dist))
        join_pairs.update(((u, q), (q, u)))
    costs, prev, queue = {start: 0.0}, {}, [(0.0, start)]
    while queue:
        cost, u = heapq.heappop(queue)
        if cost != costs[u]:
            continue
        for v, d in adj.get(u, []):
            if cost+d < costs.get(v, float('inf')):
                costs[v], prev[v] = cost+d, u
                heapq.heappush(queue, (cost+d, v))
    reachable = [g for g in goals if g in costs]
    if not reachable:
        raise ValueError('landmark viewpoint is disconnected from the car trail')
    end = min(reachable, key=lambda g: (costs[g], g))
    points, at = [end], end
    while at != start:
        at = prev[at]
        points.append(at)
    points.reverse()
    axle = math.dist(end, target)
    lens = axle - CAMERA_AHEAD_MM
    return {'points': points, 'viewpoint': {'x_mm': end[0], 'y_mm': end[1], 'reference': 'rear_axle',
                                          'method': method, 'landmark_distance_mm': lens,
                                          'axle_distance_mm': axle, 'requested_distance_mm': lens_range,
                                          'beyond_requested': lens > lens_range + 1},
            'length_mm': costs[end], 'join_mm': math.dist(start, pose[:2]),
            'side_joins': [{'from': [round(c) for c in u], 'to': [round(c) for c in v], 'mm': round(math.dist(u, v))}
                           for u, v in zip(points, points[1:]) if (u, v) in join_pairs]}


def seg_dist(p, a, b):
    return math.dist(p[:2], project(p, a, b))


def polyline_dist(p, pts):
    """Distance from p to a polyline (to the point itself when it has one point)."""
    pts = [tuple(q[:2]) for q in pts]
    if len(pts) == 1:
        return math.dist(p[:2], pts[0])
    return min(seg_dist(p, a, b) for a, b in zip(pts, pts[1:]))


def sideways_dist(p, pts):
    """How far p is to the side of a route polyline: the distance to it, except that before its first point and
    beyond its last only the distance across the line counts (a detour that goes round something and still gets
    along, or past the end, is not off the route). One point: the distance to it."""
    pts = [tuple(q[:2]) for q in pts]
    if len(pts) == 1:
        return math.dist(p[:2], pts[0])
    best = polyline_dist(p, pts)
    for (a, b), end in ((pts[:2], 0), (pts[-2:], 1)):
        d = math.dist(a, b)
        if not d:
            continue
        f = sum((p[i]-a[i])*(b[i]-a[i]) for i in (0, 1)) / d**2
        if (end == 0 and f < 0) or (end == 1 and f > 1):
            best = min(best, abs(lateral(p, a, b)))
    return best


def passed(pose, goal, tol):
    """The rear axle within tol of goal with the goal behind it (more than 90 deg off the heading): the car went
    by it. Set B turns only 12 to 19% of a commanded turn while moving, so a goal met a little to the side cannot be
    driven onto (2026-11-23 island: 103 mm abeam of the viewpoint, arrival_mm 100, and on for a metre)."""
    d = math.dist(pose[:2], goal)
    if d > tol:
        return False
    if d < 1:
        return True
    brg = math.degrees(math.atan2(goal[1]-pose[1], goal[0]-pose[0])) - pose[2]
    return abs((brg + 180) % 360 - 180) > 90


def lateral(p, a, b):
    """Signed distance of p from the line through a and b, positive on its left (looking from a to b)."""
    d = math.dist(a, b)
    if d == 0:
        return math.dist(p[:2], a)
    return ((b[0]-a[0])*(p[1]-a[1]) - (b[1]-a[1])*(p[0]-a[0])) / d


def obstacle_landmarks(graph, cfg):
    """[(x, y, id)]: high-confidence, positioned landmarks (not on the ceiling) that a hop or a direct line must keep
    clear of. Things on walls count: a line that close to one runs along the wall."""
    return [(*xy(lm), lm['id']) for lm in graph.get('landmarks', [])
            if lm.get('review') not in ('exclude', 'merged')        # reviewed away: not there (undecided still counts)
            and not lm.get('low_confidence') and lm.get('conf', 0) >= cfg['high_confidence']
            and all(math.isfinite(v) for v in xy(lm)) and 'ceiling' not in lm['label'].casefold()]


def direct_blocker(obstacles, a, b, ignore=None):
    """The first landmark id within the car's half width plus go_home's side_margin_mm of the straight line a-b, or
    None. ignore: the target's own id."""
    from robot import car
    from robot.gohome import load as gohome_load
    corridor = car.half_width_mm() + gohome_load()['side_margin_mm']
    a, b = tuple(a[:2]), tuple(b[:2])
    for x, y, oid in obstacles:
        if oid != ignore and seg_dist((x, y), a, b) < corridor:
            return oid
    return None


def densify(points, step=100.0):
    """The polyline with extra points at most step apart (its own points kept)."""
    out = [tuple(points[0])]
    for a, b in zip(points, points[1:]):
        n = max(1, math.ceil(math.dist(a, b) / step))
        out.extend((a[0]+(b[0]-a[0])*k/n, a[1]+(b[1]-a[1])*k/n) for k in range(1, n+1))
    return out


def plan(graph, landmark, pose, viewpoint_mm=None, cfg=None, home=False, face=None):
    """One trip as stages, every point a rear-axle position in the home frame:
    {'kind': 'direct', 'from', 'goal', 'final'}: a straight reactive drive (go_home's avoidance) inside one zone, kept
    to direct_corridor_mm either side of the line; {'kind': 'trail', 'points', 'final'}: recorded trail points.
    Direct wherever the car and its next goal share a zone: the target itself, or the start of the trail kept
    doorway_trail_mm either side of each zone change and through trail_zones. A direct line that passes a
    high-confidence landmark is driven on the trail instead. The final goal: on the straight line from where the last
    stage starts, viewpoint_mm (lens) from the landmark; for home (home=True) on tag 10's normal; a low-confidence
    landmark's nearest zone place. direct: false, or a graph without zones, gives route() alone, as one trail stage.
    face (face_points(), 2026-12-07): the final goal is the face's V, facing the face, and the target zones are V's;
    the landmark stays an obstacle like any other (it is not the goal point), and a trip that would end on the trail
    gets a last direct stage to V. viewpoint_mm is then the face's approach_mm, and the distances measure from F."""
    from robot.tags import CAMERA_AHEAD_MM
    cfg = cfg or load()
    if face is not None:
        viewpoint_mm = face['approach_mm']
        # route() and the distances below measure from the face point F: the trail goal on the circle through V
        landmark = {**landmark, 'x_mm': face['F'][0], 'y_mm': face['F'][1], 'low_confidence': False}
    lens_range = cfg['viewpoint_mm'] if viewpoint_mm is None else viewpoint_mm
    if (isinstance(lens_range, bool) or not isinstance(lens_range, (int, float)) or not math.isfinite(lens_range)
            or lens_range <= 0):
        raise ValueError('viewpoint_mm must be a positive finite distance')
    radius = lens_range + CAMERA_AHEAD_MM
    target = xy(landmark)
    start = tuple(pose[:2])
    names = {z['id']: z['name'] for z in graph.get('zones', [])}
    trail_only = {t.casefold() for t in cfg['trail_zones']}
    tzones = {zid for zid, name in names.items() if name.casefold() in trail_only}
    target_zones = (zones_at(graph, face['V']) if face is not None
                    else {landmark['zone']} if landmark.get('zone') and not home else zones_at(graph, target))
    obstacles = obstacle_landmarks(graph, cfg)
    ignore = None if face is not None else landmark.get('id')     # the target's own id: a face keeps its landmark

    def final_goal(frm):
        if face is not None:
            return tuple(face['V']), 'face'
        if home:
            h = math.radians(landmark.get('heading_deg', 0))
            return (target[0]+radius*math.cos(h), target[1]+radius*math.sin(h)), 'home_normal'
        if landmark.get('low_confidence'):
            zone = next((z for z in graph['zones'] if z['id'] == landmark.get('zone')), None)
            ps = [tuple(p['pose'][:2]) for p in graph['places'] if zone and p['id'] in zone['places']]
            if ps:
                return min(ps, key=lambda p: math.dist(p, target)), 'zone_place'
        d = math.dist(frm, target)
        if d <= radius:
            return tuple(frm), 'direct'
        # on the viewpoint circle: straight in from frm, else turned round the landmark (10 deg steps, up to 60
        # either way, nearer first) to the first goal whose straight line from frm passes no landmark
        base = math.atan2(frm[1]-target[1], frm[0]-target[0])
        for k in (0, 1, -1, 2, -2, 3, -3, 4, -4, 5, -5, 6, -6):
            a = base + math.radians(10*k)
            g = (target[0]+radius*math.cos(a), target[1]+radius*math.sin(a))
            if direct_blocker(obstacles, frm, g, ignore) is None:
                return g, 'direct' if k == 0 else f'direct_turned_{10*k:+d}'
        return (target[0]+(frm[0]-target[0])*radius/d, target[1]+(frm[1]-target[1])*radius/d), 'direct'

    def zone_names(p):
        return sorted(names.get(z, z) for z in zones_at(graph, p))

    def direct(a, b, final, method=None):
        st = {'kind': 'direct', 'from': tuple(a), 'goal': tuple(b), 'final': final, 'length_mm': math.dist(a, b),
              'zone': zone_names(b)}
        if method:
            st['method'] = method
        return st

    def trail_stage(points, final):
        return {'kind': 'trail', 'points': [tuple(p) for p in points], 'final': final, 'method': 'trail_range',
                'zone': sorted({n for p in (points[0], points[-1]) for n in zone_names(p)})}

    trail, stages, start_zones = None, None, zones_at(graph, start)
    if cfg['direct'] and names and start_zones & target_zones and not start_zones & tzones:
        g, method = final_goal(start)
        if direct_blocker(obstacles, start, g, ignore) is None:
            stages = [direct(start, g, True, method)]
    if stages is None:
        trail = route(graph, landmark, pose, viewpoint_mm, cfg)
        if not cfg['direct'] or not names:
            # no zones (a graph before labeling, the stage 8 fake): no way to tell a zone, the trail alone
            stages = [trail_stage(trail['points'], True)]
            stages[0]['method'] = trail['viewpoint']['method']
        else:
            stages = _stages(graph, trail, start, cfg, tzones, obstacles, ignore, final_goal, direct, trail_stage)
    if face is not None and stages[-1]['kind'] == 'trail':
        # a face ends at V, never on the trail's circle round F (beside the face's ends, as the island's side panel)
        at = stages[-1]['points'][-1]
        stages[-1]['final'] = False
        stages.append(direct(at, tuple(face['V']), True, 'face'))
    last = stages[-1]
    end = last['goal'] if last['kind'] == 'direct' else last['points'][-1]
    axle = math.dist(end, target)
    lens = axle - CAMERA_AHEAD_MM
    length, at = 0.0, start
    for st in stages:
        pts = [st['goal']] if st['kind'] == 'direct' else st['points']
        for p in pts:
            length += math.dist(at, p)
            at = p
    in_trail = [p for st in stages if st['kind'] == 'trail' for p in st['points']]
    joins = [j for j in (trail['side_joins'] if trail else [])
             if any(math.dist(j['from'], p) < 2 for p in in_trail) and any(math.dist(j['to'], p) < 2 for p in in_trail)]
    return {'stages': stages,
            'viewpoint': {'x_mm': end[0], 'y_mm': end[1], 'reference': 'rear_axle', 'method': last.get('method'),
                          'landmark_distance_mm': lens, 'axle_distance_mm': axle, 'requested_distance_mm': lens_range,
                          'beyond_requested': lens > lens_range + 1},
            'length_mm': length, 'trail_route_mm': trail['length_mm'] if trail else None,
            'join_mm': trail['join_mm'] if trail else 0.0, 'side_joins': joins,
            'start_zone': zone_names(start), 'target_zone': sorted(names.get(z, z) for z in target_zones)}


def _stages(graph, trail, start, cfg, tzones, obstacles, ignore, final_goal, direct, trail_stage):
    """plan()'s stages along a trail route: the trail kept near zone changes and in trail zones, direct between."""
    pts = densify(trail['points'])
    labels = [frozenset(zones_at(graph, p)) for p in pts]
    s = [0.0]
    for a, b in zip(pts, pts[1:]):
        s.append(s[-1] + math.dist(a, b))
    cross = [(s[i-1]+s[i])/2 for i in range(1, len(pts)) if labels[i] != labels[i-1]]
    reach = cfg['doorway_trail_mm']
    # a point in no zone (a place left out of every zone) stays on the trail
    keep = [not labels[i] or bool(labels[i] & tzones) or any(abs(s[i]-c) <= reach for c in cross)
            for i in range(len(pts))]
    runs = []
    for i, k in enumerate(keep):
        if runs and runs[-1][0] == k:
            runs[-1][2] = i
        else:
            runs.append([k, i, i])
    stages, at = [], start
    for n, (kept, i, j) in enumerate(runs):
        last = n == len(runs) - 1
        if kept:
            stages.append(trail_stage(pts[i:j+1], last))
            at = pts[j]
        elif last:
            g, method = final_goal(at)
            if direct_blocker(obstacles, at, g, ignore) is None:
                stages.append(direct(at, g, True, method))
            else:
                stages.append(trail_stage(pts[i:], True))
        else:
            g = pts[j+1]
            if direct_blocker(obstacles, at, g, ignore) is None:
                stages.append(direct(at, g, False))
            else:
                stages.append(trail_stage(pts[i:j+1], False))
            at = g if stages[-1]['kind'] == 'direct' else pts[j]
    merged = []
    for st in stages:
        if merged and st['kind'] == 'trail' and merged[-1]['kind'] == 'trail':
            merged[-1] = trail_stage(merged[-1]['points'] + st['points'], st['final'])
        else:
            merged.append(st)
    if merged[-1]['kind'] == 'trail' and merged[-1]['final']:
        merged[-1]['method'] = trail['viewpoint']['method']
    return merged


def _trail_zones(graph):
    """{place id: zone ids}; empty when the graph has no zones yet."""
    out = {}
    for z in graph.get('zones', []):
        for p in z.get('places', []):
            out.setdefault(p, set()).add(z['id'])
    return out


def side_joins(graph, segments, seg_edge, cfg):
    """Hops between trails that run side by side: [(trail vertex, point on another segment, that segment's index)].

    A hop is at most side_join_mm (centre line to centre line) and saves at least side_join_saving_mm of trail driving
    (so a bend's own corner is never cut). The space between the two trails must be clear by the trail's own corridor:
    both trails in a common zone (no wall between rooms), and no high-confidence landmark within the car's half width
    plus go_home's side_margin_mm of the hop. Live ToF checks on every leg stay the backstop."""
    reach, saving = cfg['side_join_mm'], cfg['side_join_saving_mm']
    if reach <= 0:
        return []
    from robot import car
    from robot.gohome import load as gohome_load
    corridor = car.half_width_mm() + gohome_load()['side_margin_mm']
    zones = _trail_zones(graph)
    obstacles = [(x, y) for x, y, _ in obstacle_landmarks(graph, cfg)]
    adj = {}
    for a, b in segments:
        d = math.dist(a, b)
        adj.setdefault(a, []).append((b, d))
        adj.setdefault(b, []).append((a, d))

    def trail_near(u, cutoff):
        """Trail distance from vertex u to every vertex within cutoff."""
        best, queue = {u: 0.0}, [(0.0, u)]
        while queue:
            c, p = heapq.heappop(queue)
            if c != best[p]:
                continue
            for v, d in adj[p]:
                if c+d <= cutoff and c+d < best.get(v, math.inf):
                    best[v] = c+d
                    heapq.heappush(queue, (c+d, v))
        return best

    def common_zone(i, j):
        if not zones:
            return True
        zi = set().union(*(zones.get(p, set()) for p in seg_edge[i]))
        zj = set().union(*(zones.get(p, set()) for p in seg_edge[j]))
        return bool(zi & zj)

    owner = {}
    for i, (a, b) in enumerate(segments):
        owner.setdefault(a, i)
        owner.setdefault(b, i)
    out = []
    for u, i in owner.items():
        near = None
        for j, (a, b) in enumerate(segments):
            q = project(u, a, b)
            d = math.dist(u, q)
            if d > reach or d < 1 or not common_zone(i, j):
                continue
            if near is None:
                near = trail_near(u, reach + saving)
            # along the trail from u to q, the shorter way round (inf when farther than the cutoff)
            along = min(near.get(a, math.inf) + math.dist(a, q), near.get(b, math.inf) + math.dist(b, q))
            if along < d + saving:
                continue
            if any(math.dist(o, project(o, u, q)) < corridor for o in obstacles):
                continue
            out.append((u, q, j))
    return out


def simplify(points, tolerance, leg_max_mm=None):
    """Retain trail bends; bound the chord's deviation from every recorded point."""
    if len(points) < 3:
        return points
    deviations = [math.dist(p, project(p, points[0], points[-1])) for p in points[1:-1]]
    worst = max(deviations)
    if worst <= tolerance and math.dist(points[0], points[-1]) <= (leg_max_mm or load()['leg_max_mm']):
        return [points[0], points[-1]]
    k = deviations.index(worst)+1 if worst > tolerance else len(points)//2
    return simplify(points[:k+1], tolerance, leg_max_mm)[:-1] + simplify(points[k:], tolerance, leg_max_mm)


def speed(graph, start, end, cfg, cap):
    from robot.gohome import PRESET_MM_S
    zones = {z['id']: z for z in graph['zones']}
    kitchen = [p['pose'][:2] for p in graph['places']
               if any(p['id'] in z['places'] and z['name'] == 'kitchen' for z in zones.values())]
    islands = [xy(lm) for lm in graph['landmarks'] if lm['label'].casefold() == 'island']
    near = any(math.dist(p, project(p, start[:2], end)) <= cfg['near_island_mm'] for p in kitchen+islands)
    return min(cap, PRESET_MM_S[cfg['near_preset'] if near else cfg['open_preset']])


def home_target(graph):
    """The home tag as a navigation target (the map origin unless the graph's home tag says otherwise)."""
    tag = next((t for t in graph.get('tags', []) if t.get('role') == 'home'), {})
    return {'id': 'home', 'label': 'home', 'kind': 'tag', 'x_mm': tag.get('x_mm', 0), 'y_mm': tag.get('y_mm', 0),
            'heading_deg': tag.get('heading_deg', 0), 'zone': None, 'zone_name': None, 'zone_source': None, 'conf': 1.0, 'low_confidence': False}


def home_direct(graph, pose, cfg):
    """True when the reactive go_home can go straight to tag 10 from pose: in home's zone, and within
    home_direct_max_deg of the tag's normal (further round, the dock's ToF meets the wall too obliquely to confirm it)."""
    home = home_target(graph)
    if not zones_at(graph, pose) & zones_at(graph, (home['x_mm'], home['y_mm'])):
        return False
    off = math.degrees(math.atan2(pose[1]-home['y_mm'], pose[0]-home['x_mm'])) - home['heading_deg']
    return abs((off + 180) % 360 - 180) <= cfg['home_direct_max_deg']


def zones_at(graph, point):
    """The zone ids of the place nearest to point (an empty set without places or zones)."""
    if not graph.get('places'):
        return set()
    nearest = min(graph['places'], key=lambda p: math.dist(p['pose'][:2], point[:2]))['id']
    return _trail_zones(graph).get(nearest, set())


def public(lm):
    return {k: lm.get(k) for k in ('id', 'label', 'kind', 'x_mm', 'y_mm', 'zone', 'zone_name',
                                  'zone_source', 'conf', 'low_confidence', 'role')}


def front_waypoint(pose, goal):
    """Translate a rear-axle goal to follow_path's front reference, respecting its minimum leg."""
    from robot import pathfollow, wheels
    h = math.atan2(goal[1]-pose[1], goal[0]-pose[0])
    reach = wheels.front_mm()
    point = (goal[0]+reach*math.cos(h), goal[1]+reach*math.sin(h))
    gap = math.dist(point, pathfollow.front_of(pose))
    if gap < pathfollow.FIRST_MIN_MM:
        # At most FIRST_MIN_MM-arrival_mm extra travel; still inside the viewpoint tolerance.
        reach += pathfollow.FIRST_MIN_MM-gap+1
        point = (goal[0]+reach*math.cos(h), goal[1]+reach*math.sin(h))
    return point
