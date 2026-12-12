#!/usr/bin/env python3
"""Writes pi/fixtures/house_graph.json: a small made-up house for the offline tests. No real home's data.

Three zones (living room, hallway, kitchen), one mapping drive's trail through them and back, tags 10 to 13
(10 home at the origin on the living room's west wall, 11 and 12 anchors, 13 on the kitchen island's door face, a
navigation.yaml landmark_faces entry), and landmarks with camera sightings from the places' panorama frames that
triangulate to their positions. The cabinet in the kitchen has one sighting from the living room on the same
bearing as the room divider (a far sighting, the review page's flag), and the chair and wooden chair are one object.

Every number here is invented. Run it again after a change and commit both files:
    python3 pi/fixtures/make_house.py"""
import json
import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from robot.landmarkreview import _setup  # noqa: E402
from robot.tags import CAMERA_AHEAD_MM  # noqa: E402

OUT = Path(__file__).with_name('house_graph.json')
SESSION = '20260101-090000'          # a made-up mapping session id (the format ~/maps uses)
HEADINGS = (-180, 120, 60, 0, -60, -120)    # each place's panorama, in the order a panorama turns

ZONES = [('z1', 'living room'), ('z2', 'hallway'), ('z3', 'kitchen')]
# the mapping drive in order: id, zone, x, y. p02 to p04 is a spur out to the south corner and back, side by side
# (a side join cuts across its base); the drive goes back down the hallway and along the south wall to home.
PLACES = [
    ('p01', 'z1', 800, 0), ('p02', 'z1', 2400, -400), ('p03', 'z1', 2600, -2500), ('p04', 'z1', 2750, -350),
    ('p05', 'z1', 4600, -1000), ('p06', 'z1', 5600, 1200), ('p07', 'z1', 5000, 2700),
    ('p08', 'z2', 6800, 4000), ('p09', 'z2', 6800, 8000),
    ('p10', 'z3', 4800, 9900), ('p11', 'z3', 5000, 11600), ('p12', 'z3', 2400, 10900), ('p13', 'z3', 800, 10000),
    ('p14', 'z3', 1500, 8000), ('p15', 'z3', 4200, 8300), ('p16', 'z3', 5800, 9000),
    ('p17', 'z2', 7100, 6000), ('p18', 'z1', 5900, 1000), ('p19', 'z1', 4800, -1400), ('p20', 'z1', 2600, -800),
]
TRAIL = [p[0] for p in PLACES] + ['p01']     # back home at the end (the loop closure at tag 10)

TAGS = [
    {'id': 10, 'role': 'home', 'x_mm': 0, 'y_mm': 0, 'heading_deg': 0, 'learned': 'origin'},
    {'id': 11, 'role': 'anchor', 'x_mm': 3000, 'y_mm': -3200, 'heading_deg': 90, 'learned': 'estimated'},
    {'id': 12, 'role': 'anchor', 'x_mm': 7900, 'y_mm': 7000, 'heading_deg': 180, 'learned': 'estimated'},
    {'id': 13, 'role': 'anchor', 'x_mm': 3300, 'y_mm': 10100, 'heading_deg': 0, 'learned': 'estimated'},
]

# id, label, x, y, conf, kind, extra. The island: a 1800 mm deep block, its door face (tag 13) at x 3300.
LANDMARKS = [
    ('lm01', 'digital piano', 3800, 2000, 0.85, 'fixed', {}),
    ('lm02', 'coffee table', 1500, -2700, 0.8, 'fixed', {}),
    ('lm03', 'couch', 4800, -2000, 0.9, 'fixed', {}),
    ('lm04', 'armchair', 2000, -760, 0.8, 'fixed', {}),
    ('lm05', 'desk', 5800, -1900, 0.75, 'fixed', {}),
    ('lm06', 'bookshelf', 200, 2600, 0.8, 'fixed', {}),
    ('lm07', 'ceiling fan', 2500, 800, 0.8, 'fixed', {}),
    ('lm08', 'laptop', 1000, 2600, 0.5, 'portable', {}),
    ('lm09', 'toy van', 3000, 1000, 0.4, 'portable', {}),
    ('lm10', 'light switch', 0, 1400, 0.7, 'fixed', {}),
    ('lm11', 'side table', 5300, -300, 0.4, 'fixed', {'low_confidence': True}),
    ('lm12', 'room divider', None, None, 0.8, 'fixed', {}),     # on the cabinet's far sighting line, below
    ('lm13', 'stairs', 7700, 6000, 0.9, 'fixed', {}),
    ('lm14', 'shoe rack', 6200, 5500, 0.7, 'fixed', {}),
    ('lm15', 'island', 2400, 9800, 0.7, 'fixed', {'notes': ['kitchen island']}),
    ('lm16', 'cabinet', 1200, 7300, 0.7, 'fixed', {}),
    ('lm17', 'dining table', 1300, 9100, 0.8, 'fixed', {}),
    ('lm18', 'chair', 2000, 8700, 0.7, 'portable', {}),
    ('lm19', 'wooden chair', 2000, 8700, 0.7, 'portable', {}),
    ('lm20', 'couch', 3800, 12500, 0.85, 'fixed', {}),
    ('lm21', 'refrigerator', 500, 11800, 0.85, 'fixed', {}),
    ('lm22', 'dish rack', 300, 11000, 0.6, 'portable', {}),
]
# sightings by place (None: every place in the landmark's zone that sees it within SEE_MM). The cabinet: once from
# p05 in the living room (8.4 m, through the room divider's bearing) and once from p14 in the kitchen. The room
# divider: nine sightings from the living room's places.
SEE_MM = 6000
SIGHTINGS = {'lm16': [('p05', 0), ('p14', 0)],
             'lm12': 'nine',
             'lm18': [('p14', 0), ('p15', 0)], 'lm19': [('p14', 0), ('p13', 0)],
             'lm15': [('p10', 0), ('p11', 0), ('p12', 0), ('p13', 0), ('p14', 0), ('p15', 0)]}
DIVIDER_FROM, DIVIDER_RANGE_MM = 'p05', 2600     # the divider sits this far along the cabinet's p05 ray


def wrap(a):
    return (a + 180) % 360 - 180


def main():
    cfg, lens = _setup()
    w, h = lens.size

    def column(bearing):
        """The normalized image column (0 to 1000) at a bearing, at the middle row (labeling.ray's inverse)."""
        def b(x):
            return lens.bearing_deg(x * (w - 1) / 1000, 500 * (h - 1) / 1000)
        lo, hi = 0.0, 1000.0            # bearing falls left to right
        if not b(hi) <= bearing <= b(lo):
            return None
        for _ in range(60):
            mid = (lo + hi) / 2
            lo, hi = (mid, hi) if b(mid) > bearing else (lo, mid)
        return round((lo + hi) / 2)

    zone_of = {p[0]: p[1] for p in PLACES}
    places, prev = [], None
    for i, (pid, zone, x, y) in enumerate(PLACES):
        nxt = PLACES[i + 1] if i + 1 < len(PLACES) else (None, None, 0, 0)
        heading = round(math.degrees(math.atan2(nxt[3] - y, nxt[2] - x)), 1)
        t = 60000 + 40000 * i
        frames = [{'k': k, 'file': f'panoramas/{pid}/{k}.jpg', 'target_deg': float(hd), 'heading_deg': float(hd),
                   'err_deg': 0.0, 'pose': [x, y, float(hd)], 't': t + 1000 * k} for k, hd in enumerate(HEADINGS)]
        places.append({'id': pid, 'session': SESSION, 't': t, 't_end': t + 9000, 'pose': [x, y, heading],
                       'frame': 'home', 'quality': {'anchored': True, 'pose_src': 'tag0', 'heading_src': 'gyro'},
                       'frames': frames, 'tags_seen': [], 'max_err_deg': 0.5, 'elapsed_ms': 9000})
    pose = {p['id']: p['pose'] for p in places}

    def sight(lx, ly, pid, nth=0):
        """[file, point] of the nth panorama frame at pid that sees (lx, ly), nearest the image centre first."""
        out = []
        for f in next(p for p in places if p['id'] == pid)['frames']:
            hd = math.radians(f['heading_deg'])
            ox, oy = f['pose'][0] + CAMERA_AHEAD_MM * math.cos(hd), f['pose'][1] + CAMERA_AHEAD_MM * math.sin(hd)
            brg = wrap(math.degrees(math.atan2(ly - oy, lx - ox)) - f['heading_deg'])
            col = column(brg)
            if col is not None and 40 <= col <= 960:
                out.append((abs(brg), f['file'], [500, col]))
        out.sort()
        return out[nth][1:] if nth < len(out) else None

    # the room divider on the cabinet's p05 ray
    cab = next(l for l in LANDMARKS if l[0] == 'lm16')
    f = sight(cab[2], cab[3], DIVIDER_FROM)
    fr = next(fr for p in places for fr in p['frames'] if fr['file'] == f[0])
    hd = math.radians(fr['heading_deg'])
    ox, oy = fr['pose'][0] + CAMERA_AHEAD_MM * math.cos(hd), fr['pose'][1] + CAMERA_AHEAD_MM * math.sin(hd)
    d = math.dist((ox, oy), cab[2:4])
    divider = (round(ox + (cab[2] - ox) * DIVIDER_RANGE_MM / d), round(oy + (cab[3] - oy) * DIVIDER_RANGE_MM / d))

    landmarks, edges = [], []
    for lid, label, x, y, conf, kind, extra in LANDMARKS:
        if lid == 'lm12':
            x, y = divider
        zone = zone_of[min(PLACES, key=lambda p: math.dist(p[2:4], (x, y)))[0]]
        wanted = SIGHTINGS.get(lid)
        if wanted == 'nine':                # every living room place's best frame, then second frames, to nine
            z1 = [p[0] for p in PLACES if p[1] == 'z1']
            wanted = [w for w in [(pid, 0) for pid in z1] + [(pid, 1) for pid in z1] if sight(x, y, *w)][:9]
        wanted = wanted or [(p[0], 0) for p in PLACES if p[1] == zone
                                        and math.dist(p[2:4], (x, y)) <= SEE_MM][:4]
        frames = []
        for pid, nth in wanted:
            s = sight(x, y, pid, nth)
            if s:
                frames.append({'file': s[0], 'point': s[1], 'place': pid})
        seen = list(dict.fromkeys(fr['place'] for fr in frames))
        lm = {'id': lid, 'label': label, 'x_mm': float(x), 'y_mm': float(y), 'kind': kind, 'conf': conf,
              'low_confidence': bool(extra.get('low_confidence', False)),
              'uncertainty_mm': 900.0 if extra.get('low_confidence') else 250.0,
              'position_method': 'triangulated' if len(seen) > 1 else 'single_view_estimate',
              'seen_from': seen, 'source': 'vlm', 'source_frames': frames, 'notes': extra.get('notes', [])}
        landmarks.append(lm)
        edges.append({'kind': 'contains', 'from': zone, 'to': lid})
        for pid in seen:
            px, py = pose[pid][:2]
            edges.append({'kind': 'sees', 'from': pid, 'to': lid,
                          'bearing_deg': round(math.degrees(math.atan2(y - py, x - px)), 1),
                          'dist_mm': round(math.dist((px, py), (x, y)))})
    for zid, _ in ZONES:
        edges += [{'kind': 'contains', 'from': zid, 'to': p[0]} for p in PLACES if p[1] == zid]
    length = 0
    for a, b in zip(TRAIL, TRAIL[1:]):
        (ax, ay), (bx, by) = pose[a][:2], pose[b][:2]
        n = max(1, round(math.dist((ax, ay), (bx, by)) / 400))
        poly = [[round(ax + (bx - ax) * k / n), round(ay + (by - ay) * k / n)] for k in range(1, n)]
        mm = round(math.dist((ax, ay), (bx, by)))
        length += mm
        edges.append({'kind': 'trail', 'from': a, 'to': b, 'length_mm': mm, 'duration_s': round(mm / 150, 1),
                      'polyline': poly})
    graph = {
        'schema': 'house-graph/1', 'version': 1, 'updated': '2026-01-01T10:00:00+00:00', 'frame': 'home_tag',
        'session': SESSION, 'synthetic': 'pi/fixtures/make_house.py: a made-up house for the tests',
        'zones': [{'id': zid, 'name': name, 'places': [p[0] for p in PLACES if p[1] == zid],
                   'source': 'votes_and_overrides'} for zid, name in ZONES],
        'places': places, 'landmarks': landmarks, 'tags': TAGS, 'ball_sightings': [], 'edges': edges,
        'loop_closure': {'reported': True, 'dx_mm': 0, 'dy_mm': 0, 'dist_mm': 0, 'dh_deg': 0.0},
        'trail': {'rows': len(TRAIL) * 100, 'length_mm': length, 'max_gap_ms': 100}, 'anchor_sessions': [],
    }
    OUT.write_text(json.dumps(graph, indent=1) + '\n')
    print(f'{OUT}: {len(places)} places, {len(landmarks)} landmarks, divider at {divider}, trail {length} mm')


if __name__ == '__main__':
    main()
