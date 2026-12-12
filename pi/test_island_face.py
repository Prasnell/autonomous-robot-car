#!/usr/bin/env python3
"""go_to_landmark at a tagged face (navigation.yaml landmark_faces, 2026-12-07): the face points F and V from a tag
pose, the planner on the fixture house (pi/fixtures/house_graph.json: without the face its viewpoint, 1000 mm from the
island's centre, leaves the front tyres a few cm from the doors), and the tag-steered line (robot/facedock.py) in a
kinematic sim. The fake ESP32 run is test_navigation.py's island case.

Run: python3 -m pytest pi/test_island_face.py   (or python3 pi/test_island_face.py)"""
import json
import math
import unittest
from pathlib import Path

from robot import facedock, gototag, navigation as n, wheels
from robot.tags import CAMERA_AHEAD_MM

FIXTURE = Path(__file__).parent / 'fixtures/house_graph.json'     # the made-up fixture house
TAG13 = (3300, 10100, 0.0)      # tag 13's measured pose on the island's door face (tag_set)
ISLAND_RUNS = {'dock_a': (305, 21, 180), 'dock_b': (341, 20, 180)}      # plan start poses, docked at home
OLD_VIEWPOINT = (3539, 9532)    # the island's viewpoint without its face: 239 mm out from the doors
# the ToF's points on the doors in front of the old viewpoint (the refusals' blk=), on the face, near F
PANEL = [(3300, 9460), (3302, 9510), (3299, 9560), (3301, 9600), (3300, 9490), (3303, 9540)]
CLEARANCE_MM = 208              # half set C's width + 100, as the refusals asked


def sighting(car, tag_pose, t_pi=0):
    v = gototag.sim_view(car, tag_pose, height_mm=280, size_mm=162.6)
    if v is None:
        return None
    return gototag.Sighting(t_pi, 13, v['dist_mm'], v['bearing_deg'], v['perp_mm'], v['heading_deg'])


class FacePoints(unittest.TestCase):
    def test_offset_signs_and_normal(self):
        # a tag at the origin facing +x: the car facing it looks along -x, its left is -y
        left = n.face_points((0, 0, 0), -270, 200, 1000)
        right = n.face_points((0, 0, 0), 270, 200, 1000)
        self.assertAlmostEqual(left['F'][0], 0)
        self.assertAlmostEqual(left['F'][1], -270)
        self.assertAlmostEqual(right['F'][1], 270)
        self.assertAlmostEqual(left['V'][0], 1000 + CAMERA_AHEAD_MM)
        self.assertAlmostEqual(left['V'][1], -270)
        self.assertAlmostEqual(left['end'][0], 200 + wheels.front_mm())
        self.assertAlmostEqual(facedock.wrap(left['heading_deg'] - 180), 0)
        # a tag facing +y at (1000, 0): the car faces -y, its left is +x
        f = n.face_points((1000, 0, 90), -270, 200, 1000)
        self.assertAlmostEqual(f['F'][0], 1270)
        self.assertAlmostEqual(f['F'][1], 0, places=6)
        self.assertAlmostEqual(f['V'][1], 1170)
        self.assertAlmostEqual(f['heading_deg'], -90)

    def test_island_heading_points_out_of_the_face(self):
        """Tag 13's heading points out of the island's face: V lies on the far side of F from the island's point."""
        g = json.loads(FIXTURE.read_text())
        island = next(lm for lm in g['landmarks'] if lm['id'] == 'lm15')
        f = n.face_points(TAG13, -270, 200, 1000)
        self.assertEqual([round(c) for c in f['F']], [3300, 9830])
        self.assertEqual([round(c) for c in f['V']], [4470, 9830])
        self.assertAlmostEqual(f['heading_deg'], -180)
        c = (island['x_mm'], island['y_mm'])
        self.assertGreater(math.dist(f['V'], c), math.dist(f['F'], c) + 1000)
        # the ToF's door points are on the face (x 3300) within 400 mm of F, and the old viewpoint is in front of them
        for p in PANEL:
            self.assertLess(abs(p[0] - f['F'][0]), 10)
            self.assertLess(math.dist(p, f["F"]), 400)
            self.assertLess(math.dist(p, OLD_VIEWPOINT), 300)

    def test_face_matched_by_label_not_id(self):
        cfg = n.load()
        entry = n.face_of({'id': 'lm15', 'label': 'island'}, cfg)
        self.assertEqual(entry['tag'], 13)
        self.assertEqual(n.face_of({'id': 'zz999', 'label': 'Island'}, cfg)['tag'], 13)      # a rebuilt graph's id
        self.assertIsNone(n.face_of({'id': 'lm15', 'label': 'piano'}, cfg))
        for e in cfg['landmark_faces']:
            self.assertEqual(set(e), {'landmark', 'tag', 'offset_mm', 'gap_mm', 'approach_mm'})

    def test_config_checks(self):
        cfg = n.load()
        bad = [{'landmark': 'island', 'tag': 13, 'offset_mm': -270, 'gap_mm': 20, 'approach_mm': 1000},
               {'landmark': 'island', 'tag': '13', 'offset_mm': -270, 'gap_mm': 200, 'approach_mm': 1000},
               {'landmark': 'island', 'tag': 13, 'offset_mm': -270, 'gap_mm': 200, 'approach_mm': 500},
               {'tag': 13, 'offset_mm': -270, 'gap_mm': 200, 'approach_mm': 1000}]
        for entry in bad:
            with self.assertRaises(ValueError):
                n._check_faces({**cfg, 'landmark_faces': [entry]})
        with self.assertRaises(ValueError):
            n._check_faces({**cfg, 'landmark_faces': cfg['landmark_faces'] * 2})


class IslandReplays(unittest.TestCase):
    """The plan go_to_landmark island now makes from both runs' start poses (the dock)."""

    def setUp(self):
        self.g = json.loads(FIXTURE.read_text())
        self.cfg = n.load()
        self.lm, _ = n.choose(self.g, 'island', (305, 21, 180), self.cfg)
        e = n.face_of(self.lm, self.cfg)
        self.face = n.face_points(TAG13, e['offset_mm'], e['gap_mm'], e['approach_mm'])

    def test_old_viewpoint_was_beside_the_panel(self):
        for run, start in ISLAND_RUNS.items():
            v = n.plan(self.g, self.lm, start, cfg=self.cfg)['viewpoint']
            self.assertLess(math.dist((v['x_mm'], v['y_mm']), OLD_VIEWPOINT), 5, run)

    def test_plan_ends_at_v_clear_of_every_obstacle(self):
        obstacles = n.obstacle_landmarks(self.g, self.cfg)
        self.assertIn('lm15', [o for _, _, o in obstacles], 'the island stays an obstacle landmark')
        for run, start in ISLAND_RUNS.items():
            p = n.plan(self.g, self.lm, start, cfg=self.cfg, face=self.face)
            v = (p['viewpoint']['x_mm'], p['viewpoint']['y_mm'])
            self.assertLess(math.dist(v, self.face['V']), 1, run)
            self.assertEqual(p['viewpoint']['method'], 'face')
            self.assertAlmostEqual(p['viewpoint']['landmark_distance_mm'], 1000, places=3)
            clear = min(math.dist(v, (x, y)) for x, y, _ in obstacles)
            self.assertGreaterEqual(clear, CLEARANCE_MM, run)
            last = p['stages'][-1]
            self.assertEqual((last['kind'], last['final'], last['method']), ('direct', True, 'face'))
            self.assertEqual(last['zone'], ['kitchen'])
            # the last leg passes no landmark, the island included (it is no longer the ignored target)
            self.assertIsNone(n.direct_blocker(obstacles, last['from'], last['goal']))
            for x, y, oid in obstacles:
                self.assertGreaterEqual(n.seg_dist((x, y), last['from'], last['goal']), CLEARANCE_MM, oid)
            # in the kitchen it never comes nearer the doors than V (the old viewpoint was 239 mm out)
            pts = [st['goal'] for st in p['stages'] if st['kind'] == 'direct']
            pts += [q for st in p['stages'] if st['kind'] == 'trail' for q in st['points']]
            kitchen = [q for q in pts if 'z3' in n.zones_at(self.g, q)]
            self.assertTrue(kitchen)
            self.assertGreater(min(math.dist(q, self.face['F']) for q in kitchen), 1100, run)
            print(run, 'V', [round(c) for c in v], 'clearance', round(clear), 'route_mm', round(p['length_mm']))

    def test_face_ends_on_v_after_a_trail_stage(self):
        """direct: false (trail only): the face still ends with a direct stage to V, not on the trail's circle."""
        cfg = {**self.cfg, 'direct': False}
        p = n.plan(self.g, self.lm, (305, 21, 180), cfg=cfg, face=self.face)
        self.assertEqual(p['stages'][-1]['kind'], 'direct')
        self.assertFalse(p['stages'][-2]['final'])
        self.assertLess(math.dist(p['stages'][-1]['goal'], self.face['V']), 1)


class Controller(unittest.TestCase):
    def test_solver_theta_matches_the_sim(self):
        for car in [(1170, -270, 180), (1100, -150, 170), (900, -300, -170)]:
            v = gototag.sim_view(car, (0, 0, 0), height_mm=280, size_mm=162.6)
            s = gototag.Sighting(0, 13, v['dist_mm'], v['bearing_deg'], v['perp_mm'], v['heading_deg'])
            self.assertAlmostEqual(facedock.solver_theta(s), v['pose'][2], places=6)
            x, y = facedock.locate(s, v['pose'][2])
            self.assertAlmostEqual(x, v['pose'][0], places=6)
            self.assertAlmostEqual(y, v['pose'][1], places=6)

    def test_frame_k_tag_then_map(self):
        tag = (3300, 10100, -2.3)
        car = (4458, 9787, 175.0)       # pose heading 175 = face frame 177.3
        s = sighting(car, tag)
        k, src = facedock.frame_k([(s, car[2])] * 4, tag[2])
        self.assertEqual(src, 'tag')
        self.assertAlmostEqual(k, -2.3, places=6)
        self.assertEqual(facedock.frame_k([(s, car[2])], 7.0), (7.0, 'map'))

    def settle(self, start, k_err=0.0, tag=TAG13, offset=-270):
        """robotd's legs on exact kinematics (a rear-axle pivot, a straight drive): fix the frame from a still window
        at start, the leg to the settle range, a re-measure, at most one sidestep. k_err: the face frame's heading
        off by this (the map's tag heading when the window is short). Returns the true face-frame pose at the end."""
        cfg = n.load()
        ff = facedock.FaceFrame(tag[2] + k_err)
        car = list(start)

        def measure():
            s = sighting(tuple(car), tag)
            self.assertIsNotNone(s, car)
            ff.fix_window([(s, tuple(car))])
            return ff.to_face(tuple(car))

        def drive(fp, x_axle):
            deg, mm = facedock.leg(fp, x_axle, offset)
            car[2] = facedock.wrap(car[2] + deg)
            car[0] += mm * math.cos(math.radians(car[2]))
            car[1] += mm * math.sin(math.radians(car[2]))

        fp = measure()
        drive(fp, facedock.axle_at_lens(cfg['face_settle_mm']))
        fp = measure()
        if abs(fp[1] - offset) > cfg['face_lateral_mm']:
            drive(fp, fp[0] - cfg['face_sidestep_mm'])
            fp = measure()
        car[2] = facedock.wrap(car[2] + facedock.wrap(180 - fp[2]))       # square up
        truth = gototag.sim_view(tuple(car), tag, height_mm=280, size_mm=162.6)['pose']
        return truth, ff

    def test_legs_from_v_end_on_f(self):
        face = n.face_points(TAG13, -270, 200, 1000)
        right = (-math.sin(math.radians(TAG13[2])), math.cos(math.radians(TAG13[2])))   # along the face, the tag's right
        for dy, dh in [(0, 0), (120, 6), (-120, -6), (80, -10), (100, 0)]:
            # V reached 100 mm or more to the side, turned a little (a recovery drive's arrival)
            start = (face['V'][0] + dy * right[0], face['V'][1] + dy * right[1], face['heading_deg'] + dh)
            truth, ff = self.settle(start)
            self.assertLess(abs(truth[1] + 270), 5, (dy, dh, truth))
            self.assertLess(abs(facedock.wrap(180 - truth[2])), 0.5, (dy, dh, truth))
            self.assertAlmostEqual(facedock.lens_range(truth), 600, delta=30)

    def test_map_heading_error_costs_little(self):
        """With a 2 degree error in k (the map's tag heading), the end is within the floor sheet's 50 mm and the
        heading within 2 degrees of square."""
        face = n.face_points(TAG13, -270, 200, 1000)
        truth, _ = self.settle(face['V'] + (face['heading_deg'] + 5,), k_err=2.0)
        self.assertLess(abs(truth[1] + 270), 50, truth)
        self.assertLess(abs(facedock.wrap(180 - truth[2])), 2.5, truth)

    def test_leg_geometry(self):
        deg, mm = facedock.leg((1170, -270, 180), 770, -270)
        self.assertAlmostEqual(deg, 0)
        self.assertAlmostEqual(mm, 400)
        deg, mm = facedock.leg((1170, -170, 180), 770, -270)        # 100 mm right of the line: turn left (CCW)
        self.assertAlmostEqual(deg, math.degrees(math.atan2(100, 400)))
        self.assertEqual(facedock.leg((700, -270, 180), 770, -270), (0.0, 0.0))     # behind: no leg

    def test_lateral_sign(self):
        """lateral is + to the right of F seen facing the face (the tag's side here)."""
        face = n.face_points(TAG13, -270, 200, 1000)
        right = (-math.sin(math.radians(TAG13[2])), math.cos(math.radians(TAG13[2])))   # along the face, the tag's right
        car = (face['V'][0] + 100 * right[0], face['V'][1] + 100 * right[1], face['heading_deg'])
        ff = facedock.FaceFrame(TAG13[2])
        fp = ff.fix(sighting(car, TAG13), car)
        self.assertAlmostEqual(fp[1] - (-270), 100, delta=1)
        self.assertAlmostEqual(ff.last_seen[2], 1000, delta=1)

    def test_frame_carries_on_the_pose(self):
        """Fixed once, the frame follows the pose with no more sightings (the tag out of the picture close in)."""
        face = n.face_points(TAG13, -270, 200, 1000)
        car = face['V'] + (face['heading_deg'],)
        ff = facedock.FaceFrame(TAG13[2])
        ff.fix(sighting(car, TAG13), car)
        h = math.radians(face['heading_deg'])
        on = (car[0] + 500 * math.cos(h), car[1] + 500 * math.sin(h), car[2])
        fp = ff.to_face(on)
        self.assertAlmostEqual(fp[0], 670, delta=1)
        self.assertAlmostEqual(fp[1], -270, delta=1)
        self.assertAlmostEqual(facedock.front_gap(fp), 670 - wheels.front_mm(), delta=1)


if __name__ == '__main__':
    unittest.main()
