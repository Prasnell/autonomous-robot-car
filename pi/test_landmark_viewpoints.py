#!/usr/bin/env python3
"""pi/tools/check_landmark_viewpoints.py: the side-arc and pivot maths, the refusal parser, and the island rows on the
fixture house (pi/fixtures/house_graph.json) with the ToF's points on the island's doors in front of its old viewpoint.
Offline, no robotd.

Run: python3 pi/test_landmark_viewpoints.py"""
import json
import math
import tempfile
import unittest
from pathlib import Path

from robot import navigation, wheels
from tools import check_landmark_viewpoints as c

FIXTURE = Path(__file__).parent / 'fixtures/house_graph.json'
PANEL = [(3300, 9460), (3302, 9510), (3299, 9560), (3301, 9600), (3300, 9490), (3303, 9540)]
TAG13 = (3300, 10100, 0.0)
OLD_ISLAND = (3539, 9532)       # the island's viewpoint without its face


class ArcAndPivot(unittest.TestCase):
    def test_arc_simple(self):
        start, width = c.arc_of([10, 40, 80])
        self.assertAlmostEqual(start, 10)
        self.assertAlmostEqual(width, 70)
        self.assertEqual(c.outside_arc(50, (start, width)), 0)
        self.assertAlmostEqual(c.outside_arc(100, (start, width)), 20)
        self.assertAlmostEqual(c.outside_arc(0, (start, width)), 10)

    def test_arc_across_zero(self):
        start, width = c.arc_of([350, 10, -20])         # -20 is 340
        self.assertAlmostEqual(start, 340)
        self.assertAlmostEqual(width, 30)
        self.assertEqual(c.outside_arc(0, (start, width)), 0)
        self.assertAlmostEqual(c.outside_arc(30, (start, width)), 20)
        self.assertAlmostEqual(c.outside_arc(300, (start, width)), 40)

    def test_arc_one_and_none(self):
        self.assertEqual(c.arc_of([]), None)
        self.assertEqual(c.arc_of([200]), (200, 0.0))
        self.assertAlmostEqual(c.outside_arc(170, (200, 0.0)), 30)
        # the far side is measured the short way round
        self.assertAlmostEqual(c.outside_arc(20, (200, 0.0)), 180)

    def test_arc_wide(self):
        start, width = c.arc_of([0, 100, 200, 300])     # gaps 100, 100, 100, 60: leave out a 100 one, 260 wide
        self.assertAlmostEqual(width, 260)
        for a in (0, 100, 200, 300):
            self.assertEqual(c.outside_arc(a, (start, width)), 0)

    def test_pivot(self):
        self.assertAlmostEqual(c.pivot_deg(0, 30), 30)
        self.assertAlmostEqual(c.pivot_deg(170, -170), 20)        # across 180: the short way
        self.assertAlmostEqual(c.pivot_deg(-170, 170), -20)
        self.assertAlmostEqual(c.pivot_deg(90, -90), -180)
        self.assertAlmostEqual(c.bearing((0, 0), (0, 10)), 90)


class Rows(unittest.TestCase):
    def setUp(self):
        wheels.set_active('C')
        self.g = json.loads(FIXTURE.read_text())
        self.cfg = navigation.load()
        self.obstacles = navigation.obstacle_landmarks(self.g, self.cfg)
        self.edges = [(x, y, 'panel') for x, y in PANEL]
        self.trails = c.trail_polylines(self.g)
        self.starts = c.starts(self.g, self.cfg)
        self.island, _ = navigation.choose(self.g, 'island', self.starts['dock'], self.cfg)

    def tearDown(self):
        wheels.set_active(wheels.BASE_SET)

    def test_starts(self):
        self.assertEqual(set(self.starts), {'dock', 'hallway', 'kitchen'})
        self.assertAlmostEqual(self.starts['dock'][0], 75 + wheels.front_mm())
        self.assertEqual(navigation.zones_at(self.g, self.starts['hallway']), {'z2'})
        self.assertEqual(self.starts['kitchen'][:2], (2400, 10900))       # p12, the kitchen place nearest the island

    def test_old_island_viewpoint_fails_clearance(self):
        row, _ = c.check(self.g, self.cfg, self.island, self.starts['dock'], None, self.obstacles, self.edges,
                         self.trails)
        self.assertLess(math.dist(row['viewpoint'], OLD_ISLAND), 5)
        self.assertEqual(row['cols']['clearance'][0], 'FAIL', row['cols'])
        self.assertEqual(row['clear'][1], 'ToF panel')
        # with the graph's points only it would pass: the panel is in no graph
        row, _ = c.check(self.g, self.cfg, self.island, self.starts['dock'], None, self.obstacles, [], self.trails)
        self.assertEqual(row['cols']['clearance'][0], 'PASS')

    def test_island_face_passes(self):
        e = navigation.face_of(self.island, self.cfg)
        face = navigation.face_points(TAG13, e['offset_mm'], e['gap_mm'], e['approach_mm'])
        for start in ('dock', 'hallway'):
            row, _ = c.check(self.g, self.cfg, self.island, self.starts[start], face, self.obstacles, self.edges,
                             self.trails)
            self.assertEqual(row['method'], 'face')
            self.assertEqual(c.worst(row), 0, (start, row['cols']))

    def test_refusal_parser(self):
        with tempfile.TemporaryDirectory() as tmp:
            run = Path(tmp) / '20260102-100000-demo'
            run.mkdir()
            (run / 'controller.log').write_text(
                '72521 go_to_landmark event=refused goal=3558,9632 front=3353,9660 pose=4400,9600,179 '
                'blk=3300,9560;3302,9660;3305,9662 detail=x\n'
                '72600 go_to_landmark event=drive blk=1,1\n')
            edges = c.tof_edges(tmp)
        self.assertEqual([e[:2] for e in edges], [(3300, 9560), (3302, 9660)])    # one per 20 mm cell
        self.assertEqual(edges[0][2], '20260102-100000-demo')


if __name__ == '__main__':
    unittest.main()
