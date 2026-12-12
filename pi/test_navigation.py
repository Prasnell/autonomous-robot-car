#!/usr/bin/env python3
"""Stage 7 offline unit and isolated fake ESP32/world tests. Run fake cases sequentially.

The graph is pi/fixtures/house_graph.json, a made-up house (pi/fixtures/make_house.py): living room, hallway,
kitchen, the island's door face with tag 13.

Fake: python3 pi/test_navigation.py fake <case|all> <folder>. EXIT_CASES island_exit, piano_exit (2026-12-07): set C
docked with the ToF at 119 and a box on the right; no Tier 0, the ToF never under the ESP32's t0 through the exit
pivot (exit_pivot_check)."""
import json
import math
import sys
import unittest
from pathlib import Path

from robot import navigation as n

FIXTURE = Path(__file__).parent / 'fixtures/house_graph.json'


class NavigationTests(unittest.TestCase):
    def setUp(self):
        self.g = json.loads(FIXTURE.read_text())
        self.home = (280, 0, 180)

    def test_fixture_choices(self):
        self.assertEqual(self.g['version'], 1)
        for name, ident in [('piano', 'lm01'), ('couch in the kitchen', 'lm20'),
                            ('couch in the living room', 'lm03'), ('island', 'lm15')]:
            self.assertEqual(n.choose(self.g, name, self.home)[0]['id'], ident)
        self.assertEqual(n.choose(self.g, 'couch', self.home)[0]['id'], 'lm03')
        self.assertEqual(n.choose(self.g, 'couch', (0, 9000, 0))[0]['id'], 'lm20')
        self.assertEqual(n.choose(self.g, 'lm15', self.home)[1], 'id')

    def test_exclusions_and_unknown(self):
        labels = [lm['label'] for lm in n.landmarks(self.g)]
        for name in ['ceiling fan', 'ceiling light', 'laptop', 'toy van', 'cabinet knob',
                     'light switch', 'wall charger', 'wi-fi repeater', 'ceramic pot', 'dish rack', 'door stop', 'spaceship']:
            self.assertNotIn(name, labels)
            with self.assertRaises(ValueError):
                n.choose(self.g, name, self.home)
        self.assertIn('coffee table', labels)

    def test_routes_on_recorded_trail(self):
        segments = [(a, b) for e in self.g['edges'] if e['kind'] == 'trail'
                    for a, b in zip([next(p['pose'][:2] for p in self.g['places'] if p['id']==e['from'])]
                                    + e['polyline'], e['polyline']
                                    + [next(p['pose'][:2] for p in self.g['places'] if p['id']==e['to'])])]
        for name in ['piano', 'couch in the kitchen', 'island']:
            lm, _ = n.choose(self.g, name, self.home)
            r = n.route(self.g, lm, self.home)
            self.assertGreater(r['length_mm'], 0)
            for p in r['points']:
                self.assertLess(min(math.dist(p, n.project(p, a, b)) for a,b in segments), .02)
            self.assertGreaterEqual(r['viewpoint']['landmark_distance_mm'], 999.9)
            self.assertAlmostEqual(sum(math.dist(a,b) for a,b in zip(r['points'],r['points'][1:])), r['length_mm'])

    def test_sideways_route_distance(self):
        """2026-11-23 (run 20261123-090000-demo): lost_route counts the distance to the side of the route; before
        its start and past its end only the distance across the line."""
        route = [(0, 0), (1000, 0)]
        self.assertAlmostEqual(n.sideways_dist((500, 300), route), 300)
        self.assertAlmostEqual(n.sideways_dist((-800, 100), route), 100)       # behind the start, near the line
        self.assertAlmostEqual(n.sideways_dist((2500, -200), route), 200)      # past the end, near the line
        self.assertAlmostEqual(n.polyline_dist((2500, -200), route), math.hypot(1500, 200))
        # a go_home from beside a pillar toward the trail start, 1258 mm out at the stop (lost_route at 1200 then);
        # 2000 now
        start, goal = (1400, 6000), (400, 6000)
        self.assertAlmostEqual(n.sideways_dist((800, 4742), [start, goal]), 1258, delta=2)
        self.assertLess(n.sideways_dist((800, 4742), [start, goal]), n.load()['lost_route_mm'])
        self.assertEqual(n.sideways_dist((3, 4), [(0, 0)]), 5)

    def test_viewpoint_passed(self):
        """2026-11-23 island: the recovery drive went by the viewpoint 103 mm to the side (arrival_mm 100)."""
        cfg = n.load()
        goal = (0, 0)
        self.assertTrue(n.passed((17, -102, -169), goal, cfg['viewpoint_pass_mm']))       # 103 mm, behind
        self.assertFalse(n.passed((207, -32, -169), goal, cfg['viewpoint_pass_mm']))      # ahead of the axle
        self.assertFalse(n.passed((-293, 0, 0), goal, cfg['viewpoint_pass_mm']))          # 293 mm: too far
        self.assertLessEqual(cfg['arrival_mm'], cfg['viewpoint_pass_mm'])

    def test_viewpoint_on_the_arrival_side(self):
        """The viewpoint is the first point at range the route reaches: on a trail round a landmark, the near
        crossing of the circle, never the far one (the 2026-11-23 island request)."""
        from robot.tags import CAMERA_AHEAD_MM
        # the fixture's island: the viewpoint is the first route point within the range
        lm, _ = n.choose(self.g, 'island', self.home)
        r = n.route(self.g, lm, self.home)
        radius = n.load()['viewpoint_mm'] + CAMERA_AHEAD_MM
        dense = n.densify(r['points'], 20)
        first = next(p for p in dense if math.dist(p, n.xy(lm)) <= radius + 1)
        self.assertLess(math.dist(first, r['points'][-1]), 25)
        # a trail that runs past the landmark and on round its far side: the near crossing wins
        g = {'places': [{'id': 'a', 'pose': [0, 0, 0]}, {'id': 'b', 'pose': [6000, 0, 0]},
                        {'id': 'c', 'pose': [6000, 2000, 0]}, {'id': 'd', 'pose': [0, 2000, 0]}],
             'edges': [{'kind': 'trail', 'from': 'a', 'to': 'b'}, {'kind': 'trail', 'from': 'b', 'to': 'c'},
                       {'kind': 'trail', 'from': 'c', 'to': 'd'}],
             'zones': [], 'landmarks': []}
        lm = {'id': 'x', 'label': 'island', 'x_mm': 3000, 'y_mm': 1000, 'low_confidence': False}
        for start, side in (((0, 0, 0), 0), ((0, 2000, 0), 2000)):
            v = n.route(g, lm, start)['viewpoint']
            self.assertEqual(round(v['y_mm']), side)
            self.assertLess(v['x_mm'], 3000)            # the crossing before the landmark, not past it

    def test_reviewed_graph_keeps_only_kept_landmarks(self):
        """pi/tools/landmark_review.py: a reviewed graph navigates to kept (or renamed) landmarks only."""
        g = json.loads(json.dumps(self.g))
        ids = [lm['id'] for lm in n.landmarks(g)]
        self.assertIn('lm15', ids)
        g['review'] = {'file': 'x'}
        for lm in g['landmarks']:
            lm['review'] = 'keep' if lm['id'] == 'lm15' else 'exclude'
        self.assertEqual([lm['id'] for lm in n.landmarks(g)], ['lm15'])
        with self.assertRaises(ValueError):
            n.choose(g, 'piano', self.home)

    def test_viewpoint_is_lens_range(self):
        from robot.tags import CAMERA_AHEAD_MM
        for name, beyond in [('island', False), ('couch in the living room', False), ('piano', True)]:
            lm, _ = n.choose(self.g, name, self.home)
            v = n.route(self.g, lm, self.home, 1000)['viewpoint']
            self.assertEqual(v['reference'], 'rear_axle')
            self.assertAlmostEqual(v['axle_distance_mm'] - v['landmark_distance_mm'], CAMERA_AHEAD_MM)
            self.assertEqual(v['requested_distance_mm'], 1000)
            self.assertIs(v['beyond_requested'], beyond)
            if not beyond:
                self.assertAlmostEqual(v['landmark_distance_mm'], 1000, delta=0.5)

    def test_low_confidence_and_disconnected(self):
        lm = next(l for l in n.landmarks(self.g) if l['low_confidence'])
        r = n.route(self.g, lm, self.home)
        self.assertEqual(r['viewpoint']['method'], 'zone_place')
        zone = next(z for z in self.g['zones'] if z['id']==lm['zone'])
        self.assertIn(list(r['points'][-1]), [p['pose'][:2] for p in self.g['places'] if p['id'] in zone['places']])
        lm, _ = n.choose(self.g, 'island', self.home)
        # the two trails between the hallway and the kitchen cut
        self.g['edges'] = [e for e in self.g['edges'] if not(e['kind']=='trail' and e['from'] in ('p09', 'p16'))]
        with self.assertRaisesRegex(ValueError, 'disconnected'):
            n.route(self.g, lm, self.home)

    def test_range_and_speed(self):
        lm, _ = n.choose(self.g, 'island', self.home)
        for d in [1000, 1400]:
            r = n.route(self.g, lm, self.home, d)
            self.assertAlmostEqual(r['viewpoint']['landmark_distance_mm'], d)
        for d in [False, 0, -1, float('nan')]:
            with self.assertRaises(ValueError): n.route(self.g, lm, self.home, d)
        self.assertEqual(n.speed(self.g, (280,0,0), (1200,0), n.load(), 420), 420)
        self.assertEqual(n.speed(self.g, (5000,9500,0), (4800,9700), n.load(), 420), 275)

    def test_low_confidence_needs_accepted_zone(self):
        self.g['landmarks'].append(dict(id='uncertain', label='test chair', x_mm=1200, y_mm=200,
                                       conf=.2, low_confidence=False, kind='fixed'))
        self.assertNotIn('uncertain', [lm['id'] for lm in n.landmarks(self.g)])
        self.g['edges'].append(dict(kind='contains', **{'from':'z1', 'to':'uncertain'}))
        self.assertIn('uncertain', [lm['id'] for lm in n.landmarks(self.g)])

    def test_short_leg_front_reference(self):
        from robot.pathfollow import FollowPath
        for gap in [101, 120, 149, 151, 500]:
            goal = (1000+gap, 0)
            waypoint = n.front_waypoint((1000,0,0), goal)
            ctl = FollowPath([waypoint], (1000,0,0), 0)
            self.assertLess(abs(waypoint[0]-205-goal[0]), 100)
            self.assertLessEqual(ctl.info['length_mm'], 6000)

    def test_mcp_viewpoint_forwarding(self):
        try:
            import mcp_server
        except ImportError:
            self.skipTest('MCP package unavailable; run with the robot venv')
        import asyncio
        from unittest.mock import AsyncMock, patch
        forward = AsyncMock(return_value={'ok': True})
        with patch.object(mcp_server, 'goal', forward):
            asyncio.run(mcp_server.go_to_landmark('island', viewpoint_mm=1400))
        self.assertEqual(forward.call_args.kwargs['viewpoint_mm'], 1400)
        self.assertEqual(forward.call_args.kwargs['landmark_id'], 'island')

    def test_landmarks_fit_control_reply(self):
        from robot.control import LINE_MAX
        public = [n.public(lm) for lm in n.landmarks(self.g)]
        self.assertLess(len(json.dumps({'ok':True, 'result':public}).encode()), LINE_MAX)
        self.assertEqual(sum(lm['label']=='couch' for lm in public), 2)
        self.assertTrue(all('zone_name' in lm and 'conf' in lm for lm in public))

    def test_recovery_point_goal_has_no_tag_wait(self):
        from robot import gohome
        cfg = gohome.load()
        # At this distance a normal go_home waits for the tag. Point navigation continues to its own arrival test.
        normal = gohome.GoHome(cfg)
        point = gohome.GoHome(cfg, point_goal=True)
        d = normal.step(0, (0,0,0), tag=(400,0), standing=True)
        self.assertEqual(d.kind, 'wait')
        d = point.step(0, (0,0,0), tag=(400,0), standing=True)
        self.assertEqual(d.kind, 'vel')
        self.assertGreater(d.vl, 0)

    def test_point_goal_gap_is_rear_axle(self):
        from robot import gohome
        ctl = gohome.GoHome(gohome.load(), point_goal=True)
        d = ctl.step(0, (0, 0, 0), tag=(1000, 0), standing=True)
        self.assertEqual(d.log['gap'], 1000)     # the rear axle's distance, not the front tyres' (795)
        ctl.goal_slow = True
        d = ctl.step(0.1, (0, 0, 0), tag=(200, 0), standing=False)
        self.assertEqual(ctl.goal_free, 200)

    def test_corridor_side_kept_and_view(self):
        from robot import gohome
        ctl = gohome.GoHome(gohome.load(), point_goal=True)
        ctl.corridor = ((0, 0), (4000, 0), 600)
        pose = (1000, 500, 0)                   # 500 mm left of the line, facing along it
        self.assertFalse(ctl.off_corridor(pose, 0, 900))       # stays 500 out: inside
        self.assertFalse(ctl.off_corridor(pose, -20, 900))     # back toward the line
        self.assertFalse(ctl.off_corridor(pose, 15, 900))      # out, left, in view, no side kept yet: allowed
        ctl.commit = {'id': 3, 'side': 'right'}
        self.assertTrue(ctl.off_corridor(pose, 15, 900))       # out on the left while keeping right: refused
        ctl.commit = {'id': 3, 'side': 'left'}
        self.assertFalse(ctl.off_corridor(pose, 15, 900))      # out on the side kept, in the ToF's view
        self.assertTrue(ctl.off_corridor(pose, 40, 900))       # out beyond the ToF's view: never
        ctl.corridor = None
        self.assertFalse(ctl.off_corridor(pose, 40, 900))

    def test_plan_direct_inside_a_zone(self):
        from robot.tags import CAMERA_AHEAD_MM
        cfg = n.load()
        for name in ('piano', 'coffee table', 'couch in the living room'):
            lm, _ = n.choose(self.g, name, self.home, cfg)
            p = n.plan(self.g, lm, self.home, None, cfg)
            self.assertEqual([st['kind'] for st in p['stages']], ['direct'], name)
            st = p['stages'][0]
            self.assertTrue(st['final'])
            self.assertAlmostEqual(math.dist(st['goal'], n.xy(lm)), cfg['viewpoint_mm'] + CAMERA_AHEAD_MM, places=3)
            self.assertIsNone(n.direct_blocker(n.obstacle_landmarks(self.g, cfg), self.home, st['goal'], lm['id']))
            self.assertLess(p['length_mm'], 4000)
            self.assertIsNone(p['trail_route_mm'])
        # the armchair sits on the straight line to the living room couch: the viewpoint turns round the couch
        lm, _ = n.choose(self.g, 'couch in the living room', self.home, cfg)
        self.assertTrue(n.plan(self.g, lm, self.home, None, cfg)['viewpoint']['method'].startswith('direct_turned'))
        # a graph without zones (before labeling): the recorded trail alone
        g = json.loads(json.dumps(self.g))
        g['zones'] = []
        lm0, _ = n.choose(g, 'piano', self.home, cfg)
        self.assertEqual([st['kind'] for st in n.plan(g, lm0, self.home, None, cfg)['stages']], ['trail'])
        # direct: false is the recorded trail alone
        lm, _ = n.choose(self.g, 'piano', self.home, cfg)
        off = n.plan(self.g, lm, self.home, None, dict(cfg, direct=False))
        self.assertEqual([st['kind'] for st in off['stages']], ['trail'])
        r = n.route(self.g, lm, self.home, None, cfg)
        self.assertAlmostEqual(off['length_mm'], r['length_mm'] + r['join_mm'], places=3)

    def test_plan_trail_only_between_zones(self):
        cfg = n.load()
        names = {z['id']: z['name'] for z in self.g['zones']}
        for name in ('couch in the kitchen', 'island'):
            lm, _ = n.choose(self.g, name, self.home, cfg)
            p = n.plan(self.g, lm, self.home, None, cfg)
            kinds = [st['kind'] for st in p['stages']]
            self.assertEqual(kinds[0], 'direct')                     # out of the living room straight
            self.assertIn('trail', kinds)
            self.assertLess(p['length_mm'], p['trail_route_mm'] - 2000)
            # trail only near a zone change or in the hallway; every direct line clear of the map's landmarks
            for st in p['stages']:
                if st['kind'] == 'trail':
                    for q in st['points']:
                        zs = {names[z] for z in n.zones_at(self.g, q)}
                        if 'hallway' in zs:
                            continue
                        near = [r for r in st['points'] if n.zones_at(self.g, r) != n.zones_at(self.g, q)]
                        self.assertTrue(near and min(math.dist(q, r) for r in near) <= cfg['doorway_trail_mm'] + 150,
                                        (name, q))
                else:
                    self.assertIsNone(n.direct_blocker(n.obstacle_landmarks(self.g, cfg), st['from'], st['goal'],
                                                       lm['id']))
        # the hallway is driven on the trail end to end
        lm, _ = n.choose(self.g, 'island', self.home, cfg)
        hall = [q for st in n.plan(self.g, lm, self.home, None, cfg)['stages'] if st['kind'] == 'direct'
                for q in (st['from'], st['goal']) if 'z2' in n.zones_at(self.g, q)]
        self.assertEqual(hall, [])

    def test_plan_home(self):
        from robot.tags import CAMERA_AHEAD_MM
        cfg = n.load()
        home = n.home_target(self.g)
        r = cfg['home_viewpoint_mm'] + CAMERA_AHEAD_MM
        # from the coffee table's viewpoint (in the living room, too far round tag 10): straight to tag 10's normal
        lm, _ = n.choose(self.g, 'coffee table', self.home, cfg)
        v = n.plan(self.g, lm, self.home, None, cfg)['viewpoint']
        self.assertFalse(n.home_direct(self.g, (v['x_mm'], v['y_mm'], 0), cfg))
        back = n.plan(self.g, home, (v['x_mm'], v['y_mm'], 0), cfg['home_viewpoint_mm'], cfg, home=True)
        self.assertEqual([st['kind'] for st in back['stages']], ['direct'])
        self.assertAlmostEqual(back['stages'][0]['goal'][0], r, places=3)
        self.assertAlmostEqual(back['stages'][0]['goal'][1], 0, places=3)
        self.assertEqual(back['viewpoint']['method'], 'home_normal')
        # from the island: ends with a direct drive in the living room to the same point
        lm, _ = n.choose(self.g, 'island', self.home, cfg)
        v = n.plan(self.g, lm, self.home, None, cfg)['viewpoint']
        back = n.plan(self.g, home, (v['x_mm'], v['y_mm'], 0), cfg['home_viewpoint_mm'], cfg, home=True)
        self.assertEqual(back['stages'][-1]['kind'], 'direct')
        self.assertAlmostEqual(math.dist(back['stages'][-1]['goal'], (r, 0)), 0, places=3)
        self.assertLess(back['length_mm'], back['trail_route_mm'] - 1500)

    def test_geometry_helpers(self):
        self.assertAlmostEqual(n.lateral((1, 2), (0, 0), (5, 0)), 2)
        self.assertAlmostEqual(n.lateral((1, -2), (0, 0), (5, 0)), -2)
        self.assertAlmostEqual(n.polyline_dist((5, 3), [(0, 0), (10, 0), (10, 10)]), 3)
        self.assertAlmostEqual(n.polyline_dist((3, 4), [(0, 0)]), 5)
        pts = n.densify([(0, 0), (250, 0)], 100)
        self.assertEqual(len(pts), 4)
        self.assertEqual(pts[-1], (250, 0))

    def test_pihealth_parse(self):
        from robot import pihealth
        from unittest import mock
        def fake(args, timeout=2.0):
            return {'get_throttled': 'throttled=0x50005', 'pmic_read_adc': 'EXT5V_V volt(24)=4.81230000V'}.get(args[1], '')
        with mock.patch.object(pihealth, '_run', fake):
            h = pihealth.read_once()
        self.assertEqual(h['throttled'], '0x50005')
        self.assertIn('undervoltage', h['throttle_flags'])
        self.assertIn('undervoltage_since_boot', h['throttle_flags'])
        self.assertIn('throttled', h['throttle_flags'])
        self.assertEqual(h['ext5v_v'], 4.812)
        seen = []
        poller = pihealth.Poller(on_change=lambda o, nw: seen.append(nw['throttle_flags']), poll_s=0.01,
                                 reader=iter([{'throttle_flags': []}, {'throttle_flags': ['undervoltage']}]
                                             + [{'throttle_flags': ['undervoltage']}]*1000).__next__)
        import time
        time.sleep(0.2)
        poller.close()
        self.assertEqual(seen[0], ['undervoltage'])

    def test_side_joins_shorten_living_room(self):
        cfg = n.load()
        off = dict(cfg, side_join_mm=0)
        for name, before, after in [('piano', 11000, 8000), ('couch in the kitchen', 22500, 19000)]:
            lm, _ = n.choose(self.g, name, self.home, cfg)
            self.assertGreater(n.route(self.g, lm, self.home, None, off)['length_mm'], before)
            r = n.route(self.g, lm, self.home, None, cfg)
            self.assertLess(r['length_mm'], after)
            self.assertTrue(r['side_joins'])
            self.assertTrue(all(j['mm'] <= cfg['side_join_mm'] for j in r['side_joins']))
            # no longer out along the spur to p03 (2600, -2500) and back
            self.assertGreater(min(p[1] for p in r['points']), -2000)

    def test_side_join_guards(self):
        cfg = n.load()
        lm, _ = n.choose(self.g, 'piano', self.home, cfg)
        hop = n.route(self.g, lm, self.home, None, cfg)['side_joins'][0]
        mid = [(a+b)/2 for a, b in zip(hop['from'], hop['to'])]
        # a high-confidence landmark in the hop's corridor: that hop is not taken
        g = json.loads(json.dumps(self.g))
        g['landmarks'].append(dict(id='blk', label='box', x_mm=mid[0], y_mm=mid[1], conf=.9, kind='fixed'))
        r = n.route(g, lm, self.home, None, cfg)
        self.assertNotIn(hop, r['side_joins'])
        # trails in no common zone (a wall between rooms): no hop between them (p19-p20 runs beside p04-p05)
        def segments(g):
            places = {p['id']: tuple(p['pose'][:2]) for p in g['places']}
            segs, se = [], []
            for e in g['edges']:
                if e['kind'] == 'trail':
                    poly = [places[e['from']], *map(tuple, e['polyline']), places[e['to']]]
                    for a, b in zip(poly, poly[1:]):
                        if a != b:
                            segs.append((a, b)); se.append((e['from'], e['to']))
            return segs, se
        def pairs(g):
            segs, se = segments(g)
            owner = {}
            for i, s_ in enumerate(segs):
                for p in s_:
                    owner.setdefault(p, i)
            return {frozenset((se[owner[u]], se[j])) for u, q, j in n.side_joins(g, segs, se, cfg)}
        pair = frozenset((('p04', 'p05'), ('p19', 'p20')))
        self.assertIn(pair, pairs(self.g))
        g = json.loads(json.dumps(self.g))
        for z in g['zones']:
            z['places'] = [p for p in z['places'] if p not in ('p19', 'p20')]
        g['zones'].append({'id': 'zx', 'name': 'other', 'places': ['p19', 'p20']})
        self.assertNotIn(pair, pairs(g))
        # a bend's own corner is never cut: every hop saves at least side_join_saving_mm
        segs, se = segments(self.g)
        for u, q, j in n.side_joins(self.g, segs, se, cfg):
            self.assertNotIn(u, segs[j])
            self.assertLessEqual(math.dist(u, q), cfg['side_join_mm'])

    def test_home_trail_target(self):
        cfg = n.load()
        home = n.home_target(self.g)
        self.assertEqual((home['x_mm'], home['y_mm']), (0, 0))
        self.assertEqual(n.zones_at(self.g, (280, 0)), {'z1'})
        for name, other in [('piano', False), ('couch in the living room', False), ('coffee table', True),
                            ('couch in the kitchen', True), ('island', True)]:
            lm, _ = n.choose(self.g, name, self.home, cfg)
            v = n.route(self.g, lm, self.home, None, cfg)['viewpoint']
            self.assertEqual(not n.home_direct(self.g, (v['x_mm'], v['y_mm'], 0), cfg), other)
            if other:
                back = n.route(self.g, home, (v['x_mm'], v['y_mm'], 0), cfg['home_viewpoint_mm'], cfg)
                self.assertGreaterEqual(back['viewpoint']['landmark_distance_mm'], cfg['home_viewpoint_mm']-0.5)
                self.assertLess(math.hypot(back['viewpoint']['x_mm'], back['viewpoint']['y_mm']), 1500)

    def test_config_checks(self):
        import tempfile
        from unittest.mock import patch
        text = n.CONFIG.read_text()
        for old, new in [('pivot_preset: creep', 'pivot_preset: med'), ('side_join_mm: 400', 'side_join_mm: -1'),
                         ('home_trail: true', 'home_trail: 1')]:
            self.assertIn(old, text)
            with tempfile.NamedTemporaryFile('w', suffix='.yaml') as f:
                f.write(text.replace(old, new)); f.flush()
                with patch.object(n, 'CONFIG', Path(f.name)), self.assertRaises(ValueError):
                    n.load()
        from robot import gohome
        self.assertEqual(gohome.load()['spin_preset'], 'creep')
        self.assertEqual(n.load()['pivot_preset'], 'creep')

    def test_checker_drift_from_logs(self):
        import tempfile
        from tools.check_s7_navigation import trips, drift_report
        with tempfile.TemporaryDirectory() as d:
            d = Path(d)
            (d / 'robotd.log').write_text('\n'.join([
                '1000 behavior_start name=go_to_landmark landmark=lm01 picked_by=name',
                '1500 tag_seen tag=0 dist=900 mode=held why=held_path applied=0',
                '20000 behavior_end name=go_to_landmark result=arrived landmark=lm01',
                '20100 behavior_start name=go_home mode=continuous tag=10',
                '25000 tag_seen tag=0 dist=1500 mode=moving why=blended applied=1 off=30,-10,1.0 dx=20 dy=-5 dh=0.5',
                '30000 tag_hold_end mode=release why=after_path applied=1 off=10,0,0.2 dx=10 dy=0 dh=0.2 n=4',
                '40000 behavior_end name=go_home result=done gap_mm=70',
                '41000 tag_seen tag=0 dist=300 mode=stationary why=stationary_wait applied=0 spread=2.0 heading=too_few '
                'est=1,2,3 off=5,5,0.0',
                '43000 tag_seen tag=0 dist=300 mode=stationary why=stationary applied=1 spread=0.4 est=1,2,3 '
                'off=6,-2,0.3 dx=6 dy=-2 dh=0.3 n=9',
                '50000 behavior_start name=go_to_landmark landmark=lm05 picked_by=name',
                '60000 behavior_end name=go_to_landmark result=stopped landmark=lm05']) + '\n')
            # 4 m straight on the encoders (2.062 ticks/mm), then a pivot that adds nothing
            ticks = [0, 4124, 8248]
            (d / 'bridge.log').write_text(''.join(
                f'{t} RX ST ms={t} mode=REMOTE x=0 y=0 h=0 el={e} er={r} tpm=2.062\n'
                for t, e, r in [(1000, 0, 0), (10000, 4124, 4124), (20000, 8248, 8248), (30000, 8000, 8496)]))
            got = trips(d)
            self.assertEqual(len(got), 1)                       # the stopped trip has no go_home
            t = got[0]
            self.assertEqual(t['fix'], 'settled')
            self.assertTrue(t['heading_trusted'])
            self.assertAlmostEqual(t['metres'], 4.0, delta=0.01)
            self.assertEqual((t['dx'], t['dy']), (-36, 7))      # -(20+10+6), -(-5+0-2)
            self.assertAlmostEqual(t['dh'], -1.0)
            base = {'id': 'b', 'metres': 65.1, 'mm': 1216, 'deg': -5.6}
            rep = drift_report(got, base)
            self.assertEqual([lvl for lvl, _ in rep], ['INFO', 'WARN', 'WARN'])   # 9.2 mm/m fine, 0.25 deg/m worse
            self.assertTrue(all(lvl != 'FAIL' for lvl, _ in rep))

    def test_held_sightings_skip_turns(self):
        from robot.posefilter import TagPoseFilter, Sighting, TURN_RATE_MAX_DEG_S
        f = TagPoseFilter()
        f.heading_anchored = True
        f.hold()
        s = Sighting(0, 0, (0.0, 0.0), 1000, 0.0, (1000, 0, 180), 162.6)
        self.assertEqual(f.sighting(s, (1000, 0, 180), False, TURN_RATE_MAX_DEG_S + 5).why, 'held_turning')
        self.assertEqual(len(f.held), 0)
        self.assertEqual(f.sighting(s, (1000, 0, 180), False, 0.5).why, 'held_path')
        self.assertEqual(len(f.held), 1)

    def test_floor_checker(self):
        from tools.check_s7_navigation import check
        import yaml
        cfg = yaml.safe_load((FIXTURE.parent.parent/'config/exit_criteria.yaml').read_text())['s7_navigation']
        self.assertFalse(all(ok for _, ok in check({}, cfg)))
        data = {'runs': [], 'refusals': [{'error': e, 'moved': False} for e in cfg['required_refusals']]}
        for target in cfg['required_targets']:
            for _ in range(cfg['repeats']):
                data['runs'].append(dict(target=target, arrived=True, stopped=True, tyre_gap_mm=900,
                    planned_tyre_gap_mm=965, middle_third=True, bearing_error_deg=2, elapsed_s=30, tier0=0,
                    max_speed_mm_s=420))
        data['runs'].append({**data['runs'][0], 'blocked': True, 'recovered': True})
        self.assertTrue(all(ok for _, ok in check(data, cfg)))
        data['runs'][0]['bearing_error_deg'] = cfg['bearing_error_max_deg']+1
        self.assertFalse(all(ok for _, ok in check(data, cfg)))
        data['runs'][0]['bearing_error_deg'] = 2
        data['runs'][0]['middle_third'] = False
        self.assertFalse(all(ok for _, ok in check(data, cfg)))
        data['runs'][0].update(middle_third=True, tyre_gap_mm=965+cfg['tyre_gap_error_max_mm']+1)
        self.assertFalse(all(ok for _, ok in check(data, cfg)))
        data['runs'][0].update(tyre_gap_mm=900, middle_third='yes')     # a bool, not text
        self.assertFalse(all(ok for _, ok in check(data, cfg)))
        data['runs'][0]['middle_third'] = True
        self.assertTrue(all(ok for _, ok in check(data, cfg)))
        # frame check only (2026-11-19): rows without a tape pass; a go_home that did not dock fails its row
        for row in data['runs']:
            row.pop('tyre_gap_mm')
            row['home_arrived'] = True
        self.assertTrue(all(ok for _, ok in check(data, cfg)))
        data['runs'][1]['home_arrived'] = False
        self.assertFalse(all(ok for _, ok in check(data, cfg)))



TRIPS = ('piano', 'coffee', 'living', 'couch', 'island')
CASES = (*TRIPS, 'blocked', 'unknown', 'teleop', 'stop', 'slip')
SLIP = float(__import__('os').environ.get('S7_SLIP', 0.4))   # slip case: share of a pivot the body does not turn
EXIT_CASES = ('island_exit', 'piano_exit')     # set C, docked at the ToF's 119, a box on the right (2026-12-07)
EXIT_TOF_MM = 119                               # the ToF's nearest zone docked at home in that run
EXIT_SIDE_MM = 232                              # the side column's reading that stopped the run's exit pivot
EXIT_SIDE_PROTRUDE_MM, EXIT_SIDE_Y_MM = 50, 100  # that box: out from the wall, its near edge right of the centre line
HOME_CASES = ('bend', 'chair', 'pillar')


def pivot_override(preset, folder):
    """Every navigation and go_home pivot at preset (S7_PIVOTS=slow: the time cost of creep). Patches this process's
    config paths (robotd runs in a thread here); returns an undo."""
    from robot import gohome
    folder.mkdir(parents=True, exist_ok=True)
    nav, gh = folder / 'navigation.yaml', folder / 'go_home.yaml'
    nav.write_text(n.CONFIG.read_text().replace('pivot_preset: creep', f'pivot_preset: {preset}'))
    gh.write_text(gohome.CONFIG.read_text().replace('spin_preset: creep', f'spin_preset: {preset}'))
    old = n.CONFIG, gohome.load.__defaults__
    n.CONFIG, gohome.load.__defaults__ = nav, (gh,)
    def undo():
        n.CONFIG, gohome.load.__defaults__ = old
    return undo


def turns(bridge, t0=0, t1=float('inf')):
    """(TURN commands, their degrees) sent between Pi ms t0 and t1."""
    got = [int(ln.split(' TURN ')[1].split()[0]) for ln in bridge.splitlines()
           if ' TX ' in ln and ' TURN ' in ln and t0 <= int(ln.split()[0]) <= t1]
    return len(got), sum(map(abs, got))


def exit_pivot_check(bridge, t0, t1):
    """The dock exit (EXIT_CASES): no EVT TIER0 anywhere in the trip, and through the first TURN every TOF line's nearest
    zone (min of l, c, r: all 8 columns) stays at or above every ST t0= the ESP32 reported in that TURN (the fake's
    start overshoot raises it to about 240 at creep; before 2026-12-07 the Pi backed up for 222 and the fake's ToF
    went to 219 mid-pivot: a near miss here, a Tier 0 on the floor). Returns (min ToF, max t0)."""
    lines = [ln for ln in bridge.splitlines() if t0 <= int(ln.split()[0]) <= t1]
    tier0 = [ln for ln in lines if ' EVT ' in ln and ' TIER0 ' in ln]
    assert not tier0, tier0
    seq = next(ln.split()[2] for ln in lines if ' TX ' in ln and ' TURN ' in ln)
    start = next(i for i, ln in enumerate(lines) if ' TX ' in ln and f' {seq} TURN ' in ln)
    end = next(i for i, ln in enumerate(lines) if i > start and ' EVT ' in ln and f' EVT {seq} ' in ln)
    tofs = [min(int(ln.split(k + '=')[1].split()[0]) for k in ('l', 'c', 'r'))
            for ln in lines[start:end] if ' RX TOF ' in ln]
    t0s = [int(ln.split(' t0=')[1].split()[0]) for ln in lines[start:end] if ' RX ST ' in ln and f' cmd={seq} ' in ln]
    print('exit pivot', lines[start].split(' TX ')[1], 'min ToF', min(tofs), 'max t0', max(t0s or [0]), flush=True)
    assert min(tofs) >= max(t0s or [0]), (min(tofs), t0s)
    return min(tofs), max(t0s or [0])


TAG13 = (3300, 10100, 0.0)      # tag 13 on the fixture island's door face (the tag_set pose)


def island_scene():
    """The island as a box (its door face 1400 mm wide, 1800 deep, tag 13 on it 400 mm from the face's right end)
    and tag 13's sim pose, raised 280 mm. The face point F (the door midline, navigation.yaml landmark_faces) is about
    the face's middle."""
    from sim.sim_world import Box
    h = math.radians(TAG13[2])
    nx, ny = math.cos(h), math.sin(h)
    rx, ry = -ny, nx                    # along the face, right of someone facing the tag
    mid = TAG13[0] + (400 - 700) * rx, TAG13[1] + (400 - 700) * ry
    box = Box(mid[0] - 900 * nx, mid[1] - 900 * ny, width=1400, depth=1800, height=900, heading=TAG13[2],
              name='island', color=(170, 140, 100))
    return box, (*TAG13, 280.0)


def face_truth(truth):
    """(front-tyre gap to the island's face, lateral offset of the rear axle from F: + right seen facing the face,
    heading off square) from the sim's true pose."""
    from robot.wheels import front_mm
    f = n.face_points(TAG13, -270, 200, 1000)
    h = math.radians(TAG13[2])
    dx, dy = truth[0] - f['F'][0], truth[1] - f['F'][1]
    along, across = dx * math.cos(h) + dy * math.sin(h), -dx * math.sin(h) + dy * math.cos(h)
    th = math.radians(truth[2] - TAG13[2])
    return along + front_mm() * math.cos(th), across, (180 - (truth[2] - TAG13[2]) + 180) % 360 - 180


def blocked_line(graph):
    """The blocked case's straight line: the dock to the piano's planned viewpoint."""
    from sim.sim_car import BASEBOARD_DEPTH_MM
    start = (75 + BASEBOARD_DEPTH_MM + 205, 0, 180)
    lm, _ = n.choose(graph, 'piano', start)
    v = n.plan(graph, lm, start)['viewpoint']
    return start[:2], (v['x_mm'], v['y_mm'])


def fake(case, output):
    """One case from home, docked at the home box with the camera on (the floor's start after a go_home). A trip case
    (TRIPS) then runs go_home and reports the drift at tag 10 as check_s7_navigation.py does."""
    import os
    import time
    from test_go_to_tag import Rig, front_gap
    from sim.sim_world import WorldScene, Box
    from sim.sim_car import home_scene
    from tools import check_s7_navigation as checker
    output.mkdir(parents=True, exist_ok=True)
    exit_case = case in EXIT_CASES
    if exit_case:
        case = case[:-len('_exit')]
    graph = json.loads(FIXTURE.read_text())
    names = {'piano': 'piano', 'coffee': 'coffee table', 'living': 'couch in the living room',
             'couch': 'couch in the kitchen', 'island': 'island',
             'blocked': 'piano', 'unknown': 'spaceship', 'teleop': 'piano', 'stop': 'piano', 'slip': 'piano'}
    pivots = os.environ.get('S7_PIVOTS', 'creep')
    undo = pivot_override(pivots, output / 'config')
    hb, home_pose = home_scene(tag_height=280.0, wall=True)
    tags_yaml = output / 'tags.yaml'
    tags_yaml.write_text((Path(__file__).parent / 'config/tags.yaml').read_text().replace('in_use: full', 'in_use: test'))
    boxes = list(hb)
    sim_tags = {10: home_pose}
    if case == 'island':
        # 2026-12-07: the island ends at its door face (tag 13), not beside the side panel
        island, tag13 = island_scene()
        boxes.append(island)
        sim_tags[13] = tag13
    if case == 'blocked':
        # A same-zone direct drive with a light tissue box in the way: on the straight line from the dock to the
        # piano's viewpoint, with room to pass on either side.
        a, b = blocked_line(graph)
        mid = (a[0] + (b[0] - a[0]) * 0.5, a[1] + (b[1] - a[1]) * 0.5)
        across = math.degrees(math.atan2(b[1] - a[1], b[0] - a[0])) + 90
        boxes.append(Box(mid[0], mid[1], width=230, depth=120, height=110, heading=across, name='s7block'))
    # Docked: front tyres HOME_STANDOFF_MM from the wall under tag 10 (plus any baseboard), facing it. All transport is an isolated PTY
    # and a temporary control socket.
    # S7_START_GAP: another front-tyre gap (the slow-against-creep timing runs start where neither needs a back-up)
    from sim.sim_car import BASEBOARD_DEPTH_MM
    start = (int(os.environ.get('S7_START_GAP', 75)) + BASEBOARD_DEPTH_MM + 205, 0, 180)
    fake_kw = None
    if exit_case:
        # 2026-12-07 (run 20261207-090000-demo): set C docked with the ToF at 119, the exit pivot fired Tier 0 at t0=237
        # on a side column at 232. Here: set C, the ToF EXIT_TOF_MM from the wall, and a box against the wall on the
        # right that the right columns read at about EXIT_SIDE_MM once the car has backed up (docked it is out of view)
        from test_go_to_tag import SET_C
        from robot.gohome import TOF_AHEAD_MM
        fake_kw = SET_C
        start = (EXIT_TOF_MM + BASEBOARD_DEPTH_MM + TOF_AHEAD_MM, 0, 180)
        boxes.append(Box(BASEBOARD_DEPTH_MM + EXIT_SIDE_PROTRUDE_MM / 2, EXIT_SIDE_Y_MM + 100, width=200,
                         depth=EXIT_SIDE_PROTRUDE_MM, height=300, name='exit_side'))
    # slip (2026-12-08): the body turns less than the wheels say, so gyro TURNs end on the
    # ESP32's wheel travel cap (EVT TIMEOUT); the trip carries on from the gyro angle instead of ending esp32_timeout
    rig = Rig(str(output), start, tags=sim_tags, tags_yaml=tags_yaml, boxes=boxes,
              scene=WorldScene(turn=(1.0, 0.15), slip=SLIP if case == 'slip' else 0.0), boot_pose=start,
              args=('--max-speed', '420'), fake_kw=fake_kw)
    rig.c.timeout_s = 900
    try:
        (rig.state / 'house_graph.json').write_text(json.dumps(graph))
        rig.anchor()
        if case == 'island':
            r = rig.call('tag_set', tag_id=13, x_mm=TAG13[0], y_mm=TAG13[1], heading_deg=TAG13[2])
            assert r.get('ok'), r
        if case == 'teleop':
            assert rig.call('teleop_start', owner='s7test')['ok']
        stopper = None
        if case == 'stop':
            import threading
            from robot.control import Client, SOCKET_NAME
            stopper = threading.Timer(2, lambda: Client(rig.state / SOCKET_NAME).call('stop', why='s7test'))
            stopper.start()
        t0 = time.monotonic()
        pi0 = rig.d.clock.ms()
        result = rig.call('go_to_landmark', landmark_id=names[case])
        nav_s, pi1 = time.monotonic()-t0, rig.d.clock.ms()
        truth = rig.world.truth.pose
        bridge = rig.log('bridge.log')
        if exit_case:
            exit_pivot_check(bridge, pi0, pi1)
        wheels = [list(map(int,ln.split(' VEL ')[1].split()[:2]))
                  for ln in bridge.splitlines() if ' TX ' in ln and ' VEL ' in ln]
        assert all(max(map(abs,v)) <= 420 for v in wheels), 'wire speed cap exceeded'
        res = result.get('result', {})
        out = {'case': case, 'pivots_preset': pivots, 'response': result, 'truth': truth, 'wall_s': nav_s,
               'nav_turns': turns(bridge, pi0, pi1)}
        print(case, result.get('error') or res.get('why'), 'elapsed_ms', res.get('elapsed_ms'),
              'bearing_error_deg', res.get('bearing_error_deg'), 'route_mm', res.get('route_mm'),
              'pivots', res.get('pivots'), 'pivot_deg', res.get('pivot_deg'), 'turns', out['nav_turns'], flush=True)
        if case == 'stop':
            assert result.get('ok') and res.get('why') == 'stopped' and res.get('stopped_by') == 's7test', result
            lines = rig.log('bridge.log').splitlines()
            last_stop = min(i for i,ln in enumerate(lines) if ' TX ' in ln and ' STOP' in ln)
            assert not any(' TX ' in ln and ' VEL ' in ln for ln in lines[last_stop+1:])
        elif case in ('unknown','teleop'):
            assert result.get('error') == ('unknown_landmark' if case=='unknown' else 'teleop_active'), result
            bridge = rig.log('bridge.log')
            assert not any(' TX ' in ln and any(' '+op+' ' in ln for op in ('VEL','TURN','DRIVE'))
                           for ln in bridge.splitlines())
        elif case == 'island':
            # the face final: square to the doors, the front tyres gap_mm from them, on the door midline
            assert result.get('ok') and res['arrived'], result
            face = res['face']
            gap, lateral, square = face_truth(truth)
            out['face_truth'] = {'gap_mm': gap, 'lateral_mm': lateral, 'square_deg': square}
            print('island face', json.dumps(face), 'truth gap', round(gap), 'lateral', round(lateral),
                  'square', round(square, 1), flush=True)
            assert face['tag'] == 13 and res['viewpoint']['method'] == 'face', res['viewpoint']
            assert abs(gap - 200) <= 30, gap
            assert abs(lateral) <= 50, lateral
            assert abs(square) <= 6, square
            assert face['gap_mm'] is not None and abs(face['gap_mm'] - gap) <= 30, (face['gap_mm'], gap)
            assert face['lateral_mm'] is not None and face['tag_lost_at_mm'] is not None, face
            assert res['planned_tyre_gap_mm'] == 200
            assert res['tier0'] == 0, res['tier0']
            if 'S7_START_GAP' not in os.environ and not exit_case:
                assert res['face_backups'] == 1, 'docked at home: one back-up before the first pivot'
        else:
            assert result.get('ok') and result['result']['arrived'], result
            v = res['viewpoint']
            assert math.dist(truth[:2], (v['x_mm'],v['y_mm'])) < 300, truth
            lm = res['landmark']
            error = (math.degrees(math.atan2(lm['y_mm']-truth[1],lm['x_mm']-truth[0]))-truth[2]+180)%360-180
            assert abs(error) <= 8, error
            from robot.wheels import front_mm
            from robot.tags import CAMERA_AHEAD_MM
            assert res['planned_tyre_gap_mm'] == round(v['landmark_distance_mm'] - (front_mm() - CAMERA_AHEAD_MM))
            assert res.get('frame') and Path(res['frame']).exists(), res.get('frame_error')
            assert 0 < res['max_speed_mm_s'] <= 420 and res['tier0'] == 0, (res['max_speed_mm_s'], res['tier0'])
            out['truth_bearing_error_deg'] = error
            out['truth_viewpoint_error_mm'] = math.dist(truth[:2], (v['x_mm'], v['y_mm']))
            if 'S7_START_GAP' not in os.environ and not exit_case:
                assert res['face_backups'] == 1, 'docked at home: one back-up before the first pivot'
            if case == 'slip':
                caps = sum(1 for ln in bridge.splitlines() if ' RX EVT ' in ln and ' TIMEOUT ' in ln)
                out['turn_caps'] = caps
                print('slip', SLIP, 'TURN caps', caps, flush=True)
                assert caps >= 1, 'no TURN ended on the wheel travel cap: raise S7_SLIP'
            if case=='blocked':
                drives = [l for l in res['legs'] if l.get('mode') == 'direct']
                assert drives and all(l.get('tier0', 0) == 0 and l.get('backups', 0) <= 1 for l in drives), drives
                seen = [ln for ln in rig.log('controller.log').splitlines() if ' event=drive ' in ln and ' blk=' in ln]
                assert seen, 'the direct drive never saw the box'
                path = [tuple(map(float, ln.split(' pose=')[1].split()[0].split(',')[:2])) for ln in
                        rig.log('controller.log').splitlines() if ' event=drive ' in ln and ' pose=' in ln]
                a, b = blocked_line(graph)
                length = math.dist(a, b)
                along = [((p[0]-a[0])*(b[0]-a[0]) + (p[1]-a[1])*(b[1]-a[1])) / length for p in path]
                off = max(abs(n.lateral(p, a, b)) for p, s_ in zip(path, along) if abs(s_ - length / 2) <= 300)
                assert off >= 150, f'went round the box: at most {off:.0f} mm off the line beside it'
                out['blocked_max_off_mm'] = off
        if case in TRIPS:
            t1 = time.monotonic()
            home = rig.call('go_home')
            home_s, pi2 = time.monotonic()-t1, rig.d.clock.ms()
            time.sleep(3)                   # still at the dock: the settled tag 10 window
            hres = home.get('result', {})
            end = rig.world.truth.pose
            bridge = rig.log('bridge.log')
            out.update(home=home, home_wall_s=home_s, home_turns=turns(bridge, pi1, pi2), home_truth=end,
                       home_gap_mm=front_gap(end, BASEBOARD_DEPTH_MM), trips=checker.trips(rig.d.run_dir))
            trail = hres.get('trail') or {}
            print(case, 'go_home', home.get('error') or hres.get('why'), 'wall_s', round(home_s, 1),
                  'trail', trail.get('why'), trail.get('route_mm'), 'trail_pivots', trail.get('pivots'),
                  'turns', out['home_turns'], 'gap', round(out['home_gap_mm']), flush=True)
            assert home.get('ok') and hres.get('arrived'), home
            assert 30 <= out['home_gap_mm'] <= 110, out['home_gap_mm']
            assert (trail != {}) == (case in ('coffee', 'couch', 'island')), 'the trail home from another zone or far round'
            for level, text in checker.drift_report(out['trips'], None)[1:]:
                print(level, text, flush=True)
            trip = out['trips'][-1]
            assert trip['fix'] != 'none', out['trips']
            # the checker's estimate against the sim's truth: what it missed is robotd's final pose minus the truth
            pose = rig.call('status')['result']['pose']
            missed = [pose['x'] - end[0], pose['y'] - end[1], (pose['h'] - end[2] + 180) % 360 - 180]
            out['drift_truth_check'] = {'checker': [trip['dx'], trip['dy'], trip['dh']], 'missed': missed,
                                        'before_corrections': [trip['dx'] + missed[0], trip['dy'] + missed[1],
                                                               trip['dh'] + missed[2]]}
            print(case, 'drift check', json.dumps(out['drift_truth_check']), flush=True)
        (output / 'result.json').write_text(json.dumps(out, indent=2, default=str)+'\n')
    finally:
        undo()
        rig.close()


def fake_home(case, output):
    """go_home alone from a trip's end, with an object not in the map near a trail bend on the way. bend: a box
    250 mm past the hallway-to-living-room bend at p08 on the kitchen couch's way home, on the outside of the turn:
    the car must pass the bend by skipping it, not orbit it. chair: a dining chair (a 400 mm box) pulled out beside the
    island's way home, just off the kitchen's direct line: the car must go round it and carry on home, nobody moving
    it. pillar: a pillar beside the start of the way home from the desk (a lost_route check)."""
    import os
    import time
    from test_go_to_tag import Rig, front_gap
    from sim.sim_world import WorldScene, Box
    from sim.sim_car import home_scene, BASEBOARD_DEPTH_MM
    output.mkdir(parents=True, exist_ok=True)
    graph = json.loads(FIXTURE.read_text())
    pivots = os.environ.get('S7_PIVOTS', 'creep')
    undo = pivot_override(pivots, output / 'config')
    hb, home_pose = home_scene(tag_height=280.0, wall=True)
    tags_yaml = output / 'tags.yaml'
    tags_yaml.write_text((Path(__file__).parent / 'config/tags.yaml').read_text().replace('in_use: full', 'in_use: test'))
    boxes = list(hb)
    if case == 'bend':
        name = 'couch in the kitchen'
        boxes.append(Box(6800, 3750, width=120, depth=90, height=230, name='bend_box'))
    elif case == 'chair':
        name = 'island'
        boxes.append(Box(5300, 9600, width=400, depth=400, height=450, name='dining_chair'))
        boxes.append(island_scene()[0])
    elif case == 'pillar':
        # 2026-11-23 on the floor: a trip's end left the car beside a pillar, facing a landmark; the way home started
        # with a direct drive to the trail and the detour round what stood on that line went 1258 mm to the side and
        # stopped lost_route (1200 then, measured from the line or its ends). Here: the car at the coffee table's
        # viewpoint facing it (too far round tag 10: the trail return first, a direct drive north to tag 10's
        # normal), a 300 mm pillar with its corner on that line, the detour round it
        name = 'coffee table'
        boxes.append(Box(1150, -900, width=300, depth=300, height=600, name='pillar'))
    else:
        raise ValueError(case)
    if name == 'island':
        # where an island trip ends now (2026-12-07): docked at the door face, gap_mm from it
        f = n.face_points(TAG13, -270, 200, 1000)
        start = (*f['end'], f['heading_deg'])
    else:
        lm, _ = n.choose(graph, name, (280, 0, 180))
        v = n.plan(graph, lm, (280, 0, 180))['viewpoint']
        h = math.degrees(math.atan2(lm['y_mm'] - v['y_mm'], lm['x_mm'] - v['x_mm']))
        start = (v['x_mm'], v['y_mm'], h)
    rig = Rig(str(output), start, tags={10: home_pose}, tags_yaml=tags_yaml, boxes=boxes,
              scene=WorldScene(turn=(1.0, 0.15)), boot_pose=start, args=('--max-speed', '420'))
    rig.c.timeout_s = 900
    try:
        (rig.state / 'house_graph.json').write_text(json.dumps(graph))
        # an anchored pose at the trip's end (the client op's distance gate stands for the anchor the trip carried)
        r = rig.c.call('tag_seen', tag_id=0, x_mm=start[0], y_mm=start[1], theta_deg=start[2], distance_mm=1000)
        assert r.get('ok') and r['result']['applied'], r
        pi0 = rig.d.clock.ms()
        t1 = time.monotonic()
        home = rig.call('go_home')
        home_s, pi1 = time.monotonic() - t1, rig.d.clock.ms()
        end = rig.world.truth.pose
        bridge = rig.log('bridge.log')
        clog = rig.log('controller.log')
        hres = home.get('result', {})
        trail = hres.get('trail') or {}
        out = {'case': case, 'start': start, 'home': home, 'home_wall_s': home_s, 'home_turns': turns(bridge, pi0, pi1),
               'home_truth': end, 'home_gap_mm': front_gap(end, BASEBOARD_DEPTH_MM),
               'skips': clog.count(' event=skip '), 'refused': clog.count(' event=refused '),
               'lost_route': clog.count('why=lost_route'), 'boxes': [b.name for b in boxes[1:]]}
        print(case, 'go_home', home.get('error') or hres.get('why'), 'wall_s', round(home_s, 1), 'trail',
              trail.get('why'), trail.get('route_mm'), 'pivots', trail.get('pivots'), 'skipped',
              trail.get('skipped_points'), 'turns', out['home_turns'], 'gap', round(out['home_gap_mm']),
              'refused', out['refused'], 'tier0', trail.get('tier0'), flush=True)
        (output / 'result.json').write_text(json.dumps(out, indent=2, default=str) + '\n')
        assert home.get('ok') and hres.get('arrived'), home
        assert trail.get('why') == 'arrived', trail.get('why')
        assert 30 <= out['home_gap_mm'] <= 110, out['home_gap_mm']
        assert trail.get('tier0', 0) == 0, trail.get('tier0')
        assert out['lost_route'] == 0
        if case == 'bend':
            assert out['skips'] >= 1 or trail.get('skipped_points', 0) >= 1 or 'event=recover ' not in clog, \
                'the blocked bend was neither skipped nor driven cleanly'
    finally:
        undo()
        rig.close()


if __name__ == '__main__':
    if len(sys.argv)>1 and sys.argv[1]=='fake':
        root = Path(sys.argv[3]).resolve()
        if sys.argv[2] == 'all':
            for case in (*CASES, *EXIT_CASES):
                fake(case, root/case)
            for case in HOME_CASES:
                fake_home(case, root/case)
        elif sys.argv[2] in HOME_CASES:
            fake_home(sys.argv[2], root)
        else:
            fake(sys.argv[2], root)
    else:
        unittest.main()
