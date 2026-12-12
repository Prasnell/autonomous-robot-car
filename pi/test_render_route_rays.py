"""render_route.py, render_rays.py and render_map_video.py's reviewed graphs. Offline: files only, no hardware."""
import json
import math
from pathlib import Path
import shutil
import tempfile
import unittest

import numpy as np
from PIL import Image
import yaml

from tools import render_map_video, render_rays, render_route
from test_map_video import graph_fixture, landmark


def reviewed_fixture():
    g = graph_fixture()
    g['version'] = 12
    g['review'] = {'graph_version': 11}
    g['landmarks'][0]['review'] = 'keep'
    g['landmarks'][1]['review'] = 'exclude'
    g['landmarks'].append({**landmark('c', 'piano', 3000), 'review': 'rename'})
    g['landmarks'].append({**landmark('d', 'piano', 3200), 'review': 'merged'})
    return g


class Reviewed(unittest.TestCase):
    def test_reviewed_graph_draws_kept_landmarks_only(self):
        g, review = render_map_video.reviewed(reviewed_fixture())
        self.assertEqual({l['id'] for l in g['landmarks']}, {'a', 'c'})
        self.assertEqual(review, {'kept': 2, 'hidden': 2, 'graph_version': 12})
        cfg = yaml.safe_load(render_map_video.CONFIG.read_text())
        with tempfile.TemporaryDirectory() as tmp:
            report = render_map_video.render(g, Path(tmp), cfg)
        drawn = {l['id'] for l in report['selected_landmarks'] + report['secondary_landmarks']}
        self.assertEqual(drawn, {'a', 'c'})

    def test_candidate_and_all_landmarks_unchanged(self):
        g = graph_fixture()
        self.assertIs(render_map_video.reviewed(g)[0], g)
        r = reviewed_fixture()
        self.assertEqual(len(render_map_video.reviewed(r, all_landmarks=True)[0]['landmarks']), 4)

    def test_focus_layout_keeps_orientation(self):
        cfg = yaml.safe_load(render_map_video.CONFIG.read_text())
        g = graph_fixture()
        whole = render_map_video.layout(g, cfg)
        zoom = render_map_video.layout(g, cfg, focus=[(0, 0), (1000, 500)], size=(800, 600))
        for view in (whole, zoom):      # +x of the home frame runs the same way in both
            a, b = view['xy']((0, 0)), view['xy']((1000, 0))
            self.assertGreater(b[1] - a[1], 0) if cfg['rotate_clockwise'] else self.assertGreater(b[0], a[0])
        self.assertGreater(zoom['scale'], whole['scale'])


def write_run(run):
    run.mkdir()
    plan = ('19087 go_to_landmark event=plan landmark=c route_mm=3200 trail_route_mm=3500 start_zone=living_room '
            'target_zone=family_area stages=direct:0,0>1000,0;trail:3pts>2000,0:final')
    (run / 'controller.log').write_text('\n'.join([
        '18000 go_home event=end why=arrived gap=71',
        plan,
        '20000 follow_path event=end why=arrived',
        '25000 go_to_landmark event=end landmark=c why=arrived driven_mm=2000',
        '30000 go_to_landmark event=plan landmark=c route_mm=10 trail_route_mm=10 start_zone=x target_zone=x '
        'stages=direct:2000,0>2010,0:final']) + '\n')
    (run / 'robotd.log').write_text('25010 control op=go_to_landmark ok=1\n31000 control op=go_to_landmark ok=1\n')
    st = [f'{19100 + 100*i} RX ST ms={i} mode=REMOTE cmd=1 x={100*i} y=0 h=0 vl=0 vr=0' for i in range(21)]
    st.insert(10, '20050 RX ST ms=0 mode=REMOTE cmd=1 x=900 y=900 h=0 vl=0 vr=0')   # a POSE SET jump and back
    (run / 'bridge.log').write_text('\n'.join(st) + '\n')
    route = {'schema': 'route/1', 'behavior': 'go_to_landmark', 'landmark': 'c', 't_pi': 25005,
             'start_pose': [0, 0, 0], 'viewpoint': {'requested_distance_mm': 800},
             'stages': [{'kind': 'direct'}, {'kind': 'trail', 'points': [[1000, 0], [1500, 200], [2000, 0]]}]}
    (run / 'planner.jsonl').write_text(json.dumps({'schema': 'planner/1'}) + '\n' + json.dumps(route) + '\n')
    (run / 'meta.json').write_text(json.dumps({'wheels': 'C'}))


class Route(unittest.TestCase):
    def test_parse_stages(self):
        st = render_route.parse_stages('direct:341,20>6154,2058;trail:85pts>5800,9000;direct:-1,-2>-3,-4:final')
        self.assertEqual([s['kind'] for s in st], ['direct', 'trail', 'direct'])
        self.assertEqual(st[0]['from'], (341, 20))
        self.assertEqual((st[1]['n'], st[1]['goal']), (85, (5800, 9000)))
        self.assertTrue(st[2]['final'] and not st[0]['final'])
        with self.assertRaises(ValueError):
            render_route.parse_stages('arc:1,2')

    def test_trips_route_record_and_geometry(self):
        with tempfile.TemporaryDirectory() as tmp:
            run = Path(tmp) / 'run'
            write_run(run)
            trips = render_route.load_trips(run)
            self.assertEqual(len(trips), 2)
            t = trips[0]
            self.assertEqual((t['t0'], t['t1']), (19087, 25010))
            self.assertEqual(t['ends'], ['go_to_landmark arrived'])     # not the follow_path leg, not go_home before
            self.assertIsNotNone(t['route'])
            self.assertIsNone(trips[1]['route'])
            poses = render_route.load_poses(run, t['t0'], t['t1'])
            geo = render_route.trip_geometry(t, reviewed_fixture(), poses)
            self.assertEqual(geo['stages'][1]['points'], [(1000, 0), (1500, 200), (2000, 0)])
            self.assertTrue(geo['stages'][1]['exact'])
            self.assertEqual(geo['radius_mm'], 800 + render_route.CAMERA_AHEAD_MM)
            self.assertEqual(geo['target']['id'], 'c')
            # without a route record a trail stage is a chord from the previous goal
            geo2 = render_route.trip_geometry({**t, 'route': None}, reviewed_fixture(), poses)
            self.assertEqual(geo2['stages'][1]['points'], [(1000, 0), (2000, 0)])
            self.assertFalse(geo2['stages'][1]['exact'])
            drives, jumps = render_route.path_segments(poses)
            self.assertEqual(len(jumps), 2)
            self.assertEqual(sum(len(d) for d in drives), len(poses))

    def test_main_writes_png_and_video_in_step_with_the_clock(self):
        with tempfile.TemporaryDirectory() as tmp:
            run = Path(tmp) / 'run'
            write_run(run)
            graph = Path(tmp) / 'graph.json'
            graph.write_text(json.dumps(reviewed_fixture()))
            with self.assertRaises(SystemExit):           # two trips and no choice
                render_route.main([str(run), '--graph', str(graph), '--no-video'])
            stem = Path(tmp) / 'out' / 'trip'
            args = [str(run), '--graph', str(graph), '--from', '19.0', '--to', '21.0', '--out', str(stem)]
            if shutil.which('ffmpeg') is None:
                args.append('--no-video')
            render_route.main(args)
            with Image.open(stem.with_suffix('.png')) as im:
                self.assertEqual(im.size, (1920, 1080))
            if shutil.which('ffmpeg'):
                import subprocess
                dur = subprocess.run(['ffprobe', '-v', 'error', '-show_entries', 'format=duration', '-of',
                                      'default=nw=1:nk=1', str(stem.with_suffix('.mp4'))],
                                     capture_output=True, text=True).stdout
                self.assertAlmostEqual(float(dur), 2.1, delta=0.15)    # 19.0 to 21.0 s at 10 fps, both ends


def ray(o, angle_deg, place, k=0):
    a = math.radians(angle_deg)
    return {'origin': np.array(o, float), 'direction': np.array([math.cos(a), math.sin(a)]), 'place': place,
            'bearing_deg': 0.0, 'file': f'panoramas/{place}/h0.jpg', 'point': [500, 500], 'landmark': 'x', 'k': k}


class Rays(unittest.TestCase):
    CFG = {'min_crossing_deg': 10, 'min_baseline_mm': 300, 'association_mm': 700, 'max_range_mm': 15000,
           'pose_sigma_mm': 200, 'bearing_sigma_deg': 3}

    def test_arc_and_crossing(self):
        self.assertAlmostEqual(render_rays.arc_deg([170, -170, 175]), 20)
        self.assertAlmostEqual(render_rays.arc_deg([0, 90, 180, 270]), 270)
        pt, ang = render_rays.crossing(ray((0, -1000), 90, 'a'), ray((-1000, 0), 0, 'b'))
        self.assertTrue(np.allclose(pt, (0, 0)))
        self.assertAlmostEqual(ang, 90)
        pt, _ = render_rays.crossing(ray((0, 1000), 90, 'a'), ray((-1000, 0), 0, 'b'))   # behind a lens
        self.assertIsNone(pt)

    def test_narrow_arc_flags_weak_pairs_and_long_spread(self):
        # three places on one side, two nearly in line: the shape of the piano's geometry
        lm = {'id': 'x', 'label': 'piano', 'x_mm': 0.0, 'y_mm': 0.0, 'uncertainty_mm': 400}
        rs = [ray((-2000, 0), 1.0, 'p1'), ray((-2000, 200), -4.0, 'p2'), ray((-1500, -900), 31.0, 'p3')]
        an = render_rays.analyse({}, lm, rs, self.CFG)
        weak = [p for p in an['pairs'] if p['crossing_deg'] < 10]
        self.assertEqual([p['places'] for p in weak], [['p1', 'p2']])
        self.assertLess(an['arc_deg'], 40)
        sp = an['crossing_spread']
        self.assertGreater(sp['along_mm'], sp['across_mm'])
        text = ' '.join(render_rays.summary_lines(lm, an, self.CFG))
        self.assertIn('1 of 3 place pairs cross under 10 deg', text)

    def test_find_landmark_and_review_sightings(self):
        g = reviewed_fixture()
        g['landmarks'][2]['source_frames'] = [{'file': 'panoramas/p1/h0.jpg', 'point': [1, 2], 'place': 'p1'}]
        g['landmarks'][3]['source_frames'] = [{'file': 'panoramas/p2/h3.jpg', 'point': [3, 4], 'place': 'p2'}]
        g['landmarks'][2]['review_sightings'] = [{'lm': 'c', 'k': 0}, {'lm': 'd', 'k': 0}]
        self.assertEqual(render_rays.find_landmark(g, 'piano')['id'], 'c')      # kept first, merged one ignored
        self.assertEqual(render_rays.find_landmark(g, 'D')['id'], 'd')          # an id always works
        with self.assertRaises(ValueError):
            render_rays.find_landmark(g, 'nothing')
        g['landmarks'][0]['label'] = 'piano'
        with self.assertRaisesRegex(ValueError, 'several'):
            render_rays.find_landmark(g, 'piano')
        s = render_rays.sightings_of(g, g['landmarks'][2])
        self.assertEqual([(x['lm'], x['place']) for x in s], [('c', 'p1'), ('d', 'p2')])


if __name__ == '__main__':
    unittest.main()
