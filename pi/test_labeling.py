"""Stage 6 only: pure geometry, fake transport and recorded JPEGs. No ports."""
import contextlib
import io
import hashlib
import json
import math
from pathlib import Path
import shutil
import tempfile
import unittest
from unittest.mock import patch

import numpy as np

from robot import labeling as s
from robot.label_vlm import FakeVLM, GeminiVLM, VLMError, request_body


def base_graph():
    return {'schema': 'house-graph/1', 'version': 4, 'frame': 'home_tag', 'session': 'fixture',
        'zones': [], 'landmarks': [], 'edges': [], 'tags': [], 'ball_sightings': [],
        'places': [{'id': 'p1', 'frame': 'home', 'pose': [0, 0, 0],
                    'frames': [{'file': 'p1.jpg', 'pose': [0, 0, 0]}]},
                   {'id': 'p2', 'frame': 'home', 'pose': [0, 1000, 0],
                    'frames': [{'file': 'p2.jpg', 'pose': [0, 1000, 0]}]}]}


def observation(origin, direction, place, file=None):
    d = np.array(direction, float); d /= np.linalg.norm(d)
    return {'origin': np.array(origin, float), 'direction': d, 'place': place,
            'file': file or place, 'kind': 'fixed', 'point': [500, 500], 'note': 'piano', 'bearing_deg': 0}


class Geometry(unittest.TestCase):
    def setUp(self):
        self.cfg = s.load_config(); self.lens = s.Lens()

    def test_pixel_ray_known_projection_and_offset(self):
        u, v = self.lens.project_level([[-1, 0, 2]])[0]
        point = [v / 359 * 1000, u / 639 * 1000]
        o,d,b = s.ray(point, [100, 200, 90], self.lens)
        np.testing.assert_allclose(o, [100, 200 + s.CAMERA_AHEAD_MM], atol=1e-8)
        self.assertAlmostEqual(b, math.degrees(math.atan(.5)), places=7)
        np.testing.assert_allclose(d, [-1/math.sqrt(5), 2/math.sqrt(5)], atol=1e-8)

    def test_triangulation_and_rejections(self):
        rows = [observation([0,0], [1,1], 'a'), observation([2000,0], [-1,1], 'b')]
        pos, uncertainty = s.triangulate(rows, self.cfg)
        np.testing.assert_allclose(pos, [1000,1000]); self.assertGreater(uncertainty, 0)
        self.assertIsNone(s.triangulate([rows[0], observation([0,1000],[1,1],'b')], self.cfg))
        self.assertIsNone(s.triangulate([rows[0], observation([2000,0],[1,-1],'b')], self.cfg))
        self.assertIsNone(s.triangulate([rows[0], observation([2000,0],[-1,1],'a')], self.cfg))

    def test_duplicate_label_instances(self):
        rows = [observation([0,0],[1,1],'a','a1'), observation([2000,0],[-1,1],'b','b1'),
                observation([10000,0],[1,1],'c','c1'), observation([12000,0],[-1,1],'d','d1')]
        groups = s.associate(rows, self.cfg)
        triangulated = [fit[0] for _, fit, method in groups if method == 'triangulated']
        self.assertEqual(len(triangulated), 2)
        self.assertTrue(any(np.linalg.norm(p-[1000,1000]) < 1e-7 for p in triangulated))
        self.assertTrue(any(np.linalg.norm(p-[11000,1000]) < 1e-7 for p in triangulated))

    def test_labels_and_votes(self):
        for text, expected in [(' The SOFAS ', 'couch'), ('chairs', 'chair'), ('Digital pianos','digital piano'),
                               ('staircase','stairs'), ('glass','glass')]:
            self.assertEqual(s.normalize(text, self.cfg), expected)
        self.assertTrue(s.room_vote(['kitchen']*3+['hallway']*3,6,self.cfg)['tie'])
        self.assertIsNone(s.room_vote(['kitchen']*3+['hallway']*2+['unknown'],6,self.cfg)['room'])
        self.assertTrue(s.room_vote(['kitchen']*3,6,self.cfg)['weak_majority'])
        self.assertEqual(s.room_vote(['kitchen']*4+['hallway']*2,6,self.cfg)['room'], 'kitchen')

    def test_synthetic_builder_known_target_and_single(self):
        base = base_graph(); target = np.array([2000.,500.]); responses={}
        for place in base['places']:
            f=place['frames'][0]; lens_origin=np.array(f['pose'][:2])+[s.CAMERA_AHEAD_MM,0]
            forward,left=target-lens_origin
            u,v=self.lens.project_level([[-left, 0, forward]])[0]
            responses[f['file']]={'room':'living room', 'landmarks':[
                {'label':'sofa','kind':'fixed','point':[float(v/359*1000),float(u/639*1000)]}]}
        responses['p1.jpg']['landmarks'].append({'label':'chair','kind':'movable','point':[500,500]})
        g=s.build_graph(base,responses,self.cfg,self.lens)
        couch=next(l for l in g['landmarks'] if l['label']=='couch')
        np.testing.assert_allclose([couch['x_mm'],couch['y_mm']],target,atol=1e-7)
        self.assertEqual(couch['position_method'],'triangulated')
        chair=next(l for l in g['landmarks'] if l['label']=='chair')
        self.assertTrue(chair['low_confidence']); self.assertIn('range_prior_mm',chair)
        self.assertEqual(base,base_graph()); self.assertEqual(g['version'],5)
        self.assertEqual(len(g['zones']),1)
        self.assertEqual(len([e for e in g['edges'] if e['kind']=='sees']),3)

    def test_unpositioned_and_ambiguous_rooms(self):
        base=base_graph()
        data={f['file']:{'room':'unknown','landmarks':[{'label':'stairs','kind':'fixed','point':[500,500]}]}
              for p in base['places'] for f in p['frames']}
        g=s.build_graph(base,data,self.cfg,self.lens)
        self.assertEqual(g['zones'],[])
        self.assertTrue(g['landmarks'])
        self.assertTrue(all(l['low_confidence'] for l in g['landmarks']))
        self.assertEqual(g['labeling']['unpositioned'],[])
        self.assertTrue(any(l['label']=='stairs' for l in g['landmarks']))

    def test_checker_gates(self):
        from tools.check_s6_labels import check
        cfg = {'required_labels': ['couch'], 'landmark_uncertainty_mm': 1000}
        graph = base_graph()
        graph['zones'] = [{'id': 'z1', 'places': ['p1', 'p2']}]
        graph['landmarks'] = [{'label': 'sofa', 'seen_from': ['p1', 'p2'], 'uncertainty_mm': 500, 'low_confidence': False}]
        graph['labeling'] = {'synthetic': False, 'room_votes': {'p1': {'review': False, 'room': 'living room'},
                              'p2': {'review': False, 'room': 'living room'}}, 'unpositioned': []}
        self.assertTrue(all(ok for _, ok in check(graph, cfg)))
        graph['labeling']['synthetic'] = True
        self.assertFalse(all(ok for _, ok in check(graph, cfg)))
        self.assertTrue(all(ok for _, ok in check(graph, cfg, True)))
        graph['labeling']['room_votes']['p1']['review'] = True
        self.assertFalse(all(ok for _, ok in check(graph, cfg, True)))
        graph['labeling']['room_votes']['p1']['review'] = False
        graph['landmarks'][0]['uncertainty_mm'] = 1500
        self.assertFalse(all(ok for _, ok in check(graph, cfg, True)))

    def test_parser_rejects_invalid(self):
        for raw in [None, [], {'candidates': [None]}, {'candidates': [{'content': None}]}]:
            with self.assertRaises(ValueError): s.parse_response(raw)
        for pt in [[-1,500],[500,1001],[True,500],[float('nan'),500]]:
            raw={'candidates':[{'content':{'parts':[{'text':json.dumps({'room':'kitchen',
                'landmarks':[{'point':pt,'label':'x','kind':'fixed'}]})}]}}]}
            with self.assertRaises(ValueError): s.parse_response(raw)


class Pipeline(unittest.TestCase):
    def test_real_session_end_to_end_without_network(self):
        session=Path.home()/'maps/20261113-090000'
        if not session.exists(): session=Path.home()/'runs/maps/20261113-090000'
        graph=Path.home()/'robot_state/house_graph.json'
        if not session.exists() or not graph.exists():
            self.skipTest('recorded session or ~/robot_state/house_graph.json not on this machine')
        before=hashlib.sha256(graph.read_bytes()).hexdigest()
        base=json.loads((session/'house_graph.json').read_text())
        # Only recordings are linked; all fake artifacts go under a new temporary session's labels/.
        with tempfile.TemporaryDirectory() as tmp:
            fixture=Path(tmp)/session.name; fixture.mkdir()
            # Copy JPEGs so source recordings and all output paths stay separate.
            shutil.copytree(session/'panoramas',fixture/'panoramas')
            cfg=s.load_config()
            with patch('urllib.request.urlopen',side_effect=AssertionError('network forbidden')):
                plan=s.run(fixture,base,cfg,FakeVLM(),dry_run=True)
                self.assertEqual(plan['planned_calls'],60); self.assertFalse((fixture/'labels').exists())
                result=s.run(fixture,base,cfg,FakeVLM())
                self.assertEqual(result['usage']['attempts'],60)
                self.assertEqual(result['usage']['failed_frames'],0)
                out=Path(result['output'])
                self.assertEqual(len(list(out.glob('*_contact.jpg'))),10)
                self.assertTrue((out/'map_labeled.png').exists())
                candidate=json.loads((out/'house_graph_candidate.json').read_text())
                self.assertTrue(candidate['labeling']['synthetic']); self.assertFalse(candidate['labeling']['publishable'])
                self.assertEqual(candidate['places'],base['places'])
                cached=s.run(fixture,base,cfg,FakeVLM())
                self.assertEqual(cached['usage']['attempts'],0)
                refreshed=s.run(fixture,base,cfg,FakeVLM(),refresh=True)
                self.assertEqual(refreshed['usage']['attempts'],60)
                realplan=s.run(fixture,base,cfg,GeminiVLM(cfg),dry_run=True)
                self.assertEqual(realplan['planned_calls'],60)
                self.assertFalse((fixture/'labels/gemini').exists())
        self.assertEqual(hashlib.sha256(graph.read_bytes()).hexdigest(),before)

    def test_retries_failed_frame_and_missing_key(self):
        with tempfile.TemporaryDirectory() as tmp:
            session=Path(tmp)/'fixture'; session.mkdir()
            from PIL import Image
            for name in ('p1.jpg','p2.jpg'): Image.new('RGB',(640,360)).save(session/name)
            class Broken(FakeVLM):
                def generate(self,*args): raise VLMError('http_503')
            cfg=s.load_config(); sleeps=[]
            result=s.run(session,base_graph(),cfg,Broken(),sleep=sleeps.append)
            self.assertEqual(result['usage']['attempts'],6); self.assertEqual(result['usage']['failed_frames'],2)
            self.assertEqual(sleeps,[2,4,2,4])
            missing=GeminiVLM(cfg); missing.key_path=session/'does-not-exist'
            with self.assertRaisesRegex(VLMError,'missing_or_unreadable'):
                missing.generate(b'jpeg','prompt',cfg)

    def test_transport_single_image_and_medium(self):
        with tempfile.TemporaryDirectory() as tmp:
            cfg=s.load_config(); adapter=GeminiVLM(cfg)
            adapter.key_path=Path(tmp)/'dummy'; adapter.key_path.write_text('synthetic-key-for-test')
            class Reply:
                def __enter__(self): return self
                def __exit__(self,*args): pass
                def read(self): return b'{}'
            def send(req,timeout):
                body=json.loads(req.data)
                parts=body['input']
                self.assertEqual(sum(p['type'] == 'image' for p in parts),1)
                self.assertEqual(body['generation_config']['thinking_level'],'medium')
                self.assertEqual(body['generation_config']['max_output_tokens'],8192)
                self.assertTrue(req.full_url.endswith('/v1beta/interactions'))
                self.assertEqual(timeout,cfg['timeout_s'])
                self.assertNotIn('synthetic-key',req.full_url)
                return Reply()
            with patch('urllib.request.urlopen',side_effect=send): adapter.generate(b'jpeg','prompt',cfg)


class ReviewFixes(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        self.session = Path(self.tmp.name) / 'fixture'
        self.session.mkdir()
        from PIL import Image
        for name in ('p1.jpg', 'p2.jpg'):
            Image.new('RGB', (640, 360)).save(self.session / name)
        self.cfg = s.load_config()
        self.good = FakeVLM().generate((self.session / 'p1.jpg').read_bytes(), '', self.cfg)
        self.sleeps = []

    def adapter(self, actions):
        class Scripted(FakeVLM):
            def __init__(self):
                self.calls = 0
                self.actions = iter(actions)

            def generate(self, *args):
                self.calls += 1
                result = next(self.actions)
                if isinstance(result, Exception):
                    raise result
                return result
        return Scripted()

    def run_fake(self, adapter, **kw):
        with patch('urllib.request.urlopen', side_effect=AssertionError('network forbidden')):
            return s.run(self.session, base_graph(), self.cfg, adapter, sleep=self.sleeps.append, **kw)

    def cache_files(self):
        return list((self.session / 'labels/synthetic/cache').glob('*.json'))

    def test_4xx_aborts_entire_run(self):
        for status in (400, 401, 403, 404, 408, 422):
            with self.subTest(status=status):
                adapter = self.adapter([VLMError('http_' + str(status)), self.good])
                with self.assertRaisesRegex(VLMError, f'HTTP {status}: http_{status}'):
                    self.run_fake(adapter)
                self.assertEqual(adapter.calls, 1)
                self.assertEqual(self.sleeps, [])
                self.assertEqual(self.cache_files(), [])
                report = max((self.session/'labels/synthetic').glob('*/report.json'),
                             key=lambda p: p.stat().st_mtime_ns)
                data = json.loads(report.read_text())
                self.assertTrue(data['aborted'])
                self.assertEqual(data['usage']['attempts'], 1)
                self.assertFalse((report.parent/'house_graph_candidate.json').exists())

    def test_transient_errors_then_success(self):
        for code in ('http_503', 'http_429', 'transport_or_json_error'):
            with self.subTest(code=code):
                adapter = self.adapter([VLMError(code), self.good])
                result = self.run_fake(adapter, limit=1, refresh=True)
                self.assertEqual(adapter.calls, 2)
                self.assertEqual(result['usage']['failed_frames'], 0)
                self.assertEqual(self.sleeps[-1], self.cfg['backoff_s'])
                self.assertEqual(len(self.cache_files()), 1)

    def test_only_success_cached_plain_rerun_retries_failures(self):
        adapter = self.adapter([self.good] + [VLMError('http_503')] * self.cfg['attempts'])
        first = self.run_fake(adapter)
        self.assertEqual(first['usage']['failed_frames'], 1)
        self.assertEqual(len(self.cache_files()), 1)
        adapter = self.adapter([self.good])
        plan = self.run_fake(adapter, dry_run=True)
        self.assertEqual(plan['planned_calls'], 1)
        second = self.run_fake(adapter)
        self.assertEqual(adapter.calls, 1)
        self.assertEqual(second['usage']['cached_frames'], 1)
        self.assertEqual(second['usage']['failed_frames'], 0)
        self.assertEqual(len(self.cache_files()), 2)

    def test_legacy_failed_cache_ignored(self):
        _, _, _, frames = s.inventory(self.session, base_graph(), self.cfg, FakeVLM())
        cache = frames[0][2]
        cache.parent.mkdir(parents=True)
        s.write_json(cache, {'error': 'frame_failed', 'synthetic': True, 'backend': FakeVLM.identity})
        adapter = self.adapter([self.good])
        result = self.run_fake(adapter, limit=1)
        self.assertEqual(adapter.calls, 1)
        self.assertEqual(result['usage']['cached_frames'], 0)
        self.assertIn('parsed', json.loads(cache.read_text()))

    def test_limit_and_raw_shape_report(self):
        adapter = self.adapter([self.good])
        result = self.run_fake(adapter, limit=1)
        self.assertEqual(adapter.calls, 1)
        self.assertEqual(result['plan']['frames'], 1)
        self.assertEqual(result['plan']['total_frames'], 2)
        self.assertEqual(len(result['frames']), 1)
        shape = result['frames'][0]['response_shapes'][0]
        self.assertEqual(shape['top_level_keys'], ['candidates', 'usageMetadata'])
        self.assertEqual(shape['finish_reason'], None)  # Fake response omits the optional field.
        self.assertEqual(shape['token_counts']['promptTokenCount'], 0)
        self.assertEqual(result['plan']['endpoint'], '/v1beta/interactions')
        self.assertEqual(result['plan']['thinking_field'], 'generation_config.thinking_level')
        candidate = json.loads((Path(result['output'])/'house_graph_candidate.json').read_text())
        self.assertEqual(candidate['labeling']['selected_frames'], 1)
        self.assertEqual(candidate['places'], base_graph()['places'])
        with self.assertRaisesRegex(ValueError, 'limit_must_be_positive'):
            self.run_fake(adapter, limit=0)

    def test_cli_limit(self):
        from tools.label_session import main
        graph_path = self.session/'base.json'
        graph_path.write_text(json.dumps(base_graph()))
        # The checked-in label_zones.yaml belongs to the recorded session; the fixture gets none.
        zones_path = self.session/'no_zones.yaml'
        zones_path.write_text('places: {}\n')
        with patch('tools.label_session.mapping.find_session', return_value=self.session), \
             patch('urllib.request.urlopen', side_effect=AssertionError('network forbidden')), \
             contextlib.redirect_stdout(io.StringIO()) as output:
            code = main(['run', str(self.session), '--graph', str(graph_path), '--fake-vlm', '--limit', '1',
                         '--zone-overrides', str(zones_path)])
        self.assertEqual(code, 0)
        result = json.loads(output.getvalue())
        self.assertEqual(result['usage']['attempts'], 1)
        self.assertEqual(result['plan']['frames'], 1)

    def test_max_tokens_retried_at_most_once_and_not_cached(self):
        truncated = json.loads(json.dumps(self.good))
        truncated['candidates'][0]['finishReason'] = 'MAX_TOKENS'
        adapter = self.adapter([truncated, truncated, self.good])
        result = self.run_fake(adapter, limit=1)
        self.assertEqual(adapter.calls, 2)
        self.assertEqual(result['usage']['failed_frames'], 1)
        self.assertEqual(len(self.sleeps), 1)
        self.assertEqual(self.cache_files(), [])
        self.assertEqual(result['frames'][0]['errors'], ['max_tokens', 'max_tokens'])
        self.assertEqual(result['frames'][0]['response_shapes'][0]['finish_reason'], 'MAX_TOKENS')
        adapter = self.adapter([truncated, self.good])
        self.assertEqual(self.run_fake(adapter, limit=1)['usage']['failed_frames'], 0)
        self.assertEqual(adapter.calls, 2)

    def test_interactions_shape_parsing_and_incomplete_retry(self):
        text = self.good['candidates'][0]['content']['parts'][0]['text']
        raw = {'status': 'completed', 'steps': [{'type': 'model_output',
               'content': [{'type': 'text', 'text': text}]}],
               'usage': {'total_input_tokens': 10, 'total_output_tokens': 20, 'total_thought_tokens': 30}}
        adapter = self.adapter([raw])
        result = self.run_fake(adapter, limit=1)
        self.assertEqual(result['usage']['thinking_tokens'], 30)
        self.assertEqual(result['usage']['prompt_tokens'], 10)
        self.assertEqual(result['frames'][0]['response_shapes'][0]['status'], 'completed')
        incomplete = dict(raw, status='incomplete')
        adapter = self.adapter([incomplete, incomplete, raw])
        result = self.run_fake(adapter, limit=1, refresh=True)
        self.assertEqual(adapter.calls, 2)
        self.assertEqual(result['usage']['failed_frames'], 1)

    def test_configurable_endpoint_thinking_and_fingerprint(self):
        cfg = dict(self.cfg, endpoint='generateContent',
                   thinking_field='generationConfig.thinkingConfig.thinkingLevel')
        body = request_body(b'jpeg', 'prompt', cfg)
        self.assertEqual(body['generationConfig']['thinkingConfig']['thinkingLevel'], 'MEDIUM')
        self.assertEqual(body['generationConfig']['maxOutputTokens'], 8192)
        self.assertEqual(len([p for p in body['contents'][0]['parts'] if 'inlineData' in p]), 1)
        _, _, _, old = s.inventory(self.session, base_graph(), self.cfg, FakeVLM())
        _, _, _, new = s.inventory(self.session, base_graph(), cfg, FakeVLM())
        self.assertNotEqual(old[0][2], new[0][2])
        custom = dict(cfg, thinking_field='generationConfig.thinking_level')
        body = request_body(b'jpeg', 'prompt', custom)
        self.assertEqual(body['generationConfig']['thinking_level'], 'MEDIUM')

    def test_http_error_body_never_read_or_exposed(self):
        import urllib.error
        adapter = GeminiVLM(self.cfg)
        with patch.object(Path, 'read_text', return_value='dummy-test-key'), \
             patch('urllib.request.urlopen', side_effect=urllib.error.HTTPError(
                 'https://example.invalid', 403, 'secret body and dummy-test-key', {}, io.BytesIO(b'secret body'))):
            with self.assertRaises(VLMError) as raised:
                adapter.generate(b'jpeg', 'prompt', self.cfg)
        self.assertEqual(str(raised.exception), 'http_403')
        self.assertEqual(raised.exception.safe_message, 'HTTP 403: http_403')


class CachedCleanup(unittest.TestCase):
    def setUp(self):
        self.cfg = s.load_config()
        self.base = base_graph()
        self.lens = s.Lens()

    def data(self, labels):
        return {f['file']: {'room': 'living room', 'landmarks': [
            {'point': [500, 500], 'label': label, 'kind': 'fixed'} for label in labels]}
            for p in self.base['places'] for f in p['frames']}

    def test_bad_geometry_retains_piano_with_all_sources(self):
        graph = s.build_graph(self.base, self.data(['digital piano']), self.cfg, self.lens)
        self.assertTrue(graph['landmarks'])
        self.assertEqual(sum(len(l['source_frames']) for l in graph['landmarks']), 2)
        self.assertTrue(all(l['low_confidence'] and l['range_prior_mm'] > 0 for l in graph['landmarks']))
        self.assertEqual(graph['labeling']['unpositioned'], [])
        from tools.check_s6_labels import check
        results = dict(check(graph, {'required_labels': ['digital piano'], 'landmark_uncertainty_mm': 1000}))
        self.assertTrue(results['landmark digital piano'])
        self.assertFalse(results['key landmark uncertainty'])
        self.assertTrue(results['estimated positions explicitly flagged'])

    def test_groups_merge_sources_and_recliner_stays_separate(self):
        for canonical, members in self.cfg['merge_groups'].items():
            for label in members:
                self.assertEqual(s.normalize(label, self.cfg), canonical)
        # Same place/point: all group members must merge, including duplicate observations in a frame.
        base = base_graph(); base['places'] = base['places'][:1]
        response = {'p1.jpg': self.data(['sofa', 'sectional sofa', 'leather sofa', 'recliner chair'])['p1.jpg']}
        graph = s.build_graph(base, response, self.cfg, self.lens)
        self.assertEqual(sorted(l['label'] for l in graph['landmarks']), ['couch', 'recliner'])
        couch = next(l for l in graph['landmarks'] if l['label']=='couch')
        self.assertEqual(len(couch['source_frames']), 3)

    def test_ignore_list_audit_only(self):
        labels = self.cfg['ignore_labels'] + ['digital piano']
        graph = s.build_graph(self.base, self.data(labels), self.cfg, self.lens)
        self.assertTrue(all(l['label']=='digital piano' for l in graph['landmarks']))
        self.assertEqual(len(graph['labeling']['ignored']), 2*len(self.cfg['ignore_labels']))
        with tempfile.TemporaryDirectory() as tmp:
            s.save_candidate(Path(tmp), graph)
            candidate = json.loads((Path(tmp)/'house_graph_candidate.json').read_text())
            self.assertNotIn('ignored', candidate['labeling'])

    def test_human_zone_parent_and_validation(self):
        graph = s.build_graph(self.base, {}, self.cfg, self.lens,
                              zone_overrides={'p1': 'dining area', 'p2': 'family area'})
        zones = {z['name']: z for z in graph['zones']}
        self.assertEqual(zones['dining area']['parent'], zones['family area']['id'])
        self.assertEqual(zones['dining area']['places'], ['p1'])
        self.assertFalse(any(e['to'] == zones['dining area']['id'] for e in graph['edges']))
        cfg = dict(self.cfg, zones=[{'name': r} for r in s.ROOMS[:-1]] +
                   [{'name': 'dining area', 'parent': 'dining area'}])
        with self.assertRaisesRegex(ValueError, 'invalid_zone_parent'):
            s.build_graph(self.base, {}, cfg, self.lens)

    def test_zone_override_preserves_vote_and_suggestion(self):
        response = self.data(['digital piano'])
        response['p1.jpg']['room'] = 'hallway'
        graph = s.build_graph(self.base, response, self.cfg, self.lens, zone_overrides={'p1': 'living room'})
        vote = graph['labeling']['room_votes']['p1']
        self.assertEqual(vote['votes'], {'hallway': 1})
        self.assertEqual(vote['suggested_zone'], 'living room')
        self.assertEqual(vote['assigned_zone'], 'living room')
        self.assertEqual(vote['assignment_source'], 'human_override')
        self.assertFalse(vote['review'])
        # An override also accepts a tied place while retaining both votes.
        tied = base_graph()
        tied['places'][0]['frames'].append({'file':'extra.jpg', 'pose':[0,0,0]})
        response['extra.jpg'] = {'room':'living room', 'landmarks':[]}
        resolved = s.build_graph(tied, response, self.cfg, self.lens, zone_overrides={'p1':'living room'})
        tied_vote = resolved['labeling']['room_votes']['p1']
        self.assertTrue(tied_vote['tie'])
        self.assertFalse(tied_vote['review'])
        self.assertEqual(tied_vote['votes'], {'hallway':1, 'living room':1})
        from tools.check_s6_labels import check
        self.assertTrue(dict(check(resolved, {'required_labels':['digital piano'],
                            'landmark_uncertainty_mm':1000}))['every place has one reviewed zone'])
        with self.assertRaisesRegex(ValueError, 'invalid_place_or_zone_override'):
            s.build_graph(self.base, response, self.cfg, self.lens, zone_overrides={'p99':'kitchen'})
        with self.assertRaisesRegex(ValueError, 'invalid_place_or_zone_override'):
            s.build_graph(self.base, response, self.cfg, self.lens, zone_overrides={'p1':'garage'})

    def test_checker_limits_only_key_landmarks(self):
        from tools.check_s6_labels import check
        graph = s.build_graph(self.base, self.data(['digital piano', 'window']), self.cfg, self.lens)
        for l in graph['landmarks']:
            if l['label']=='digital piano':
                l['uncertainty_mm'] = 500
                l['low_confidence'] = False
        result = dict(check(graph, {'required_labels':['digital piano'], 'landmark_uncertainty_mm':1000}))
        self.assertTrue(result['key landmark uncertainty'])
        graph['labeling']['room_votes']['p1']['review'] = True
        self.assertFalse(dict(check(graph, {'required_labels':['digital piano'],
                                         'landmark_uncertainty_mm':1000}))['every place has one reviewed zone'])

    def test_cache_only_rebuild_preflight_and_artifacts(self):
        from PIL import Image, ImageChops
        with tempfile.TemporaryDirectory() as tmp:
            session=Path(tmp)/'fixture'; session.mkdir()
            for name in ('p1.jpg','p2.jpg'):
                Image.new('RGB',(640,360)).save(session/name)
            with patch('urllib.request.urlopen', side_effect=AssertionError('API FORBIDDEN')), \
                 patch.object(GeminiVLM, 'generate', side_effect=AssertionError('API FORBIDDEN')):
                source = s.run(session, self.base, self.cfg, FakeVLM())
                rebuilt = s.rebuild(session, Path(source['output']), self.cfg, {'p1':'kitchen'})
                self.assertTrue(rebuilt['cache_only'])
                self.assertEqual(rebuilt['api_calls'], 0)
                out=Path(rebuilt['output'])
                self.assertTrue((out/'zone_review.png').exists())
                self.assertTrue((out/'zone_review.pdf').read_bytes().startswith(b'%PDF'))
                self.assertTrue((out/'merged_landmarks.md').exists())
                graph=json.loads((out/'house_graph_candidate.json').read_text())
                self.assertEqual(graph['places'], self.base['places'])
                self.assertEqual(graph['labeling']['room_votes']['p1']['assigned_zone'], 'kitchen')
                plain=Image.open(out/'map_labeled.png').copy()
                s.render_map(out,graph,True)
                circles=Image.open(out/'map_labeled.png').copy()
                self.assertIsNotNone(ImageChops.difference(plain,circles).getbbox())
                snapshot=next((Path(source['output'])/'responses').glob('*.json'))
                snapshot.unlink()
                before=list((session/'labels/rebuilds').iterdir())
                with self.assertRaisesRegex(ValueError, 'API_FORBIDDEN'):
                    s.rebuild(session,Path(source['output']),self.cfg)
                self.assertEqual(list((session/'labels/rebuilds').iterdir()),before)


class Publish(unittest.TestCase):
    """The known-limit WARN and pi/tools/publish_s6_labels.py, on temp folders only (never ~/robot_state)."""

    def candidate(self, live):
        cand = json.loads(json.dumps(live))
        cand['version'] += 1
        cand['zones'] = [{'id': 'z1', 'name': 'living room', 'places': ['p1', 'p2'], 'source': 'votes_and_overrides'}]
        cand['landmarks'] = [{'id': 's6l001', 'label': 'couch', 'kind': 'fixed', 'x_mm': 500, 'y_mm': 500,
                              'seen_from': ['p1', 'p2'], 'source': 'vlm', 'conf': 0.7, 'uncertainty_mm': 400,
                              'position_method': 'triangulated', 'low_confidence': False}]
        cand['edges'] = live['edges'] + [{'kind': 'contains', 'from': 'z1', 'to': 'p1'},
                                         {'kind': 'sees', 'from': 'p1', 'to': 's6l001', 'bearing_deg': 0, 'dist_mm': 500}]
        cand['labeling'] = {'synthetic': False, 'publishable': False, 'review_required': True, 'unpositioned': [],
                            'room_votes': {p: {'review': False, 'room': 'living room'} for p in ('p1', 'p2')}}
        return cand

    def setup_dirs(self, tmp, cand_edit=None):
        live = base_graph()
        live['edges'] = [{'kind': 'trail', 'from': 'p1', 'to': 'p2', 'polyline': [[0, 0], [0, 1000]]}]
        state, run = Path(tmp) / 'state', Path(tmp) / 'run'
        state.mkdir(); run.mkdir()
        (state / 'house_graph.json').write_text(json.dumps(live))
        (state / 'map.json').write_text('{}')
        cand = self.candidate(live)
        if cand_edit:
            cand_edit(cand)
        (run / 'house_graph_candidate.json').write_text(json.dumps(cand))
        (run / 'source_graph.json').write_text(json.dumps(live))
        return live, state, run

    def publish(self, tmp, state, run, *extra):
        from tools import publish_s6_labels as pub
        with patch.object(pub, 'robotd_running', return_value=[]), \
             patch.object(pub, 'check', return_value=[('key landmark uncertainty', False)]), \
             patch.object(pub, 'verdicts', return_value=[('WARN', 'key landmark uncertainty')]), \
             contextlib.redirect_stdout(io.StringIO()) as out:
            code = pub.main([str(run), '--state-dir', str(state), '--backups', str(Path(tmp) / 'backups'), *extra])
        return code, out.getvalue()

    def test_known_limit_warns_only_for_its_session(self):
        from tools.check_s6_labels import verdicts
        crit = {'known_limits': {'20261113-090000': ['key landmark uncertainty']}}
        results = [('landmark couch', True), ('key landmark uncertainty', False), ('real provenance', False)]
        self.assertEqual(verdicts(results, crit, '20261113-090000'),
                         [('PASS', 'landmark couch'), ('WARN', 'key landmark uncertainty'), ('FAIL', 'real provenance')])
        self.assertEqual(verdicts(results, crit, 'other')[1], ('FAIL', 'key landmark uncertainty'))
        self.assertEqual(verdicts(results, {}, '20261113-090000')[1], ('FAIL', 'key landmark uncertainty'))

    def test_publish_writes_semantics_and_backs_up(self):
        with tempfile.TemporaryDirectory() as tmp:
            live, state, run = self.setup_dirs(tmp)
            code, out = self.publish(tmp, state, run, '--dry-run')
            self.assertEqual(code, 0, out)
            self.assertEqual(json.loads((state / 'house_graph.json').read_text()), live)
            self.assertFalse((Path(tmp) / 'backups').exists())
            code, out = self.publish(tmp, state, run)
            self.assertEqual(code, 0, out)
            g = json.loads((state / 'house_graph.json').read_text())
            self.assertEqual(g['version'], live['version'] + 1)
            for k in ('places', 'tags', 'session', 'frame', 'schema'):
                self.assertEqual(g[k], live[k])
            self.assertEqual([e for e in g['edges'] if e['kind'] == 'trail'], live['edges'])
            self.assertEqual(len(g['zones']), 1); self.assertEqual(len(g['landmarks']), 1)
            self.assertEqual(g['labeling']['published']['warn'], ['key landmark uncertainty'])
            backups = list((Path(tmp) / 'backups').iterdir())
            self.assertEqual(len(backups), 1)
            self.assertTrue(backups[0].name.endswith('-before-s6-publish'))
            self.assertEqual(json.loads((backups[0] / 'house_graph.json').read_text()), live)
            # A second publish is refused: the live graph has semantics now and the source no longer matches.
            code, out = self.publish(tmp, state, run)
            self.assertEqual(code, 1); self.assertIn('REFUSED', out)

    def test_publish_refusals(self):
        edits = {'places changed': lambda c: c['places'][0]['pose'].__setitem__(0, 5),
                 'synthetic': lambda c: c['labeling'].__setitem__('synthetic', True),
                 'trail changed': lambda c: c['edges'].pop(0),
                 'version': lambda c: c.__setitem__('version', 9)}
        for why, edit in edits.items():
            with self.subTest(why), tempfile.TemporaryDirectory() as tmp:
                live, state, run = self.setup_dirs(tmp, edit)
                code, out = self.publish(tmp, state, run)
                self.assertEqual(code, 1, out)
                self.assertEqual(json.loads((state / 'house_graph.json').read_text()), live)
                self.assertFalse((Path(tmp) / 'backups').exists())

    def test_publish_refuses_while_robotd_runs(self):
        from tools import publish_s6_labels as pub
        with tempfile.TemporaryDirectory() as tmp:
            live, state, run = self.setup_dirs(tmp)
            with patch.object(pub, 'robotd_running', return_value=['123']), self.assertRaises(SystemExit):
                pub.main([str(run), '--state-dir', str(state), '--backups', str(Path(tmp) / 'backups')])
            self.assertEqual(json.loads((state / 'house_graph.json').read_text()), live)

    def corrected_dirs(self, tmp, source_edit=None, cand_edit=None):
        """A live graph, its corrected source (moved places, pose_raw = live poses) and a candidate on that source."""
        live, state, run = self.setup_dirs(tmp)
        source = json.loads(json.dumps(live))
        for p in source['places']:
            p['pose_raw'] = list(p['pose'])
            p['pose'] = [p['pose'][0] + 30, p['pose'][1] - 40, p['pose'][2]]
        source['edges'] = [{'kind': 'trail', 'from': 'p1', 'to': 'p2', 'polyline': [[30, -40], [30, 960]]}]
        source['anchor_sessions'] = []
        source['correction'] = {'session': live['session'], 'file': 'correction/correction.json'}
        if source_edit:
            source_edit(source)
        cand = self.candidate(source)
        cand['edges'] = source['edges'] + [e for e in cand['edges'] if e['kind'] in ('sees', 'contains')]
        if cand_edit:
            cand_edit(cand)
        (run / 'source_graph.json').write_text(json.dumps(source))
        (run / 'house_graph_candidate.json').write_text(json.dumps(cand))
        return live, source, state, run

    def test_corrected_candidate_needs_replace_places(self):
        with tempfile.TemporaryDirectory() as tmp:
            live, source, state, run = self.corrected_dirs(tmp)
            code, out = self.publish(tmp, state, run)
            self.assertEqual(code, 1, out); self.assertIn('REFUSED', out)
            self.assertEqual(json.loads((state / 'house_graph.json').read_text()), live)
            code, out = self.publish(tmp, state, run, '--replace-places')
            self.assertEqual(code, 0, out)
            g = json.loads((state / 'house_graph.json').read_text())
            self.assertEqual(g['version'], live['version'] + 1)
            self.assertEqual(g['places'], source['places'])
            self.assertEqual(g['correction'], source['correction'])
            self.assertEqual([e for e in g['edges'] if e['kind'] == 'trail'], source['edges'])
            self.assertEqual(len(g['zones']), 1); self.assertEqual(len(g['landmarks']), 1)
            rp = g['labeling']['published']['replace_places']
            self.assertEqual(rp['replaced_version'], live['version'])
            self.assertEqual(rp['shift_mm'], {p['id']: 50 for p in live['places']})
            backups = list((Path(tmp) / 'backups').iterdir())
            self.assertEqual(json.loads((backups[0] / 'house_graph.json').read_text()), live)

    def test_replace_places_refusals(self):
        cases = {'other session': (lambda s: s.__setitem__('session', 'other'), None),
                 'no correction': (lambda s: s.pop('correction'), None),
                 'pose_raw not live': (lambda s: s['places'][0]['pose_raw'].__setitem__(0, 7), None),
                 'place ids': (lambda s: s['places'].pop(), None),
                 'candidate moved a place': (None, lambda c: c['places'][0]['pose'].__setitem__(0, 9))}
        for why, (src_edit, cand_edit) in cases.items():
            with self.subTest(why), tempfile.TemporaryDirectory() as tmp:
                live, _, state, run = self.corrected_dirs(tmp, src_edit, cand_edit)
                code, out = self.publish(tmp, state, run, '--replace-places')
                self.assertEqual(code, 1, out)
                self.assertEqual(json.loads((state / 'house_graph.json').read_text()), live)
                self.assertFalse((Path(tmp) / 'backups').exists())


class CorrectedSession(unittest.TestCase):
    def test_corrected_candidate_ignores_foreign_live_graph_and_overrides(self):
        from tools import label_session
        source = Path.home() / 'maps/20261115-090100'
        if not (source / 'correction/correction.json').exists():
            self.skipTest('new corrected recording unavailable')
        base = label_session.corrected_graph(source)
        self.assertEqual(len(base['places']), 15)
        self.assertEqual(base['correction']['session'], source.name)
        self.assertTrue(all('pose_raw' in f for p in base['places'] for f in p['frames']))
        self.assertEqual(base['zones'], [])
        self.assertEqual(base['landmarks'], [])
        with tempfile.TemporaryDirectory() as tmp:
            fixture = Path(tmp) / source.name
            fixture.mkdir()
            shutil.copytree(source / 'panoramas', fixture / 'panoramas')
            with patch('urllib.request.urlopen', side_effect=AssertionError('network forbidden')):
                result = s.run(fixture, base, s.load_config(), FakeVLM())
            self.assertEqual(result['usage']['attempts'], 90)
            self.assertEqual(result['usage']['failed_frames'], 0)
            candidate = json.loads((Path(result['output']) / 'house_graph_candidate.json').read_text())
            self.assertEqual(candidate['places'][0]['pose'], base['places'][0]['pose'])
            self.assertTrue(candidate['labeling']['synthetic'])
        # An explicit foreign graph is never read on the corrected path.
        with patch('urllib.request.urlopen', side_effect=AssertionError('network forbidden')):
            with contextlib.redirect_stdout(io.StringIO()) as output:
                self.assertEqual(label_session.main(['run', source.name, '--corrected',
                    '--graph', '/nonexistent/foreign_graph.json', '--dry-run']), 0)
        self.assertEqual(json.loads(output.getvalue())['frames'], 90)

    def test_explicit_current_session_overrides_apply(self):
        from tools import label_session
        if not (Path.home() / 'maps/20261115-090100/correction/correction.json').exists():
            self.skipTest('new corrected recording unavailable')
        with contextlib.redirect_stderr(io.StringIO()):
            self.assertEqual(label_session.main(['run', '20261115-090100', '--corrected',
                '--dry-run', '--zone-overrides', str(s.CONFIG.parent / 'label_zones.yaml')]), 0)

    def test_corrected_artifacts_must_match_recording(self):
        from tools import label_session
        source = Path.home() / 'maps/20261115-090100'
        if not (source / 'correction/correction.json').exists():
            self.skipTest('new corrected recording unavailable')
        with tempfile.TemporaryDirectory() as tmp:
            fixture = Path(tmp) / source.name
            fixture.mkdir()
            shutil.copyfile(source / 'house_graph.json', fixture / 'house_graph.json')
            (fixture / 'correction').mkdir()
            for name in ('correction.json', 'places_corrected.jsonl', 'trail_corrected.jsonl'):
                shutil.copyfile(source / 'correction' / name, fixture / 'correction' / name)
            path = fixture / 'correction/correction.json'
            report = json.loads(path.read_text())
            report['session'] = 'foreign'
            path.write_text(json.dumps(report))
            with self.assertRaisesRegex(ValueError, 'correction_session_mismatch'):
                label_session.corrected_graph(fixture)
            report['session'] = source.name
            path.write_text(json.dumps(report))
            path = fixture / 'correction/places_corrected.jsonl'
            places = [json.loads(line) for line in path.read_text().splitlines()]
            places[0]['frames'][0].pop('pose_raw')
            path.write_text('\n'.join(json.dumps(p) for p in places))
            with self.assertRaisesRegex(ValueError, 'incomplete_corrected_poses'):
                label_session.corrected_graph(fixture)


if __name__ == '__main__':
    unittest.main()
