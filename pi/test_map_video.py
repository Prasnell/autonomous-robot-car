"""Offline rendering, duplicate removal and per-label acceptance. No hardware or network."""
from pathlib import Path
import tempfile
import unittest

from PIL import Image, ImageChops
import yaml

from robot import labeling
from tools import check_s6_labels, render_map_video


def landmark(id_, label, x, low=False, uncertainty=400):
    return dict(id=id_, label=label, x_mm=x, y_mm=0, low_confidence=low,
                uncertainty_mm=uncertainty, position_method='triangulated', conf=.2 if low else .7)


def graph_fixture():
    return dict(schema='house-graph/1', frame='home_tag', session='fixture',
                places=[dict(id='p1', pose=[0, 0, 0]), dict(id='p2', pose=[6000, 0, 0])],
                zones=[dict(id='z1', name='living room', places=['p1']),
                       dict(id='z2', name='family area', places=['p2'])],
                tags=[dict(id=10, x_mm=0, y_mm=0)],
                edges=[dict(kind='trail', polyline=[[0, 0], [6000, 0]])],
                labeling=dict(synthetic=False, unpositioned=[], fallbacks=[],
                              room_votes={p: dict(room='living room', review=False) for p in ['p1', 'p2']}),
                landmarks=[landmark('a', 'couch', 0), landmark('b', 'couch', 6000)])


class Video(unittest.TestCase):
    def test_six_full_size_frames_fixed_layout_and_no_overlapping_labels(self):
        graph = graph_fixture()
        cfg = yaml.safe_load(render_map_video.CONFIG.read_text())
        with tempfile.TemporaryDirectory() as tmp:
            report = render_map_video.render(graph, Path(tmp), cfg)
            frames = sorted(Path(tmp).glob('*.png'))
            self.assertEqual(len(frames), 6)
            for path in frames:
                with Image.open(path) as image:
                    self.assertEqual(image.size, (1920, 1080))
            with Image.open(Path(tmp)/'04_zones_transparent.png') as image:
                self.assertEqual(image.mode, 'RGBA')
                self.assertEqual(image.getpixel((0, 0))[3], 0)
            with Image.open(Path(tmp)/'04_zones.png') as image:
                self.assertEqual(image.getpixel((0, 0))[:3], (17, 20, 24))
            labels = report['labels']
            for i, label in enumerate(labels):
                self.assertNotIn('?', label['text'])
                for other in labels[i+1:]:
                    self.assertFalse(render_map_video.overlaps(label['box'], other['box']))
            self.assertEqual({l['id'] for l in report['selected_landmarks']}, {'a', 'b'})

    def test_secondary_layer_keeps_every_instance_and_low_confidence_hollow(self):
        graph = graph_fixture()
        graph['landmarks'] += [landmark('small', 'subwoofer', 2200, True, 2500),
                               landmark('other', 'cabinet', 3400),
                               landmark('extra', 'couch', 4500, True, 1500)]
        cfg = yaml.safe_load(render_map_video.CONFIG.read_text())
        with tempfile.TemporaryDirectory() as tmp:
            output = Path(tmp)
            report = render_map_video.render(graph, output, cfg)
            primary = {l['id'] for l in report['selected_landmarks']}
            secondary = {l['id'] for l in report['secondary_landmarks']}
            self.assertFalse(primary & secondary)
            self.assertEqual(primary | secondary, {l['id'] for l in graph['landmarks']})
            self.assertLess(report['secondary_font_px'], cfg['landmark_font_px'])
            labels = report['labels']
            for i, item in enumerate(labels):
                for other in labels[i+1:]:
                    self.assertFalse(render_map_video.overlaps(item['box'], other['box']))
            early = Image.open(output/'03_landmarks.png').convert('RGB')
            all_ = Image.open(output/'03b_all_landmarks.png').convert('RGB')
            self.assertIsNotNone(ImageChops.difference(early, all_).getbbox())
            for item in report['secondary_landmarks']:
                x, y = map(int, item['point'])
                if item['low_confidence']:
                    self.assertEqual(item['marker'], 'hollow')
                    self.assertEqual(all_.getpixel((x, y)), early.getpixel((x, y)))
                    self.assertNotEqual(all_.getpixel((x+2, y)), early.getpixel((x+2, y)))
                else:
                    self.assertEqual(item['marker'], 'solid')
                    self.assertNotEqual(all_.getpixel((x, y)), early.getpixel((x, y)))
            # Secondary glyph colors survive unchanged above both final backgrounds.
            secondary_labels = [l for l in labels if l['kind']=='secondary']
            for name in ('04_zones.png', '04_zones_transparent.png'):
                with Image.open(output/name) as image:
                    for item in secondary_labels:
                        bounds = tuple(map(int, item['box']))
                        colors = {(166, 180, 196), (201, 212, 223)}
                        expected = sum(p in colors for p in all_.crop(bounds).getdata())
                        actual = sum(p[:3] in colors for p in image.crop(bounds).getdata())
                        self.assertGreater(expected, 0)
                        self.assertEqual(actual, expected)

    def test_duplicate_radius_zone_synonyms_and_distinct_objects(self):
        graph = graph_fixture()
        graph['places'].append(dict(id='p3', pose=[20000, 0, 0]))
        graph['zones'].append(dict(id='z3', name='kitchen', places=['p3']))
        graph['landmarks'].append(landmark('distant', 'sofa', 20000, True, 500))
        graph['landmarks'] += [landmark('radius', 'sofa', 3200, True, 3500),
                               landmark('zone', 'couch', 2000, True, 100),
                               landmark('unmatched', 'television', 1000, True, 2500)]
        graph['edges'] += [dict(kind='sees', to='zone', **{'from': 'p1'})]
        dropped = labeling.deduplicate_landmarks(graph, labeling.load_config())
        self.assertEqual({d['id'] for d in dropped}, {'radius', 'zone'})
        self.assertEqual(next(d for d in dropped if d['id']=='radius')['duplicate_of'], 'b')
        self.assertEqual(next(d for d in dropped if d['id']=='zone')['duplicate_of'], 'a')
        self.assertEqual({l['id'] for l in graph['landmarks']}, {'a', 'b', 'distant', 'unmatched'})
        self.assertTrue(graph['landmarks'][-1]['low_confidence'])
        self.assertFalse(any(e.get('to')=='zone' for e in graph['edges']))

    def test_checker_one_good_entry_per_key_low_duplicates_do_not_fail(self):
        graph = graph_fixture()
        graph['landmarks'] += [landmark('low', 'sofa', 1000, True, 2500)]
        criteria = dict(required_labels=['couch'], landmark_uncertainty_mm=1000)
        self.assertTrue(dict(check_s6_labels.check(graph, criteria))['key landmark uncertainty'])
        for item in graph['landmarks']:
            item['low_confidence'] = True
        self.assertFalse(dict(check_s6_labels.check(graph, criteria))['key landmark uncertainty'])
        graph['landmarks'][0]['low_confidence'] = False
        graph['landmarks'][0]['uncertainty_mm'] = float('nan')
        self.assertFalse(dict(check_s6_labels.check(graph, criteria))['key landmark uncertainty'])
        graph['landmarks'][0]['uncertainty_mm'] = 400
        criteria['required_labels'].append('stairs')
        self.assertFalse(dict(check_s6_labels.check(graph, criteria))['key landmark uncertainty'])


if __name__ == '__main__':
    unittest.main()
