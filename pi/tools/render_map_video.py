#!/usr/bin/env python3
"""Render offline presentation PNG layers from a candidate or a published graph, without changing review artifacts.

A reviewed graph (graph['review'] set, ~/robot_state/house_graph.json from v12) draws only the landmarks the review
kept or renamed, as navigation uses them; --all-landmarks draws every recorded one. layout() and zone_areas() are the
map transform and zone colours that render_route.py and render_rays.py share."""
import argparse
import hashlib
import json
import math
from pathlib import Path
import sys

from PIL import Image, ImageColor, ImageDraw, ImageFont
import yaml

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from robot.labeling import landmark_zone, load_config, normalize, uncertainty_limit

CONFIG = Path(__file__).resolve().parents[1] / 'config/map_video.yaml'
FRAME_NAMES = ('01_trail.png', '02_panoramas.png', '03_landmarks.png',
               '03b_all_landmarks.png', '04_zones.png',
               '04_zones_transparent.png')


def hull(points):
    """Monotonic convex hull, including the circular padding around each place."""
    points = sorted(set(points))
    def cross(a, b, c):
        return (b[0]-a[0])*(c[1]-a[1]) - (b[1]-a[1])*(c[0]-a[0])
    halves = []
    for ordered in (points, points[::-1]):
        half = []
        for p in ordered:
            while len(half) >= 2 and cross(half[-2], half[-1], p) <= 0:
                half.pop()
            half.append(p)
        halves.append(half[:-1])
    return halves[0] + halves[1]


def overlaps(a, b):
    return a[0] < b[2] and a[2] > b[0] and a[1] < b[3] and a[3] > b[1]


def reviewed(graph, all_landmarks=False):
    """(graph, review counts). A reviewed graph (pi/tools/landmark_review.py, published: graph['review']) keeps only
    the landmarks the review left in use, as navigation does (navigation.KEPT); a candidate is returned unchanged."""
    if all_landmarks or not graph.get('review'):
        return graph, None
    from robot.navigation import KEPT
    kept = [l for l in graph['landmarks'] if l.get('review') in KEPT]
    return {**graph, 'landmarks': kept}, {'kept': len(kept), 'hidden': len(graph['landmarks']) - len(kept),
                                          'graph_version': graph.get('version')}


def layout(graph, cfg, focus=None, size=None):
    """The map transform shared by every map render (render_route.py, render_rays.py): the zone polygons and
    xy(point mm) -> pixels. focus: [(x, y) mm] to fit instead of the whole graph (a zoomed view, same orientation).
    size: (w, h) of the area to fit, default the configured frame."""
    width, height = size or (cfg['width'], cfg['height'])
    places = {p['id']: p for p in graph['places']}
    points = [p['pose'][:2] for p in graph['places']]
    points += [[l['x_mm'], l['y_mm']] for l in graph['landmarks']]
    points += [[t['x_mm'], t['y_mm']] for t in graph.get('tags', [])]
    for edge in graph['edges']:
        if edge['kind'] == 'trail':
            points += [p[:2] for p in edge.get('polyline', [])]
    polygons = []
    for zone in graph['zones']:
        members = [places[p]['pose'][:2] for p in zone['places']]
        if not members:
            continue
        padded = [(x + cfg['zone_padding_mm'] * math.cos(a * math.pi / 12),
                   y + cfg['zone_padding_mm'] * math.sin(a * math.pi / 12))
                  for x, y in members for a in range(24)]
        points += padded
        center = [sum(p[i] for p in members)/len(members) for i in range(2)]
        polygons.append((zone['name'], hull(padded), center))
    if focus:
        points = [list(p) for p in focus]
    if not points:
        raise ValueError('empty_graph')
    def orient(p):
        return (p[1], p[0]) if cfg['rotate_clockwise'] else (p[0], -p[1])
    oriented = [orient(p) for p in points]
    low = [min(p[i] for p in oriented) for i in range(2)]
    high = [max(p[i] for p in oriented) for i in range(2)]
    margin = cfg['margin_px']
    scale = min((width-2*margin)/max(high[0]-low[0], 1),
                (height-2*margin)/max(high[1]-low[1], 1))
    offset = [((width, height)[i]-(high[i]-low[i])*scale)/2 for i in range(2)]
    def xy(p):
        q = orient(p)
        return tuple(offset[i] + (q[i]-low[i])*scale for i in range(2))
    return {'xy': xy, 'scale': scale, 'low': low, 'high': high, 'polygons': polygons, 'places': places}


def zone_areas(size, polygons, xy, cfg):
    """The translucent zone fills and outlines, one RGBA layer."""
    areas = Image.new('RGBA', size)
    area_draw = ImageDraw.Draw(areas)
    for name, polygon, _ in polygons:
        color = ImageColor.getrgb(cfg['zone_colors'].get(name, '#bbbbbb'))
        area_draw.polygon([xy(p) for p in polygon], fill=(*color, cfg['zone_alpha']))
        area_draw.line([xy(p) for p in polygon+[polygon[0]]], fill=(*color, 100), width=2)
    return areas


def font(px):
    return ImageFont.truetype('DejaVuSans.ttf', px)


def render(graph, output, cfg):
    width, height = cfg['width'], cfg['height']
    size = (width, height)
    semantic_cfg = load_config()
    zone_names = {z['id']: z['name'] for z in graph['zones']}
    view = layout(graph, cfg)
    xy, scale, low, high = view['xy'], view['scale'], view['low'], view['high']
    polygons, places = view['polygons'], view['places']
    margin = cfg['margin_px']
    text_layer = Image.new('RGBA', size)
    draw = ImageDraw.Draw(text_layer)
    # Text must clear landmark dots as well as other text.
    marker_points = [xy([l['x_mm'], l['y_mm']]) for l in graph['landmarks']]
    marker_points += [xy([t['x_mm'], t['y_mm']]) for t in graph.get('tags', []) if t['id'] == 10]
    occupied = [(x-7, y-7, x+7, y+7) for x, y in marker_points]
    occupied += [(margin-10, height-70, margin+max(1000*scale, 80)+30, height-15)]
    labels = []
    def label(text, center, color, px, kind):
        text = text.replace('?', '')
        f = font(px)
        box = draw.textbbox((0, 0), text, font=f)
        w, h = box[2]-box[0], box[3]-box[1]
        # Search rings of possible positions, keeping all labels inside the canvas.
        for radius in range(24 if kind in ('landmark', 'secondary') else 0, max(size), 12):
            angles = range(0, 360, 30) if radius else (0,)
            for angle in angles:
                a = math.radians(angle)
                x = center[0] + radius*math.cos(a) - w/2
                y = center[1] + radius*math.sin(a) - h/2
                rect = (x-8, y-5, x+w+8, y+h+5)
                if (rect[0] < 24 or rect[1] < 24 or rect[2] > width-24 or rect[3] > height-24
                        or any(overlaps(rect, old) for old in occupied)):
                    continue
                occupied.append(rect)
                labels.append({'text': text, 'box': rect, 'kind': kind})
                if kind in ('landmark', 'secondary') and radius > 30:
                    draw.line((center, (x+w/2, y+h/2)), fill=(192, 206, 222, 130), width=1)
                draw.text((x-box[0], y-box[1]), text, font=f, fill=color,
                          stroke_width=2, stroke_fill=(17, 20, 24, 210))
                return
        raise ValueError('cannot_place_label: ' + text)
    # Reserve zone labels before placing landmark labels, reused unchanged in all frames.
    for name, polygon, center in polygons:
        label(name, xy(center), cfg['zone_colors'].get(name, '#bbbbbb'), cfg['zone_font_px'], 'zone')
    zone_text = text_layer.copy()
    text_layer = Image.new('RGBA', size)
    draw = ImageDraw.Draw(text_layer)
    selected, omitted, used = [], [], set()
    for spec in cfg['landmarks']:
        aliases = {normalize(a, semantic_cfg) for a in spec['aliases']}
        candidates = [l for l in graph['landmarks'] if l.get('low_confidence') is False
                      and 0 <= l['uncertainty_mm'] <= uncertainty_limit()
                      and normalize(l['label'], semantic_cfg) in aliases and l['id'] not in used
                      and (not spec.get('zone') or zone_names.get(landmark_zone(graph, l)) == spec['zone'])]
        if not candidates:
            omitted.append(spec['label'])
            continue
        item = min(candidates, key=lambda l: (l['uncertainty_mm'], -l.get('conf', 0), l['id']))
        used.add(item['id'])
        selected.append({'id': item['id'], 'label': spec['label'], 'point': xy([item['x_mm'], item['y_mm']])})
    home = next((t for t in graph.get('tags', []) if t['id'] == 10), None)
    if home:
        label('home', xy([home['x_mm'], home['y_mm']]), '#ffffff', cfg['landmark_font_px'], 'landmark')
    for item in selected:
        label(item['label'], item['point'], '#edf3fa', cfg['landmark_font_px'], 'landmark')
    landmark_text = text_layer
    text_layer = Image.new('RGBA', size)
    draw = ImageDraw.Draw(text_layer)
    secondary = []
    for item in sorted(graph['landmarks'], key=lambda l: l['id']):
        if item['id'] in used:
            continue
        point = xy([item['x_mm'], item['y_mm']])
        low_confidence = item.get('low_confidence') is True
        secondary.append({'id': item['id'], 'label': item['label'], 'point': point,
                          'low_confidence': low_confidence,
                          'marker': 'hollow' if low_confidence else 'solid'})
        label(item['label'], point, '#a6b4c4' if low_confidence else '#c9d4df',
              cfg['secondary_font_px'], 'secondary')
        labels[-1]['landmark_id'] = item['id']
    secondary_text = text_layer
    output = Path(output)
    output.mkdir(parents=True, exist_ok=True)
    for index, name in enumerate(FRAME_NAMES):
        stage = (1, 2, 3, 4, 5, 5)[index]
        image = Image.new('RGBA', size, (0, 0, 0, 0) if index == 5 else cfg['background'])
        if stage >= 5:
            image = Image.alpha_composite(image, zone_areas(size, polygons, xy, cfg))
        ink = Image.new('RGBA', size)
        d = ImageDraw.Draw(ink)
        for edge in graph['edges']:
            if edge['kind'] == 'trail' and len(edge.get('polyline', [])) > 1:
                d.line([xy(p) for p in edge['polyline']], fill=(176, 191, 205, 65), width=1)
        if stage >= 2:
            for place in places.values():
                x, y = xy(place['pose'])
                d.ellipse((x-4, y-4, x+4, y+4), outline=(218, 228, 240, 170), width=1)
        if stage >= 3:
            for item in selected:
                x, y = item['point']
                d.ellipse((x-4, y-4, x+4, y+4), fill='#f1f6fc')
            if home:
                x, y = xy([home['x_mm'], home['y_mm']])
                d.ellipse((x-5, y-5, x+5, y+5), fill='#ffffff')
        if stage >= 4:
            for item in secondary:
                x, y = item['point']
                bounds = (x-2, y-2, x+2, y+2)
                if item['low_confidence']:
                    d.ellipse(bounds, outline='#a6b4c4', width=1)
                else:
                    d.ellipse(bounds, fill='#c9d4df')
        x, y = margin, height-48
        d.line((x, y, x+1000*scale, y), fill='#e2e8f0', width=3)
        for xx in (x, x+1000*scale):
            d.line((xx, y-5, xx, y+5), fill='#e2e8f0', width=2)
        d.text((x, y-34), '1 m', font=font(22), fill='#e2e8f0')
        image = Image.alpha_composite(image, ink)
        if stage >= 3:
            image = Image.alpha_composite(image, landmark_text)
        if stage >= 4:
            image = Image.alpha_composite(image, secondary_text)
        if stage >= 5:
            image = Image.alpha_composite(image, zone_text)
        image.save(output/name)
    report = {'frames': [str(output/name) for name in FRAME_NAMES], 'size': size,
              'bounds_oriented_mm': [low, high], 'pixels_per_mm': scale,
              'selected_landmarks': selected, 'secondary_landmarks': secondary,
              'secondary_font_px': cfg['secondary_font_px'], 'omitted_without_high_confidence_match': omitted,
              'labels': labels, 'rotation_clockwise': cfg['rotate_clockwise'], 'api_calls': 0}
    (output/'report.json').write_text(json.dumps(report, indent=2)+'\n')
    return report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('candidate', type=Path,
                        help='a house_graph_candidate.json, or a published graph such as ~/robot_state/house_graph.json '
                             '(read only)')
    parser.add_argument('--output-name', default=None,
                        help='New subfolder directly under session labels; existing outputs are preserved. Default '
                             'video, or video_v<version> for a reviewed graph')
    parser.add_argument('--out', type=Path, help='a new folder anywhere instead of the session labels folder')
    parser.add_argument('--all-landmarks', action='store_true',
                        help='a reviewed graph: also draw the excluded, merged-away and undecided landmarks')
    parser.add_argument('--config', type=Path, default=CONFIG)
    args = parser.parse_args()
    raw = json.loads(args.candidate.read_text())
    graph, review = reviewed(raw, args.all_landmarks)
    if args.out:
        output = args.out.expanduser()
    else:
        # Locate the recorded session without reading any live state.
        from robot.mapping import find_session
        session = find_session(graph['session'])
        if session is None:
            parser.error('session_not_found')
        name = args.output_name or (f"video_v{raw.get('version')}" if review else 'video')
        if name in ('', '.', '..') or Path(name).name != name:
            parser.error('output_name_must_be_one_folder_name')
        output = Path(session)/'labels'/name
        if (Path(session)/'labels').is_symlink():
            parser.error('labels_directory_must_not_be_symlink')
    if output.exists():
        parser.error(f'{output} already exists; preserve existing outputs')
    report = render(graph, output, yaml.safe_load(args.config.read_text()))
    report['candidate'] = str(args.candidate.resolve())
    report['candidate_sha256'] = hashlib.sha256(args.candidate.read_bytes()).hexdigest()
    report['review'] = review
    (output/'report.json').write_text(json.dumps(report, indent=2)+'\n')
    print(json.dumps(report, indent=2))


if __name__ == '__main__':
    main()
