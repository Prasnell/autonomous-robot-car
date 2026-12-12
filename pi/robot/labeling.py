"""Offline semantic graph construction. Millimetres, home frame, CCW bearings.

Model points denote object features, not ground contacts. Height never supplies
measured range. Single-place range is an explicitly low-confidence prior.
"""
import copy
from collections import Counter, defaultdict
from datetime import datetime, timezone
import hashlib
import itertools
import json
import math
from pathlib import Path
import re
import time

import numpy as np
import yaml
from PIL import Image, ImageDraw, ImageFont

from .lens import Lens
from .tags import CAMERA_AHEAD_MM
from . import wheels
from .label_vlm import VLMError, request_settings

CONFIG = Path(__file__).resolve().parents[1] / 'config/labeling.yaml'
ROOMS = ('living room', 'hallway', 'family area', 'kitchen', 'unknown')


def load_config(path=CONFIG):
    return yaml.safe_load(Path(path).read_text())


def zone_definitions(cfg):
    zones = cfg.get('zones', [{'name': room} for room in ROOMS[:-1]])
    names = [z['name'] for z in zones]
    if (len(set(names)) != len(names) or any(not isinstance(n, str) or not n or n == 'unknown' for n in names)):
        raise ValueError('invalid_zone_names')
    parents = {z['name']: z.get('parent') for z in zones}
    for name in names:
        seen = {name}
        parent = parents[name]
        while parent is not None:
            if parent not in parents or parent in seen:
                raise ValueError('invalid_zone_parent')
            seen.add(parent)
            parent = parents[parent]
    if not set(ROOMS[:-1]).issubset(names):
        raise ValueError('missing_vlm_zones')
    return zones


def prompt(height_mm):
    return ('This image is from a small robot\'s camera, about ' + f'{height_mm / 10:g}' +
        ' cm above the floor, inside a house. The lens is wide-angle. '
        '1. Name the room: one of living room, hallway, family area, kitchen, or unknown. '
        '2. Point to up to 10 objects or features that would help someone recognize this exact spot later: '
        'furniture, appliances, musical instruments, doors, windows, stairs, wall art. '
        'Use the most specific name you can (for example "digital piano" rather than "table" or "desk"). '
        'For each, say "fixed" (rarely moves) or "movable" (chairs, stools, bags, ottomans). '
        'The answer should follow the json format: {"room": "<room>", "landmarks": '
        '[{"point": [y, x], "label": "<name>", "kind": "fixed" or "movable"}, ...]} '
        'The points are in [y, x] format normalized to 0-1000.')


def normalize(label, cfg):
    text = re.sub(r'\s+', ' ', label.lower().strip())
    text = re.sub(r'^(a|an|the) ', '', text)
    for canonical, members in cfg.get('merge_groups', {}).items():
        if text in members or text == canonical:
            return canonical
    text = cfg['synonyms'].get(text, text)
    # Conservative singularization; keep words such as stairs, glass and bass.
    if text.endswith('s') and not text.endswith(('ss', 'us', 'is', 'stairs')):
        if text.endswith(('tables', 'chairs', 'stools', 'doors', 'windows', 'bags', 'ottomans')):
            text = text[:-1]
    return text


def parse_response(raw):
    try:
        return _parse_response(raw)
    except (TypeError, AttributeError, KeyError, IndexError):
        raise ValueError("invalid_response_structure") from None


def response_summary(raw):
    """Raw wire shape and numeric usage only; no provider text or HTTP bodies."""
    if not isinstance(raw, dict):
        return {'top_level_type': type(raw).__name__, 'top_level_keys': [],
                'finish_reason': None, 'token_counts': {}}
    counts = {}
    for section in ('usageMetadata', 'usage'):
        usage = raw.get(section, {})
        if isinstance(usage, dict):
            counts.update({k: v for k, v in usage.items() if type(v) is int and v >= 0})
    candidates = raw.get('candidates')
    finish = candidates[0].get('finishReason') if isinstance(candidates, list) and candidates and isinstance(candidates[0], dict) else None
    return {'top_level_type': 'dict', 'top_level_keys': sorted(raw),
            'finish_reason': finish, 'status': raw.get('status'), 'token_counts': counts}


def token_counts(raw):
    counts = response_summary(raw)['token_counts']
    return {'prompt_tokens': counts.get('promptTokenCount', counts.get('total_input_tokens', 0)),
            'output_tokens': counts.get('candidatesTokenCount', counts.get('total_output_tokens', 0)),
            'thinking_tokens': counts.get('thoughtsTokenCount', counts.get('total_thought_tokens', 0))}


def max_tokens_response(raw):
    summary = response_summary(raw)
    return summary['finish_reason'] == 'MAX_TOKENS' or summary.get('status') in ('incomplete', 'requires_continuation')


def response_text(raw):
    """The model's answer text from either endpoint's reply (thoughts left out), code fences stripped. Raises
    ValueError for a cut-off or incomplete reply. Also used by pi/tools/ball_check.py."""
    if max_tokens_response(raw):
        raise ValueError('max_tokens')
    if 'candidates' in raw:
        candidates = raw['candidates']
        if not candidates or candidates[0].get('finishReason', 'STOP') != 'STOP':
            raise ValueError('missing_or_incomplete_candidate')
        text = ''.join(p.get('text', '') for p in candidates[0].get('content', {}).get('parts', [])
                       if not p.get('thought', False))
    else:
        if raw.get('status') != 'completed':
            raise ValueError('missing_or_incomplete_interaction')
        outputs = raw.get('outputs', [])
        for step in raw.get('steps', []):
            if step.get('type') == 'model_output':
                outputs = outputs + step.get('content', [])
        text = ''.join(p.get('text', '') for p in outputs if p.get('type') == 'text')
    return re.sub(r'^```(?:json)?\s*|\s*```$', '', text.strip())


def _parse_response(raw):
    data = json.loads(response_text(raw))
    if not isinstance(data, dict) or data.get('room') not in ROOMS:
        raise ValueError('invalid_room')
    items = data.get('landmarks')
    if not isinstance(items, list) or len(items) > 10:
        raise ValueError('invalid_landmarks')
    for item in items:
        if not isinstance(item, dict):
            raise ValueError('invalid_landmark')
        pt = item.get('point')
        if (not isinstance(pt, list) or len(pt) != 2 or
            any(type(v) not in (int, float) or not math.isfinite(v) or not 0 <= v <= 1000 for v in pt) or
            not isinstance(item.get('label'), str) or not item['label'].strip() or
            item.get('kind') not in ('fixed', 'movable')):
            raise ValueError('invalid_point_label_or_kind')
    return data


def ray(point, pose, lens):
    """Normalized [y,x] -> home-frame lens origin and horizontal unit ray."""
    y, x = point
    bearing = lens.bearing_deg(x * (lens.size[0] - 1) / 1000, y * (lens.size[1] - 1) / 1000)
    h = math.radians(pose[2])
    origin = np.array(pose[:2], float) + CAMERA_AHEAD_MM * np.array([math.cos(h), math.sin(h)])
    angle = h + math.radians(bearing)
    return origin, np.array([math.cos(angle), math.sin(angle)]), bearing


def cross2(a, b):
    return float(a[0] * b[1] - a[1] * b[0])


def triangulate(observations, cfg):
    """Least squares on rays, one weight per place. Reject weak/behind geometry.

    Uncertainty is a conservative major-axis proxy, not calibrated covariance.
    It includes bearing error, fit residual and a corrected-pose uncertainty floor.
    """
    if len({o['place'] for o in observations}) < 2:
        return None
    pairs = [(a, b) for a, b in itertools.combinations(observations, 2) if a['place'] != b['place']]
    if not any(np.linalg.norm(a['origin'] - b['origin']) >= cfg['min_baseline_mm'] and
               abs(cross2(a['direction'], b['direction'])) >= math.sin(math.radians(cfg['min_crossing_deg']))
               for a, b in pairs):
        return None
    counts = Counter(o['place'] for o in observations)
    matrices = [np.eye(2) - np.outer(o['direction'], o['direction']) for o in observations]
    A = sum(m / counts[o['place']] for m, o in zip(matrices, observations))
    if np.linalg.cond(A) > 1 / math.sin(math.radians(cfg['min_crossing_deg'])) ** 2:
        return None
    b = sum(m @ o['origin'] / counts[o['place']] for m, o in zip(matrices, observations))
    position = np.linalg.solve(A, b)
    ranges = [float((position - o['origin']) @ o['direction']) for o in observations]
    residuals = [float(np.linalg.norm(m @ (position - o['origin']))) for m, o in zip(matrices, observations)]
    if min(ranges) <= 0 or max(ranges) > cfg['max_range_mm'] or max(residuals) > cfg['association_mm']:
        return None
    sigma = math.hypot(cfg['pose_sigma_mm'], max(ranges) * math.tan(math.radians(cfg['bearing_sigma_deg'])))
    uncertainty = math.hypot(sigma, max(residuals)) / math.sqrt(float(np.linalg.eigvalsh(A)[0]))
    return position, uncertainty


def associate(rows, cfg):
    """Greedy same-label ray consensus; never assume a label identifies one object.

    Seed from cross-place intersections, grow inliers, then refit. Remaining rays
    from any place fall back to explicit low-confidence range priors.
    """
    remaining = list(rows)
    groups = []
    while len({r['place'] for r in remaining}) > 1:
        best = None
        for a, b in itertools.combinations(remaining, 2):
            fit = triangulate([a, b], cfg)
            if fit is None:
                continue
            pos = fit[0]
            inliers = [r for r in remaining if 0 < (pos-r['origin']) @ r['direction'] < cfg['max_range_mm'] and
                       abs(cross2(r['direction'], pos-r['origin'])) <= cfg['association_mm']]
            # Do not let repeated points from the same frame count as two objects.
            chosen = {}
            for r in inliers:
                key = r['file']
                error = abs(cross2(r['direction'], pos-r['origin']))
                if key not in chosen or error < chosen[key][0]:
                    chosen[key] = (error, r)
            inliers = [v[1] for v in chosen.values()]
            fitted = triangulate(inliers, cfg)
            score = (len({r['place'] for r in inliers}), len(inliers), -fitted[1]) if fitted else None
            if score is not None and (best is None or score > best[0]):
                best = (score, inliers, fitted)
        if best is None:
            break
        groups.append((best[1], best[2], 'triangulated'))
        used = {id(r) for r in best[1]}
        remaining = [r for r in remaining if id(r) not in used]
    if remaining:
        multiple_places = len({r['place'] for r in rows}) > 1
        method = 'geometry_fallback' if multiple_places else 'single_view_estimate'
        # Retain every rejected observation as a prior, then merge nearby hypotheses.
        groups.extend(([r], (r['origin'] + cfg['single_range_mm'] * r['direction'],
                              cfg['single_uncertainty_mm']), method) for r in remaining)
    return groups


def room_vote(rooms, expected, cfg):
    counts = Counter(rooms)
    ordered = counts.most_common()
    tie = len(ordered) > 1 and ordered[0][1] == ordered[1][1]
    winner, n = ordered[0] if ordered else ('unknown', 0)
    weak = n / expected + 1e-9 < cfg['room_min_share'] if expected else True
    accepted = not tie and not weak and winner != 'unknown'
    return {'votes': dict(counts), 'expected_frames': expected, 'failed_frames': expected - len(rooms),
            'tie': tie, 'weak_majority': weak, 'review': not accepted, 'room': winner if accepted else None}


def uncertainty_limit():
    criteria = yaml.safe_load((CONFIG.parent / 'exit_criteria.yaml').read_text())
    return criteria['s6_labels']['landmark_uncertainty_mm']


def zone_suggestion(items, vote, cfg):
    # Count each cue once per frame. This is a review suggestion, never a human override.
    labels = Counter(label for data in items for label in
                     {normalize(item['label'], cfg) for item in data['landmarks']})
    scores = {room: sum(labels[normalize(cue, cfg)] for cue in cues)
              for room, cues in cfg.get('zone_cues', {}).items()}
    maximum = max(scores.values(), default=0)
    winners = [room for room, score in scores.items() if maximum and score == maximum]
    if len(winners) == 1:
        return winners[0], scores, 'landmark_cues'
    return vote['room'], scores, 'clear_vote' if vote['room'] else 'ambiguous'


def merge_hypotheses(landmarks, cfg):
    """Merge same canonical labels within the distance gate, preserving every source.

    A reliable joint refit replaces priors. Otherwise use the most reliable existing
    position and expand uncertainty to cover merged hypotheses; never average a
    prior into a measured triangulation or silently discard its provenance.
    """
    while True:
        pair = next(((i, j) for i, a in enumerate(landmarks) for j, b in enumerate(landmarks)
                     if i < j and a['label'] == b['label'] and
                     np.linalg.norm(a['_pos'] - b['_pos']) <= cfg['merge_mm']), None)
        if pair is None:
            return landmarks
        i, j = pair
        a, b = landmarks[i], landmarks.pop(j)
        rows = a['_rows'] + b['_rows']
        fit = triangulate(rows, cfg)
        if fit is not None:
            pos, uncertainty = fit
            method = 'triangulated'
        else:
            chosen = min((a, b), key=lambda x: (x['position_method'] != 'triangulated', x['uncertainty_mm']))
            pos = chosen['_pos']
            uncertainty = max(x['uncertainty_mm'] + float(np.linalg.norm(x['_pos'] - pos)) for x in (a, b))
            method = chosen['position_method']
        landmarks[i] = {'label': a['label'], '_pos': pos, 'uncertainty_mm': float(uncertainty),
                        'position_method': method, '_rows': rows,
                        '_fallback': a['_fallback'] or b['_fallback']}


def build_graph(base, responses, cfg, lens, synthetic=False, zone_overrides=None):
    graph = copy.deepcopy(base)
    if graph.get('schema') != 'house-graph/1' or graph.get('frame') != 'home_tag':
        raise ValueError('requires_house_graph_1_home_tag')
    if graph['zones'] or graph['landmarks'] or any(e['kind'] in ('sees', 'contains') for e in graph['edges']):
        raise ValueError('base_already_has_semantics_review_required')
    zones = zone_definitions(cfg)
    zone_ids = {z['name']: f'z{i}' for i, z in enumerate(zones, 1)}
    overrides = zone_overrides or {}
    if set(overrides) - {p['id'] for p in graph['places']} or any(z not in zone_ids for z in overrides.values()):
        raise ValueError('invalid_place_or_zone_override')
    graph['version'] += 1
    graph['updated'] = datetime.now(timezone.utc).isoformat()
    graph['labeling'] = {'synthetic': synthetic, 'publishable': False,
                         'review_required': True, 'room_votes': {}, 'unpositioned': [], 'ignored': [],
                         'zone_overrides': overrides, 'fallbacks': []}
    observations = defaultdict(list)
    ignored = {normalize(label, cfg) for label in cfg.get('ignore_labels', [])}
    zone_for = {}
    for place in graph['places']:
        rooms, frame_data = [], []
        if place['frame'] != 'home':
            raise ValueError('relative_place_not_supported')
        for frame in place['frames']:
            data = responses.get(frame['file'])
            if data is None:
                continue
            rooms.append(data['room'])
            frame_data.append(data)
            for item in data['landmarks']:
                label = normalize(item['label'], cfg)
                if label in ignored:
                    graph['labeling']['ignored'].append({'label': item['label'], 'canonical': label,
                        'place': place['id'], 'file': frame['file'], 'point': item['point']})
                    continue
                origin, direction, bearing = ray(item['point'], frame['pose'], lens)
                observations[label].append({
                    'origin': origin, 'direction': direction, 'bearing_deg': bearing,
                    'place': place['id'], 'file': frame['file'], 'point': item['point'],
                    'kind': item['kind'], 'note': item['label']})
        vote = room_vote(rooms, len(place['frames']), cfg)
        suggestion, scores, reason = zone_suggestion(frame_data, vote, cfg)
        vote.update(suggested_zone=suggestion, cue_scores=scores, suggestion_source=reason,
                    override=overrides.get(place['id']))
        vote['assigned_zone'] = overrides.get(place['id'], vote['room'])
        vote['assignment_source'] = 'human_override' if place['id'] in overrides else 'clear_vote' if vote['room'] else None
        vote['review'] = vote['assigned_zone'] is None
        graph['labeling']['room_votes'][place['id']] = vote
        if vote['assigned_zone']:
            zone_for[place['id']] = zone_ids[vote['assigned_zone']]
    active_names = {graph['labeling']['room_votes'][p]['assigned_zone'] for p in zone_for}
    parents = {z['name']: z.get('parent') for z in zones}
    for name in list(active_names):
        while parents.get(name):
            name = parents[name]
            active_names.add(name)
    for definition in zones:
        room = definition['name']
        zid = zone_ids[room]
        places = [p for p, z in zone_for.items() if z == zid]
        if room in active_names:
            graph['zones'].append({'id': zid, 'name': room, 'places': places, 'source': 'votes_and_overrides'})
            if definition.get('parent'):
                graph['zones'][-1]['parent'] = zone_ids[definition['parent']]
            graph['edges'].extend({'kind': 'contains', 'from': zid, 'to': p} for p in places)
    landmarks = []
    for label, rows in sorted(observations.items()):
        for group, fit, method in associate(rows, cfg):
            pos, uncertainty = fit
            landmarks.append({'label': label, '_pos': pos, 'uncertainty_mm': float(uncertainty),
                'position_method': method, '_rows': group, '_fallback': method != 'triangulated'})
    landmarks = merge_hypotheses(landmarks, cfg)
    for index, landmark in enumerate(landmarks, 1):
        rows = landmark.pop('_rows')
        pos = landmark.pop('_pos')
        fallback = landmark.pop('_fallback')
        low = landmark['position_method'] != 'triangulated' or landmark['uncertainty_mm'] > uncertainty_limit()
        landmark.update(id=f's6l{index:03}', x_mm=float(pos[0]), y_mm=float(pos[1]),
            kind='movable' if any(r['kind'] == 'movable' for r in rows) else 'fixed',
            seen_from=sorted({r['place'] for r in rows}), source='synthetic_vlm' if synthetic else 'vlm',
            conf=0.2 if low else 0.7, low_confidence=low,
            source_frames=[{'file': r['file'], 'point': r['point'], 'place': r['place']} for r in rows],
            notes=sorted({r['note'] for r in rows}))
        if landmark['position_method'] != 'triangulated':
            landmark['range_prior_mm'] = cfg['single_range_mm']
            landmark['fallback_reason'] = 'single_place' if landmark['position_method'] == 'single_view_estimate' else 'unreliable_geometry'
        if fallback:
            graph['labeling']['fallbacks'].append({'id': landmark['id'], 'label': landmark['label'],
                'position_method': landmark['position_method'], 'source_frames': landmark['source_frames']})
        graph['landmarks'].append(landmark)
        zones = {zone_for.get(p) for p in landmark['seen_from']}
        if len(zones) == 1 and None not in zones:
            graph['edges'].append({'kind': 'contains', 'from': zones.pop(), 'to': landmark['id']})
        else:
            landmark['zone_review'] = True
        for r in rows:
            distance = float(np.linalg.norm(pos - r['origin']))
            graph['edges'].append({'kind': 'sees', 'from': r['place'], 'to': landmark['id'],
                'bearing_deg': r['bearing_deg'], 'dist_mm': distance, 'source_frame': r['file'],
                'distance_source': landmark['position_method'], 'estimated': True})
    graph['labeling']['dropped_duplicates'] = deduplicate_landmarks(graph, cfg)
    return graph


def landmark_zone(graph, landmark):
    """Use an accepted contains edge, otherwise the nearest reviewed panorama spot."""
    zones = {e['from'] for e in graph['edges']
             if e['kind'] == 'contains' and e['to'] == landmark['id']}
    if len(zones) == 1:
        return next(iter(zones))
    membership = {p: z['id'] for z in graph['zones'] for p in z['places']}
    places = [p for p in graph['places'] if p['id'] in membership]
    if not places:
        return None
    nearest = min(places, key=lambda p: math.hypot(
        p['pose'][0] - landmark['x_mm'], p['pose'][1] - landmark['y_mm']))
    return membership[nearest['id']]


def deduplicate_landmarks(graph, cfg):
    """Drop only low-confidence copies; preserve all high-confidence instances."""
    def label(item):
        name = normalize(item['label'], cfg)
        return next((group for group, aliases in cfg.get('merge_groups', {}).items()
                     if name in [normalize(a, cfg) for a in aliases]), name)
    high = [l for l in graph['landmarks'] if l.get('low_confidence') is False]
    dropped = []
    for low in graph['landmarks']:
        if low.get('low_confidence') is not True:
            continue
        matches = []
        for candidate in high:
            if label(low) != label(candidate):
                continue
            distance = math.hypot(low['x_mm'] - candidate['x_mm'], low['y_mm'] - candidate['y_mm'])
            zone = landmark_zone(graph, low)
            same_zone = zone is not None and zone == landmark_zone(graph, candidate)
            within_radius = distance <= low['uncertainty_mm']
            if same_zone or within_radius:
                matches.append((distance, candidate['id'], same_zone, within_radius))
        if matches:
            distance, duplicate_of, same_zone, within_radius = min(matches)
            dropped.append({'id': low['id'], 'label': low['label'], 'duplicate_of': duplicate_of,
                            'distance_mm': distance, 'same_zone': same_zone,
                            'within_uncertainty_radius': within_radius, 'landmark': copy.deepcopy(low)})
    ids = {d['id'] for d in dropped}
    graph['landmarks'] = [l for l in graph['landmarks'] if l['id'] not in ids]
    graph['edges'] = [e for e in graph['edges'] if e.get('to') not in ids and e.get('from') not in ids]
    graph['labeling']['fallbacks'] = [f for f in graph['labeling'].get('fallbacks', []) if f['id'] not in ids]
    return dropped


def write_json(path, value):
    path = Path(path)
    temp = path.with_suffix(path.suffix + '.tmp')
    temp.write_text(json.dumps(value, indent=2, allow_nan=False) + '\n')
    temp.replace(path)


def inventory(session, base, cfg, adapter):
    if base['session'] != session.name:
        raise ValueError('graph_session_mismatch')
    lens = Lens(height_mm=wheels.camera_height_mm(cfg['wheel_set']))
    text = prompt(lens.height_mm)
    mode = 'synthetic' if adapter.synthetic else 'gemini'
    root = session / 'labels' / mode
    frames = []
    for place in base['places']:
        for frame in place['frames']:
            path = (session / frame['file']).resolve()
            if not path.is_relative_to(session.resolve()) or not path.is_file():
                raise ValueError('missing_or_unsafe_frame')
            digest = hashlib.sha256(path.read_bytes()).hexdigest()
            signature = hashlib.sha256(json.dumps([frame['file'], digest, text, adapter.identity,
                request_settings(cfg), cfg['max_output_tokens']], sort_keys=True).encode()).hexdigest()
            frames.append((frame['file'], path, root / 'cache' / (signature + '.json')))
    return lens, text, root, frames


def successful_cache(cache, adapter):
    """Ignore legacy failure records and malformed caches on ordinary reruns."""
    try:
        record = json.loads(cache.read_text())
        if ('parsed' in record and 'error' not in record and
                record.get('synthetic') == adapter.synthetic and record.get('backend') == adapter.identity):
            parsed = parse_response(record['attempts'][-1]['raw'])
            if parsed == record['parsed']:
                return record
    except (OSError, ValueError, TypeError, KeyError, IndexError):
        pass
    return None


def run(session, base, cfg, adapter, refresh=False, dry_run=False, sleep=time.sleep, limit=None, zone_overrides=None, show_uncertainty=False):
    if limit is not None and (type(limit) is not int or limit < 1):
        raise ValueError('limit_must_be_positive')
    settings = request_settings(cfg)
    lens, text, root, frames = inventory(session, base, cfg, adapter)
    total_frames = len(frames)
    frames = frames[:limit]
    cached = {name: successful_cache(cache, adapter) for name, _, cache in frames} if not refresh else {}
    pending = sum(cached.get(name) is None for name, _, _ in frames)
    plan = {'session': session.name, 'synthetic': adapter.synthetic, 'model': adapter.identity,
        **settings, 'total_frames': total_frames, 'limit': limit, 'places': len(base['places']), 'frames': len(frames),
        'planned_calls': pending, 'cached_frames': len(frames) - pending,
        'maximum_attempts': pending * cfg['attempts'], 'camera_height_mm': lens.height_mm,
        'estimated_cost_usd': 0.0 if adapter.synthetic else round(pending * (cfg['estimated_input_tokens'] * cfg['input_usd_per_million'] +
            cfg['estimated_output_tokens'] * cfg['output_usd_per_million']) / 1e6, 4),
        'cost_note': 'Planning estimate, excludes retries; output includes assumed thinking tokens.',
        'output_root': str(root)}
    if dry_run:
        return plan
    if (session / 'labels').is_symlink() or root.is_symlink():
        raise ValueError('labels_directory_must_not_be_symlink')
    root.mkdir(parents=True, exist_ok=True)
    (root / 'cache').mkdir(exist_ok=True)
    # Fresh run artifacts, cache shared only within the backend namespace.
    import uuid
    out = root / (datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%S') + '-' + uuid.uuid4().hex[:8])
    out.mkdir()
    (out / 'responses').mkdir()
    write_json(out / 'source_graph.json', base)
    write_json(out / 'config.json', cfg)
    (out / 'prompt.txt').write_text(text + '\n')
    write_json(out / 'geometry.json', {'camera_matrix': lens.K.tolist(),
        'dist_coeffs': lens.D.tolist(), 'image_size': list(lens.size),
        'camera_height_mm': lens.height_mm, 'camera_pitch_deg': lens.pitch_deg,
        'camera_ahead_mm': CAMERA_AHEAD_MM})
    responses, records = {}, []
    stats = {'attempts': 0, 'successful_calls': 0, 'cached_frames': 0, 'failed_frames': 0,
             'prompt_tokens': 0, 'output_tokens': 0, 'thinking_tokens': 0}
    for name, path, cache in frames:
        record = cached.get(name)
        if record is not None:
            stats['cached_frames'] += 1
        else:
            history = []
            attempt_budget = cfg['attempts']
            for attempt in range(cfg['attempts']):
                if attempt >= attempt_budget:
                    break
                stats['attempts'] += 1
                entry = {}
                history.append(entry)
                try:
                    raw = adapter.generate(path.read_bytes(), text, cfg)
                    stats['successful_calls'] += 1
                    entry.update(raw=raw, shape=response_summary(raw))
                    for field, value in token_counts(raw).items():
                        stats[field] += value
                    parsed = parse_response(raw)
                    record = {'frame': name, 'synthetic': adapter.synthetic, 'backend': adapter.identity,
                              'parsed': parsed, 'attempts': history}
                    write_json(cache, dict(record, attempts=[entry]))
                    break
                except (VLMError, ValueError) as exc:
                    # Parse exceptions may contain provider text. Store only safe categories.
                    truncated = 'raw' in entry and max_tokens_response(entry['raw'])
                    code = str(exc) if isinstance(exc, VLMError) else ('max_tokens' if truncated else 'invalid_response')
                    entry['error'] = code
                    if isinstance(exc, VLMError) and exc.fatal:
                        failure = {'frame': name, 'error': code, 'attempts': history,
                                   'synthetic': adapter.synthetic, 'backend': adapter.identity}
                        snapshot = out / 'responses' / cache.name
                        write_json(snapshot, failure)
                        stats['failed_frames'] += 1
                        records.append({'frame': name, 'response': str(snapshot), 'ok': False,
                                        'attempts': history})
                        # Do not include raw model text in the printed report.
                        safe_records = report_records(records)
                        write_json(out / 'report.json', {'plan': plan, 'usage': stats, 'frames': safe_records,
                            'output': str(out), 'aborted': True, 'error': exc.safe_message,
                            'synthetic': adapter.synthetic, 'publishable': False})
                        raise VLMError(exc.safe_message + '; report: ' + str(out / 'report.json')) from None
                    if truncated:
                        attempt_budget = min(attempt_budget, attempt + 2)
                    if attempt + 1 < attempt_budget:
                        sleep(cfg['backoff_s'] * 2 ** attempt)
            if record is None:
                record = {'frame': name, 'synthetic': adapter.synthetic, 'backend': adapter.identity,
                          'error': 'frame_failed', 'attempts': history}
        if 'parsed' in record:
            responses[name] = record['parsed']
        else:
            stats['failed_frames'] += 1
        snapshot = out / 'responses' / cache.name
        write_json(snapshot, record)
        records.append({'frame': name, 'response': str(snapshot), 'ok': 'parsed' in record,
                        'cache_hit': cached.get(name) is not None, 'attempts': record['attempts']})
    graph = build_graph(base, responses, cfg, lens, adapter.synthetic, zone_overrides)
    graph['labeling']['selected_frames'] = len(frames)
    graph['labeling']['total_frames'] = total_frames
    save_candidate(out, graph)
    render(session, out, graph, responses, {name for name, _, _ in frames}, show_uncertainty)
    methods = Counter(l['position_method'] for l in graph['landmarks'])
    report = {'plan': plan, 'usage': stats, 'frames': report_records(records), 'output': str(out),
        'landmarks': dict(methods), 'unpositioned': len(graph['labeling']['unpositioned']),
        'ignored': graph['labeling']['ignored'],
        'dropped_duplicates': graph['labeling']['dropped_duplicates'], 'zone_suggestions': graph['labeling']['room_votes'],
        'landmark_details': {method: [{'id': l['id'], 'label': l['label'],
            'uncertainty_mm': l['uncertainty_mm']} for l in graph['landmarks']
            if l['position_method'] == method] for method in ('triangulated', 'single_view_estimate', 'geometry_fallback')},
        'unpositioned_details': graph['labeling']['unpositioned'],
        'places_needing_room_review': [p for p, v in graph['labeling']['room_votes'].items() if v['review']],
        'synthetic': adapter.synthetic, 'publishable': False}
    write_json(out / 'report.json', report)
    return report


def report_records(records):
    return [{k: v for k, v in record.items() if k != 'attempts'} | {
        'response_shapes': [entry['shape'] for entry in record['attempts'] if 'shape' in entry],
        'errors': [entry['error'] for entry in record['attempts'] if 'error' in entry]
    } for record in records]


def render(session, out, graph, responses, selected=None, show_uncertainty=False):
    for place in graph['places']:
        sheet = Image.new('RGB', (960, 430), 'white')
        draw = ImageDraw.Draw(sheet)
        draw.text((4, 4), ('SYNTHETIC TEST DATA | ' if graph['labeling']['synthetic'] else 'CANDIDATE | ') +
                  place['id'] + ' ' + json.dumps(graph['labeling']['room_votes'][place['id']]['votes']), fill='black')
        for i, frame in enumerate(place['frames']):
            img = Image.open(session / frame['file']).convert('RGB').resize((320, 180))
            d = ImageDraw.Draw(img)
            data = responses.get(frame['file'])
            for item in (data or {}).get('landmarks', []):
                y, x = item['point']; x *= 319 / 1000; y *= 179 / 1000
                d.ellipse((x-3, y-3, x+3, y+3), fill='red')
                d.text((min(x+4, 220), max(y-12, 0)), item['label'], fill='red')
            x, y = i % 3 * 320, 45 + i // 3 * 190
            sheet.paste(img, (x, y))
            draw.text((x, y+180), frame['file'] + (' NOT REQUESTED' if selected is not None and frame['file'] not in selected else ' FAILED' if data is None else ''), fill='black')
        sheet.save(out / (place['id'] + '_contact.jpg'))
    render_zone_sheet(session, out, graph)
    render_map(out, graph, show_uncertainty)


ZONE_COLORS = {'dining area': '#cf4190', 'living room': '#3076b5', 'hallway': '#9965af', 'family area': '#269865',
               'kitchen': '#c67a23', None: '#777777'}


def font(size):
    try:
        return ImageFont.truetype('/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf', size)
    except OSError:
        return ImageFont.load_default()


def render_zone_sheet(session, out, graph):
    places = graph['places']
    width, row_h = 2000, 170
    sheet = Image.new('RGB', (width, 100 + row_h * len(places)), 'white')
    draw = ImageDraw.Draw(sheet)
    draw.text((12, 8), 'ZONE REVIEW: choose the room the robot STANDS IN, not the room a frame sees', fill='black', font=font(23))
    draw.text((12, 42), 'Suggestion uses landmark cues; votes and overrides remain separate. Fill pi/config/label_zones.yaml.',
              fill='black', font=font(18))
    if graph['labeling']['synthetic']:
        draw.text((1550, 70), 'SYNTHETIC TEST DATA', fill='red', font=font(18))
    for i, place in enumerate(places):
        y = 100 + i * row_h
        vote = graph['labeling']['room_votes'][place['id']]
        draw.line((0, y-5, width, y-5), fill='#aaaaaa')
        draw.text((10, y), place['id'], fill='black', font=font(22))
        for k, frame in enumerate(place['frames']):
            img = Image.open(session / frame['file']).convert('RGB').resize((220, 124))
            x = 85 + k * 225
            sheet.paste(img, (x, y))
            draw.text((x, y+126), f"h{frame['k'] if 'k' in frame else k}", fill='black', font=font(15))
        x = 1450
        distribution = ', '.join(f'{r}: {n}' for r, n in vote['votes'].items())
        # Split vote text at room boundaries for a readable one-page sheet.
        import textwrap
        lines = textwrap.wrap('Vote: ' + distribution, width=60)
        for j, line in enumerate(lines):
            draw.text((x, y+j*20), line, fill='black', font=font(16))
        draw.text((x, y+50), 'Suggested: ' + str(vote['suggested_zone'] or 'REVIEW'), fill='black', font=font(18))
        draw.text((x, y+76), 'Assigned: ' + str(vote['assigned_zone'] or 'UNASSIGNED'), fill='black', font=font(17))
        draw.text((x, y+100), 'Override: ' + str(vote['override'] or '__________________'), fill='black', font=font(17))
        flags = ('TIE ' if vote['tie'] else '') + ('WEAK VOTE ' if vote['weak_majority'] else '')
        if vote['suggested_zone'] != vote['assigned_zone']:
            flags += 'SUGGESTION DIFFERS'
        draw.text((x, y+126), flags, fill='#a02020', font=font(16))
    sheet.save(out / 'zone_review.png')
    sheet.save(out / 'zone_review.pdf', resolution=160)


def render_map(out, graph, show_uncertainty=False):
    points = [p['pose'][:2] for p in graph['places']] + [[l['x_mm'], l['y_mm']] for l in graph['landmarks']]
    lo = np.min(points, axis=0) - 1000
    hi = np.max(points, axis=0) + 1000
    scale = min(1400 / max(hi[0]-lo[0], 1), 1350 / max(hi[1]-lo[1], 1))
    def xy(p):
        return (int(80+(p[0]-lo[0])*scale), int(1470-(p[1]-lo[1])*scale))
    img = Image.new('RGB', (2000, 1600), 'white')
    d = ImageDraw.Draw(img)
    label_font = font(17)
    d.text((15,15), 'SYNTHETIC TEST DATA - DO NOT PUBLISH' if graph['labeling']['synthetic'] else
           'SEMANTIC CANDIDATE - REVIEW REQUIRED', fill='#a02020', font=font(23))
    d.text((15,50), 'Home frame: +x right, +y up. Low confidence positions include range priors.', fill='black', font=font(18))
    for edge in graph['edges']:
        if edge['kind'] == 'trail' and len(edge.get('polyline', [])) > 1:
            d.line([xy(p) for p in edge['polyline']], fill='#bbbbbb', width=2)
    occupied = []
    # Place names get priority over landmark callouts.
    for p in graph['places']:
        x, y = xy(p['pose'])
        room = graph['labeling']['room_votes'][p['id']]['assigned_zone']
        d.ellipse((x-7,y-7,x+7,y+7), fill=ZONE_COLORS.get(room, '#777777'))
        for dx,dy in ((9,-25),(-55,-25),(9,12),(-55,12),(20,-55),(-70,40)):
            box = (x+dx,y+dy,x+dx+52,y+dy+25)
            if not any(box[0] < b[2] and box[2] > b[0] and box[1] < b[3] and box[3] > b[1] for b in occupied):
                break
        d.line((x,y,box[0],box[1]+12),fill=ZONE_COLORS.get(room, '#777777'),width=1)
        d.text((box[0],box[1]), p['id'], fill=ZONE_COLORS.get(room, '#777777'), font=font(20))
        occupied.append(box)
    landmarks = sorted(graph['landmarks'], key=lambda l: (l['low_confidence'], l['label']))
    for l in landmarks:
        x, y = xy([l['x_mm'],l['y_mm']])
        low = l['low_confidence']
        color = '#6e6e6e' if low else '#111111'
        if show_uncertainty:
            radius = l['uncertainty_mm']*scale
            d.ellipse((x-radius,y-radius,x+radius,y+radius), outline='#dddddd', width=1)
        d.ellipse((x-4,y-4,x+4,y+4), outline=color, fill='white' if low else color, width=2)
        label = (l['label'][:19] + '?') if low else l['label']
        bbox = d.textbbox((0,0),label,font=label_font)
        w,h = bbox[2]+4,bbox[3]+4
        candidates = [(x+dx, y+dy) for radius in (10,35,65,100,150,210)
                      for dx,dy in ((radius,0),(-radius-w,0),(0,radius),(0,-radius-h),
                                    (radius,radius),(-radius-w,-radius-h))]
        chosen = None
        for tx,ty in candidates:
            box = (tx,ty,tx+w,ty+h)
            if not (15 <= tx and tx+w < 1530 and 90 <= ty and ty+h < 1530):
                continue
            if not any(box[0] < b[2] and box[2] > b[0] and box[1] < b[3] and box[3] > b[1] for b in occupied):
                chosen = box
                break
        if chosen is None:
            # Dense clusters still get a visible callout in the right-hand overflow column.
            ty = 650 + sum(1 for b in occupied if b[0] >= 1550)*25
            chosen = (1550,ty,1550+w,ty+h)
        tx,ty,_,_ = chosen
        d.line((x,y,tx,ty+h/2),fill='#cccccc',width=1)
        d.rectangle(chosen,fill='white')
        d.text((tx,ty),label,fill=color,font=label_font)
        occupied.append(chosen)
    x = 1570
    d.text((x,110),'Legend',fill='black',font=font(25))
    for i,(room,color) in enumerate(ZONE_COLORS.items()):
        y=160+i*42
        d.ellipse((x,y,x+14,y+14),fill=color)
        d.text((x+25,y-5),room or 'zone needs review',fill=color,font=font(21))
    for i,line in enumerate(('Solid: reliable triangulation', 'Open / ?: low confidence',
                             'Gray line: recorded trail', 'Uncertainty circles: ' + ('shown' if show_uncertainty else 'hidden'),
                             'Positions and uncertainties:', 'see merged_landmarks.md')):
        d.text((x,445+i*30),line,fill='black',font=font(18))
    d.line((80,1550,80+1000*scale,1550),fill='black',width=3)
    d.text((80,1558),'1 m',fill='black',font=font(18))
    img.save(out / 'map_labeled.png')


def load_zone_overrides(path, session, optional=False):
    data = yaml.safe_load(Path(path).read_text())
    if isinstance(data, dict) and 'sessions' in data:
        if session not in data['sessions']:
            if optional:
                return {}
            raise ValueError('zone_override_session_mismatch')
        data = dict(data['sessions'][session], session=session)
    if optional and isinstance(data, dict) and data.get('session') != session:
        return {}
    if not isinstance(data, dict) or not isinstance(data.get('places'), dict):
        raise ValueError('zone_overrides_require_places_mapping')
    if data['places'] and data.get('session') != session:
        raise ValueError('zone_override_session_mismatch')
    return data['places']


def landmark_table(graph):
    lines = ['# Merged landmarks', '', 'Home-frame millimetres. Confidence is an uncalibrated quality flag.', '',
             '| Label | x | y | Uncertainty | Confidence | Method |', '|---|---:|---:|---:|---|---|']
    for l in sorted(graph['landmarks'], key=lambda l: (l['label'], l['x_mm'])):
        lines.append(f"| {l['label']} | {l['x_mm']:.0f} | {l['y_mm']:.0f} | {l['uncertainty_mm']:.0f} | "
                     f"{'low' if l['low_confidence'] else 'high'} ({l['conf']:.1f}) | {l['position_method']} |")
    return '\n'.join(lines) + '\n'


def save_candidate(out, graph):
    candidate = copy.deepcopy(graph)
    # Ignored observations are audit data in the report, never graph landmarks or graph metadata.
    candidate['labeling'].pop('ignored', None)
    candidate['labeling'].pop('dropped_duplicates', None)
    write_json(out / 'house_graph_candidate.json', candidate)
    (out / 'merged_landmarks.md').write_text(landmark_table(graph))


def rebuild(session, source_run, cfg, zone_overrides=None, show_uncertainty=False, corrected_base=None):
    """Rebuild solely from a complete run snapshot. There is no VLM adapter here.

    Preflight every raw response and frame digest before making a new output folder.
    A missing, failed, changed or unparseable frame aborts, never falls through to API.
    """
    import uuid
    from types import SimpleNamespace
    source_run = Path(source_run).resolve()
    base = json.loads((source_run / 'source_graph.json').read_text())
    source_cfg = json.loads((source_run / 'config.json').read_text())
    source_report = json.loads((source_run / 'report.json').read_text())
    synthetic = source_report['synthetic']
    identity = 'synthetic-canned-v1' if synthetic else source_cfg['model']
    adapter_metadata = SimpleNamespace(identity=identity, synthetic=synthetic)
    lens, _, _, frames = inventory(session, base, source_cfg, adapter_metadata)
    recorded_geometry = json.loads((source_run / 'geometry.json').read_text())
    if (not np.allclose(lens.K, recorded_geometry['camera_matrix']) or
        not np.allclose(lens.D, recorded_geometry['dist_coeffs']) or
        lens.pitch_deg != recorded_geometry['camera_pitch_deg'] or
        lens.height_mm != recorded_geometry['camera_height_mm'] or
        CAMERA_AHEAD_MM != recorded_geometry['camera_ahead_mm']):
        raise ValueError('cache_only_rebuild_geometry_changed')
    snapshots = {}
    for file in (source_run / 'responses').glob('*.json'):
        record = json.loads(file.read_text())
        name = record.get('frame')
        if name in snapshots:
            raise ValueError('cache_only_rebuild_duplicate_frame: ' + str(name))
        snapshots[name] = (file, record)
    responses, provenance = {}, []
    for name, _, expected in frames:
        if name not in snapshots:
            raise ValueError('cache_only_rebuild_missing_frame_API_FORBIDDEN: ' + name)
        file, record = snapshots[name]
        if file.name != expected.name:
            raise ValueError('cache_only_rebuild_frame_or_request_changed: ' + name)
        if record.get('synthetic') != synthetic or record.get('backend') != identity or 'error' in record:
            raise ValueError('cache_only_rebuild_failed_frame_API_FORBIDDEN: ' + name)
        try:
            parsed = parse_response(record['attempts'][-1]['raw'])
        except (ValueError, KeyError, IndexError, TypeError):
            raise ValueError('cache_only_rebuild_unparsed_frame_API_FORBIDDEN: ' + name) from None
        responses[name] = parsed
        provenance.append({'frame': name, 'snapshot': str(file),
                           'sha256': hashlib.sha256(file.read_bytes()).hexdigest()})
    if corrected_base is not None:
        if corrected_base['session'] != base['session'] or corrected_base['places'] != base['places']:
            raise ValueError('cached_run_corrected_places_mismatch')
        base = corrected_base
    graph = build_graph(base, responses, cfg, lens, synthetic, zone_overrides)
    root = session / 'labels' / 'rebuilds'
    if (session / 'labels').is_symlink() or root.is_symlink():
        raise ValueError('labels_directory_must_not_be_symlink')
    out = root / (datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%S') + '-' + uuid.uuid4().hex[:8])
    out.mkdir(parents=True)
    write_json(out / 'source_graph.json', base)
    write_json(out / 'config.json', cfg)
    write_json(out / 'geometry.json', recorded_geometry)
    write_json(out / 'zone_overrides.json', zone_overrides or {})
    save_candidate(out, graph)
    render(session, out, graph, responses, show_uncertainty=show_uncertainty)
    report = {'cache_only': True, 'api_calls': 0, 'source_run': str(source_run), 'frames': provenance,
              'output': str(out), 'synthetic': synthetic, 'publishable': False,
              'landmarks': graph['landmarks'], 'ignored': graph['labeling']['ignored'],
        'dropped_duplicates': graph['labeling']['dropped_duplicates'],
              'zone_suggestions': graph['labeling']['room_votes'],
              'fallbacks': graph['labeling']['fallbacks']}
    write_json(out / 'report.json', report)
    return report
