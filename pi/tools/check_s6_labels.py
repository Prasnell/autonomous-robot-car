#!/usr/bin/env python3
"""Judge an offline semantic candidate. No live writes or robot access."""
import argparse
import json
from pathlib import Path
import sys
import math
import yaml

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from robot.labeling import ROOMS, load_config, normalize, zone_definitions


def check(graph, criteria, allow_synthetic=False):
    results = []
    def emit(name, ok):
        results.append((name, bool(ok)))
    meta = graph.get('labeling', {})
    emit('house-graph/1 home frame', graph.get('schema') == 'house-graph/1' and graph.get('frame') == 'home_tag')
    emit('real provenance' if not allow_synthetic else 'TEST ONLY: synthetic allowed',
         allow_synthetic or meta.get('synthetic') is False)
    accepted_zones = {z['name'] for z in zone_definitions(load_config())}
    places = {p['id'] for p in graph['places']}
    memberships = {}
    for z in graph['zones']:
        for p in z['places']:
            memberships[p] = memberships.get(p, 0) + 1
    def zone_accepted(place):
        vote = meta.get('room_votes', {}).get(place, {})
        override = vote.get('override') in accepted_zones
        clear = vote.get('room') in ROOMS[:-1] and not vote.get('tie', False) and not vote.get('weak_majority', False)
        return memberships.get(place) == 1 and (override or clear) and not vote.get('review', True)
    emit('every place has one reviewed zone', all(zone_accepted(p) for p in places))
    cfg = load_config()
    labels = {normalize(l['label'], cfg) for l in graph['landmarks']}
    for label in criteria['required_labels']:
        emit('landmark ' + label, label in labels)
    keys = {normalize(label, cfg) for label in criteria['required_labels']}
    emit('key landmark uncertainty', bool(keys) and all(any(
        normalize(l['label'], cfg) == key and l.get('low_confidence') is False and
        isinstance(l.get('uncertainty_mm'), (int, float)) and math.isfinite(l['uncertainty_mm']) and
        0 <= l['uncertainty_mm'] <= criteria['landmark_uncertainty_mm']
        for l in graph['landmarks']) for key in keys))
    emit('estimated positions explicitly flagged', all(
        l.get('low_confidence') is True and 'range_prior_mm' in l
        for l in graph['landmarks'] if l.get('position_method', 'triangulated') != 'triangulated'))
    emit('no observations dropped for unreliable geometry', not meta.get('unpositioned'))
    return results


def verdicts(results, criteria, session):
    """(word, name) per check: PASS, FAIL, or WARN for a failure accepted as a known limit of this session
    (exit_criteria.yaml s6_labels.known_limits, reasons in docs/history.md). A known limit never hides a PASS."""
    known = set((criteria.get('known_limits') or {}).get(str(session), []))
    return [('PASS' if ok else 'WARN' if name in known else 'FAIL', name) for name, ok in results]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('candidate', type=Path)
    parser.add_argument('--allow-synthetic', action='store_true', help='Test only; never a publication approval')
    args = parser.parse_args()
    criteria = yaml.safe_load((Path(__file__).resolve().parents[1] / 'config/exit_criteria.yaml').read_text())['s6_labels']
    graph = json.loads(args.candidate.read_text())
    results = verdicts(check(graph, criteria, args.allow_synthetic), criteria, graph.get('session'))
    for word, name in results:
        print(f'{word} {name}' + (f' (known limit, accepted for session {graph.get("session")})' if word == 'WARN' else ''))
    cfg = load_config()
    keys = {normalize(label, cfg) for label in criteria['required_labels']}
    for l in graph['landmarks']:
        if normalize(l['label'], cfg) in keys and l.get('low_confidence'):
            print(f"WARN key landmark {l['label']} {l['id']}: present, low confidence; uncertainty={l['uncertainty_mm']:.0f} mm")
    return 0 if all(word != 'FAIL' for word, _ in results) else 1


if __name__ == '__main__':
    sys.exit(main())
