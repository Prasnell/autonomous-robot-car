#!/usr/bin/env python3
"""Label recorded panoramas only. Never contacts robotd or writes live state."""
import argparse
import json
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from robot import labeling, mapping
from robot.label_vlm import FakeVLM, GeminiVLM, VLMError, request_settings


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('command', choices=['run', 'report', 'rebuild'])
    parser.add_argument('session')
    parser.add_argument('--graph', type=Path, default=Path.home() / 'robot_state/house_graph.json')
    parser.add_argument('--corrected', action='store_true',
                        help='Use this session recorded graph and correction artifacts, never the live graph')
    parser.add_argument('--config', type=Path, default=labeling.CONFIG)
    parser.add_argument('--fake-vlm', action='store_true', help='Synthetic test data, separate cache and outputs')
    parser.add_argument('--refresh', action='store_true', help='Re-ask every frame, retaining earlier run artifacts')
    parser.add_argument('--dry-run', action='store_true', help='Read-only planning; no key, network or writes')
    parser.add_argument('--limit', type=int, help='Process the first N frames in capture order; default: all')
    parser.add_argument('--from-run', type=Path, help='Complete source run snapshot for API-forbidden rebuild')
    parser.add_argument('--zone-overrides', type=Path,
                        help='Explicit overrides must match the session; defaults apply only to their own session')
    parser.add_argument('--show-uncertainty', action='store_true', help='Draw uncertainty circles on the map')
    args = parser.parse_args(argv)
    if args.corrected and args.command not in ('run', 'rebuild'):
        parser.error('--corrected is only supported with run or rebuild')
    if args.command == 'rebuild' and (args.from_run is None or args.refresh or args.limit or args.dry_run):
        parser.error('rebuild requires --from-run; --refresh, --limit and --dry-run are incompatible')
    if args.limit is not None and args.limit < 1:
        parser.error('--limit must be positive')
    try:
        session = mapping.find_session(args.session)
        if session is None:
            raise ValueError('session_not_found')
        session = Path(session).resolve()
        cfg = labeling.load_config(args.config)
        override_path = args.zone_overrides or labeling.CONFIG.parent / 'label_zones.yaml'
        overrides = labeling.load_zone_overrides(override_path, session.name, optional=args.zone_overrides is None)
        if args.command == 'rebuild':
            result = labeling.rebuild(session, args.from_run, cfg, overrides, args.show_uncertainty,
                                      corrected_base=corrected_graph(session) if args.corrected else None)
            print(json.dumps(result, indent=2))
            return 0
        adapter = FakeVLM() if args.fake_vlm else GeminiVLM(cfg)
        if args.command == 'report':
            root = session / 'labels' / ('synthetic' if args.fake_vlm else 'gemini')
            reports = sorted(root.glob('*/report.json'), key=lambda p: p.stat().st_mtime_ns)
            if not reports:
                raise ValueError('no_report_for_backend')
            print(reports[-1].read_text())
            return 0
        base = corrected_graph(session) if args.corrected else json.loads(args.graph.read_text())
        # Validate before spending money or creating output folders.
        labeling.build_graph(base, {}, cfg, labeling.Lens())
        settings = request_settings(cfg)
        if not args.dry_run:
            print('VLM request: ' + json.dumps(settings), file=sys.stderr)
        result = labeling.run(session, base, cfg, adapter, args.refresh, args.dry_run, limit=args.limit,
                              zone_overrides=overrides, show_uncertainty=args.show_uncertainty)
        print(json.dumps(result, indent=2))
        return 0
    except (ValueError, OSError, VLMError) as exc:
        print('label_session: ' + str(exc), file=sys.stderr)
        return 1


def corrected_graph(session):
    """Build a candidate in memory from session-local artifacts only."""
    from robot import mapcorrect
    base = json.loads((session / 'house_graph.json').read_text())
    report = json.loads((session / 'correction/correction.json').read_text())
    if report.get('schema') != 'map-correction/1':
        raise ValueError('unsupported_correction_schema')
    if base['session'] != session.name or report['session'] != session.name:
        raise ValueError('correction_session_mismatch')
    places = [json.loads(line) for line in
              (session / 'correction/places_corrected.jsonl').read_text().splitlines()]
    if [p['id'] for p in places] != [p['id'] for p in base['places']]:
        raise ValueError('correction_places_mismatch')
    for raw, corrected in zip(base['places'], places):
        if ([f['file'] for f in raw['frames']] != [f['file'] for f in corrected['frames']]
                or 'pose_raw' not in corrected
                or any('pose_raw' not in f for f in corrected['frames'])):
            raise ValueError('incomplete_corrected_poses')
    trail = [json.loads(line) for line in
             (session / 'correction/trail_corrected.jsonl').read_text().splitlines()]
    report['_places'] = places
    report['_trail'] = ([r['t'] for r in trail], [[r['x'], r['y'], r['h']] for r in trail])
    return mapcorrect.apply_to_graph(base, report, mapping.load())


if __name__ == '__main__':
    sys.exit(main())
