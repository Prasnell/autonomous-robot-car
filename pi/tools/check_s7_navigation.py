#!/usr/bin/env python3
"""Read-only Stage 7 floor measurements checker. See docs/stage7_nav_test_sheet.md.

PASS or FAIL per exit criterion (exit_criteria.yaml s7_navigation). Then, for every go_to_landmark in the rows' robotd
runs that is followed by a go_home, the gyro scale check folded into stage 7: the pose error at tag 10 (what tag 10
corrected from the go_to_landmark's start to the first settled sighting after go_home docked, all of it applied or
still to apply), per metre driven, against the anchors-off Check drive exit_criteria.yaml gyro_scale baseline (fw 2.4.1,
scale 1.0). Worse than the baseline per metre: WARN, never FAIL (a short trip is dominated by the tag fix's own noise;
the pooled line weighs them by distance).

Usage:
  python3 pi/tools/check_s7_navigation.py s07_run1.json [--runs-dir ~/runs] [--run <robotd run id>]
"""
import argparse
import json
import math
import shlex
import sys
from pathlib import Path

import yaml

HERE = Path(__file__).resolve().parent
CRITERIA = HERE.parent / 'config/exit_criteria.yaml'


def check(data, cfg=None):
    cfg = cfg or yaml.safe_load(CRITERIA.read_text())['s7_navigation']
    rows = data.get('runs', [])
    checks = []
    def add(name, passed):
        checks.append((name, bool(passed)))
    def finite(row, key):
        v = row.get(key)
        return isinstance(v, (int, float)) and not isinstance(v, bool) and math.isfinite(v)
    for target in cfg['required_targets']:
        runs = [r for r in rows if r.get('target') == target and not r.get('blocked')]
        add(target+' repeats', len(runs) >= cfg['repeats'])
    for i, row in enumerate(rows):
        prefix = f"run {i+1} {row.get('target', '?')} "
        add(prefix+'arrived', row.get('arrived') is True)
        # The bearing: the end frame shows the landmark in its middle third (yes/no), and the result's own bearing
        # error. From 2026-11-19 the frame is the only floor check; a tape from the front tyres to the landmark's
        # nearest face (tyre_gap_mm, against the result's planned_tyre_gap_mm) is judged only when a row has one.
        keys = ['bearing_error_deg', 'elapsed_s', 'tier0', 'max_speed_mm_s']
        valid = all(finite(row, k) for k in keys) and isinstance(row.get('middle_third'), bool)
        add(prefix+'measurements', valid)
        if not valid:
            continue
        if 'tyre_gap_mm' in row:
            add(prefix+'tyre gap', finite(row, 'tyre_gap_mm') and finite(row, 'planned_tyre_gap_mm')
                and abs(row['tyre_gap_mm']-row['planned_tyre_gap_mm']) <= cfg['tyre_gap_error_max_mm'])
        if 'home_arrived' in row:
            add(prefix+'go_home docked', row['home_arrived'] is True)
        add(prefix+'bearing', row['middle_third'] and abs(row['bearing_error_deg']) <= cfg['bearing_error_max_deg'])
        add(prefix+'time', 0 < row['elapsed_s'] <= cfg['elapsed_max_s'])
        add(prefix+'Tier 0', 0 <= row['tier0'] <= cfg['tier0_max'])
        add(prefix+'speed', 0 <= row['max_speed_mm_s'] <= cfg['speed_cap_mm_s'])
        add(prefix+'stopped', row.get('stopped') is True)
    for refusal in cfg['required_refusals']:
        add('refused '+refusal, any(r.get('error') == refusal and r.get('moved') is False
                                   for r in data.get('refusals', [])))
    if cfg['blocked_recovery_required']:
        add('blocked recovery', any(r.get('blocked') and r.get('recovered') and r.get('arrived') for r in rows))
    return checks


def _events(path):
    """robotd.log as [(t_pi, event, {key: value})]."""
    out = []
    for line in Path(path).read_text().splitlines():
        try:
            parts = shlex.split(line)
        except ValueError:
            parts = line.split()
        if len(parts) < 2 or not parts[0].isdigit():
            continue
        kv = dict(p.split('=', 1) for p in parts[2:] if '=' in p)
        out.append((int(parts[0]), parts[1], kv))
    return out


def _floats(text):
    return [float(v) for v in text.split(',')]


def _metres(bridge, t0, t1):
    """Distance driven between t0 and t1 (Pi ms) from the ST lines: the wheels' mean travel on the encoders (a pivot
    adds nothing), else the ST positions' steps (a POSE SET's jump left out)."""
    rows = []
    for line in Path(bridge).read_text().splitlines():
        parts = line.split()
        if len(parts) < 3 or parts[1] != 'RX' or parts[2] != 'ST' or not parts[0].isdigit():
            continue
        t = int(parts[0])
        if t0 <= t <= t1:
            rows.append(dict(p.split('=', 1) for p in parts[3:] if '=' in p))
    mm = 0.0
    for a, b in zip(rows, rows[1:]):
        try:
            if 'el' in a and 'el' in b and float(b.get('tpm', 0)) > 0:
                mm += abs((int(b['el'])-int(a['el'])+int(b['er'])-int(a['er'])) / 2) / float(b['tpm'])
            else:
                step = math.dist((float(a['x']), float(a['y'])), (float(b['x']), float(b['y'])))
                mm += step if step < 300 else 0.0
        except (KeyError, ValueError):
            continue
    return mm / 1000


SETTLE_S = 15   # a still tag 10 sighting this soon after go_home ended still belongs to the trip (not a re-anchor)


def trips(run_dir):
    """Every go_to_landmark followed by a go_home in one robotd run: [{landmark, run, t0, t1, result, metres, fix, dx,
    dy, dh, heading_trusted}] with the pose error at tag 10 (robotd's pose minus the tag's, home frame): minus every
    correction tag 10 made from the go_to_landmark's start (blended sightings, and held ones applied at a hold's
    release), plus the residual of a settled still sighting within SETTLE_S of the dock when there is one (the camera
    loses the raised tag about 0.4 m out, so usually there is none). fix: settled, applied or none."""
    run_dir = Path(run_dir)
    ev = _events(run_dir / 'robotd.log')
    out = []
    starts = [i for i, (_, e, kv) in enumerate(ev) if e == 'behavior_start' and kv.get('name') == 'go_to_landmark']
    for k, i in enumerate(starts):
        stop = starts[k+1] if k+1 < len(starts) else len(ev)
        t0 = ev[i][0]
        home_end = next((j for j in range(i, stop) if ev[j][1] == 'behavior_end' and ev[j][2].get('name') == 'go_home'),
                        None)
        if home_end is None:
            continue
        t1 = ev[home_end][0]
        end = next((j for j in range(home_end, stop) if ev[j][1] == 'behavior_start'
                    or ev[j][0] > t1 + SETTLE_S*1000 or ev[j][2].get('why') == 'stationary_restart'), stop)
        reset = any(e == 'pose_unanchored' for _, e, _ in ev[i:end])
        settled = [j for j in range(home_end, end) if ev[j][1] == 'tag_seen' and ev[j][2].get('tag') == '0'
                   and ev[j][2].get('mode') == 'stationary' and 'off' in ev[j][2]]
        trusted = [j for j in settled if 'heading' not in ev[j][2]]
        last = (trusted or settled or [None])[0]
        upto = end if last is None else last
        corr, applied = [0.0, 0.0, 0.0], 0
        for t, e, kv in ev[i:upto]:
            if kv.get('applied') == '1' and 'dx' in kv and (e == 'tag_hold_end' or kv.get('tag') == '0'):
                applied += 1
                for n, key in enumerate(('dx', 'dy', 'dh')):
                    corr[n] += float(kv[key])
        heading_ok = True
        if last is not None:
            off = _floats(ev[last][2]['off'])
            heading_ok = last in trusted
            corr = [corr[0]+off[0], corr[1]+off[1], corr[2]+(off[2] if heading_ok else 0.0)]
        fix = 'settled' if last is not None else 'applied' if applied else 'none'
        row = {'landmark': ev[i][2].get('landmark'), 'run': run_dir.name, 't0': t0, 't1': t1,
               'result': ev[home_end][2].get('result'), 'esp32_reset': reset, 'fix': fix, 'corrections': applied,
               'metres': _metres(run_dir / 'bridge.log', t0, t1)}
        if fix != 'none':
            row.update(dx=-corr[0], dy=-corr[1], dh=-corr[2], heading_trusted=heading_ok)
        out.append(row)
    return out


def baseline(crit=None):
    """{metres, mm, deg} of the gyro_scale baseline Check drive (anchors off), or None when its session is not here."""
    crit = crit or yaml.safe_load(CRITERIA.read_text())['gyro_scale']
    sys.path.insert(0, str(HERE.parent))
    sys.path.insert(0, str(HERE))
    from robot import mapping
    from check_gyro_scale import measures
    path = mapping.find_session(crit['baseline'])
    if not path:
        return None
    m = measures(mapping.load_session(path))
    loop = m['loop'] or {}
    if not m['length_m'] or loop.get('dist_mm') is None:
        return None
    return {'id': crit['baseline'], 'metres': m['length_m'], 'mm': loop['dist_mm'], 'deg': loop['dh_deg']}


def drift_report(rows, base):
    """[(level, text)]: INFO per trip, WARN where worse per metre than the baseline, then the pooled line."""
    out = []
    if base is None:
        out.append(('WARN', 'drift: the gyro_scale baseline session is not on this machine; per-trip numbers only'))
    else:
        out.append(('INFO', f"drift baseline {base['id']} (anchors off, fw 2.4.1, scale 1.0): {base['mm']:.0f} mm, "
                    f"{base['deg']:+.1f} deg over {base['metres']:.1f} m = {base['mm']/base['metres']:.1f} mm/m, "
                    f"{base['deg']/base['metres']:+.3f} deg/m"))
    good = [r for r in rows if r['fix'] != 'none' and not r['esp32_reset'] and r['metres'] > 0]
    for r in rows:
        name = f"drift {r['run']} {r['landmark']} t={r['t0']}"
        if r['fix'] == 'none':
            out.append(('WARN', f"{name}: tag 10 made no correction and gave no settled sighting ({r['result']}): "
                        "not measured"))
            continue
        if r['esp32_reset']:
            out.append(('WARN', f"{name}: the ESP32 reset during the trip: not measured"))
            continue
        mm = math.hypot(r['dx'], r['dy'])
        head = f"{r['dh']:+.1f} deg" if r['heading_trusted'] else 'heading not settled'
        text = (f"{name}: at tag 10 ({r['fix']}, {r['corrections']} corrections) off {r['dx']:+.0f},{r['dy']:+.0f} mm ({mm:.0f}), {head} over {r['metres']:.1f} m"
                f" = {mm/r['metres']:.1f} mm/m" + (f", {r['dh']/r['metres']:+.3f} deg/m" if r['heading_trusted'] else ''))
        worse = base is not None and (mm/r['metres'] > base['mm']/base['metres'] or
                                      (r['heading_trusted'] and abs(r['dh'])/r['metres'] > abs(base['deg'])/base['metres']))
        out.append(('WARN' if worse else 'INFO', text + (' (worse than the baseline per metre)' if worse else '')))
    if good:
        m = sum(r['metres'] for r in good)
        mm = sum(math.hypot(r['dx'], r['dy']) for r in good)
        hs = [r for r in good if r['heading_trusted']]
        deg = sum(abs(r['dh']) for r in hs)
        hm = sum(r['metres'] for r in hs)
        text = f"drift pooled, {len(good)} trips, {m:.1f} m: {mm/m:.1f} mm/m" + (f", {deg/hm:.3f} deg/m (abs)" if hm else '')
        worse = base is not None and (mm/m > base['mm']/base['metres'] or (hm and deg/hm > abs(base['deg'])/base['metres']))
        out.append(('WARN' if worse else 'INFO', text + (' (worse than the baseline per metre)' if worse else '')))
    return out


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('measurements', type=Path)
    parser.add_argument('--runs-dir', type=Path, default=Path.home() / 'runs')
    parser.add_argument('--run', action='append', default=[], help='another robotd run id to read trips from')
    args = parser.parse_args()
    try:
        data = json.loads(args.measurements.read_text())
        results = check(data)
    except (ValueError, OSError, KeyError, TypeError) as e:
        print(f'FAIL measurements: {e}')
        return 1
    for name, passed in results:
        print(f"{'PASS' if passed else 'FAIL'} {name}")
    runs = list(dict.fromkeys([r['run_id'] for r in data.get('runs', []) if isinstance(r.get('run_id'), str)]
                              + args.run))
    found = []
    for run in runs:
        d = args.runs_dir / run
        if (d / 'robotd.log').exists():
            found += trips(d)
        else:
            print(f'WARN drift: no robotd.log in {d}')
    try:
        base = baseline()
    except (OSError, ValueError, KeyError) as e:
        print(f'WARN drift: baseline unreadable: {e}')
        base = None
    for level, text in drift_report(found, base):
        print(level, text)
    return 0 if results and all(ok for _, ok in results) else 1


if __name__ == '__main__':
    raise SystemExit(main())
