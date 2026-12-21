"""Export registered outcomes with independent command and publication checks."""
import argparse
from collections import Counter, defaultdict
import csv
import itertools
import json
from pathlib import Path
import sys

import numpy as np

ROOT = next(p for p in Path(__file__).resolve().parents if (p / 'Utils/traj_analysis/scripts').is_dir())
sys.path.insert(0, str(ROOT / 'Utils/traj_analysis/scripts'))
from score_trial import command_coverage, measured_path, ordered, settings_match, sweep


def partial_contact(spec, rec, duration):
    """First observed contact on measured subintervals. None never certifies safety."""
    if not rec.get('odom') or not rec.get('truth'):
        return None

    def segments(rows, limit):
        samples = ordered(rows)
        breaks = np.flatnonzero(np.diff(samples[:, 0]) > limit) + 1
        return [s for s in np.split(samples, breaks) if len(s) >= 2]

    # Match score_trial's gap limits. Interpolate only within one continuous
    # segment of each sensor, including at the score window boundaries.
    start = rec['t0']
    truth = segments(rec['truth'], .2 + 1e-9)
    for odom in segments(rec['odom'], .1):
        for centers in truth:
            a = max(start, odom[0, 0], centers[0, 0])
            b = min(start + duration, odom[-1, 0], centers[-1, 0])
            if a < b:
                hit = sweep(spec, measured_path(odom, a, b), centers)
                if hit['collision']:
                    return float(a - start + hit['first_contact_s'])
    return None


def paired(p):
    row = dict(valid=p['valid'], descriptive_only=p.get('descriptive_only', False),
               issues=' | '.join(p.get('issues', ())), arrivals_delta=p.get('arrivals_delta'),
               collisions_delta=p.get('collisions_delta'), p95_delta_s=p.get('p95_delta_s'))
    row['p95_lower_s'], row['p95_upper_s'] = p.get('p95_ci_s', (None, None))
    for name in ('false_rejection', 'miss'):
        counts = p.get(name + '_counts')
        row[name + '_n'] = sum(n for _, n in counts.values()) if counts else None
        row[name + '_seeds'] = sum(n > 0 for _, n in counts.values()) if counts else None
        row[name + '_delta'] = p.get(name + '_delta')
        row[name + '_lower'], row[name + '_upper'] = p.get(name + '_ci', (None, None))
    for seed, delta in p.get('deltas_s', {}).items():
        row[f'seed_{int(seed):02d}_s'] = delta
    return row


def control_window(rec, duration):
    """Measure steering and jerk only over a covered research command stream."""
    start, end = rec['t0'], rec['t0'] + duration
    commands = ordered(rec['commands']) if rec.get('commands') else np.empty((0, 3))
    commands = commands[(commands[:, 0] >= start) & (commands[:, 0] <= end + 1e-9)]
    gaps = np.diff(commands[:, 0], prepend=start, append=end)
    ok = command_coverage(commands, start, end)
    return dict(command_samples=len(commands), max_command_gap_ms=round(float(gaps.max()) * 1000, 6),
                command_coverage=ok,
                peak_steer_rad=float(abs(commands[:, 2]).max()) if ok else None,
                jerk_sq_integral=float(np.sum(np.diff(commands[:, 1]) ** 2 /
                                              np.diff(commands[:, 0]))) if ok else None)


def decisions(rec, duration):
    # Check the full recording for publication mismatches. Clock alignment
    # between different subscribers is not guaranteed near the score cutoff.
    sent = Counter(p['id'] for p in rec['publications'])
    ids = Counter(d['trajectory_id'] for d in rec['decisions'] if d['committed'])
    events = [d for d in rec['decisions'] if rec['t0'] <= d['stamp'] <= rec['t0'] + duration]
    invalid = sum(d['committed'] and (d['action'] in ('FAULT', 'HOLD', 'BRAKE')
                  or d['timeout'] or d['plan_ms'] > 100) for d in events)
    return dict(decisions=len(events), fallback_decisions=sum(bool(d['fallback']) for d in events),
                stale_faults=sum(d['action'] == 'FAULT' and d.get('reason', '').endswith(
                                 ('stale-scene', 'stale-odometry')) for d in events),
                invalid_commits=invalid, recorded_commits=sum(ids.values()),
                publication_mismatch=sent != ids or any(n != 1 for n in ids.values()))


def write_table(path, rows):
    fields = dict.fromkeys(k for row in rows for k in row)
    with path.open('w', newline='') as stream:
        writer = csv.DictWriter(stream, fieldnames=list(fields), lineterminator='\n')
        writer.writeheader()
        writer.writerows(rows)


def export(root, out):
    manifest = json.loads((root / 'manifest.json').read_text())
    data = json.loads((root / 'report.json').read_text())
    expected = set(itertools.product(manifest['scenes'], manifest['groups'], range(1, 21)))
    if manifest['partial'] or data['suite'] != 'matrix' or len(expected) != 2640:
        raise ValueError('expected full registration')
    registered = {}
    for rows in (manifest['runs'], data['outcomes']):
        keys = {r['id']: (r['scene'], r['group'], r['seed']) for r in rows}
        if (len(keys) != len(rows) or len(keys) != len(expected) or set(keys.values()) != expected
                or (registered and registered != keys)):
            raise ValueError('registration and outcomes must match exactly')
        registered = keys
    groups, pairs = [], []
    for scene, results in data['scenes'].items():
        meta = dict(scene=scene, adversarial=results['adversarial'])
        for name, group in results['groups'].items():
            row = dict(meta, group=name)
            for key, value in group.items():
                if key == 'success_s':
                    continue  # exact times available in outcomes.csv
                if key == 'failures':
                    row[key] = json.dumps(value, sort_keys=True)
                elif isinstance(value, dict):
                    row.update({key + '_' + part: v for part, v in value.items()})
                else:
                    row[key] = value
            groups.append(row)
        for name, p in results['pairs'].items():
            pairs.append(dict(meta, comparison=name, **paired(p)))
    specs = {r['id']: r for r in manifest['runs']}
    recovered = Counter()
    controls = defaultdict(list)
    for r in data['outcomes']:
        path = root / r['id'] / 'record.json'
        r['partial_contact_s'] = None
        if not path.is_file() or r['evaluation_end_s'] is None:
            continue
        if r['group'] == 'original' and r['collision'] is not None:
            continue
        rec = json.loads(path.read_text())
        if r['group'] != 'original':
            r.update(decisions(rec, r['evaluation_end_s']))
            r.update(control_window(rec, r['evaluation_end_s']))
            if r['command_coverage']:
                controls[r['scene'], r['group']].append(r)
            elif r['complete'] or r['arrived']:
                raise ValueError('rescore incomplete command data: ' + r['id'])
        if r['collision'] is None:
            spec = specs[r['id']]
            if json.loads(path.with_name('spec.json').read_text()) != spec or not settings_match(spec, rec):
                raise ValueError('inconsistent partial recording: ' + r['id'])
            r['partial_contact_s'] = partial_contact(spec, rec, r['evaluation_end_s'])
            if r['partial_contact_s'] is not None:
                recovered[r['scene'], r['group']] += 1
    for g in groups:
        if g['group'] != 'original':
            samples = controls[g['scene'], g['group']]
            g['control_metrics_n'] = len(samples)
            for name in ('peak_steer_rad', 'jerk_sq_integral'):
                g[name + '_mean'] = sum(r[name] for r in samples) / len(samples) if samples else None
        count = recovered[g['scene'], g['group']]
        g['confirmed_collisions'] = g['collisions'] + count
        g['unresolved_collision'] = g['unknown_collision'] - count
    out.mkdir(parents=True, exist_ok=True)
    write_table(out / 'outcomes.csv', data['outcomes'])
    write_table(out / 'groups.csv', groups)
    write_table(out / 'pairs.csv', pairs)
    print(len(data['outcomes']), 'outcomes,', len(groups), 'groups,', len(pairs),
          'comparisons, complete =', data['complete'])


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('matrix', type=Path)
    parser.add_argument('output', type=Path)
    args = parser.parse_args()
    export(args.matrix, args.output)
