#!/usr/bin/env python3
"""Re-score paired C3_P3 trials with the repository's existing evaluator."""
import argparse
import csv
import hashlib
import json
from pathlib import Path
import statistics
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'src/tools/traj_analysis/scripts'))
from summarize_trials import aggregate, quantile, read_result


def manifest(folder):
    doc = json.loads((folder / 'manifest.json').read_text())
    runs = {s['id']: s for s in doc['runs']}
    if len(runs) != len(doc['runs']):
        raise ValueError(f'Duplicate run in {folder}')
    for field in ('version', 'resources'):
        digest = hashlib.sha256(json.dumps(doc[field], sort_keys=True).encode()).hexdigest()
        if any(spec[field] != digest for spec in runs.values()):
            raise ValueError(f'Inconsistent {field} in {folder}')
    return doc['version'], doc['resources'], runs


def summarize(scene, batch, samples):
    summary = aggregate(samples, samples[0]['cutoff'])
    times = [s['time_s'] if s['arrived'] else s['cutoff'] for s in samples]
    print(scene, batch, 'arrived', summary['arrivals'], 'collisions', summary['collisions'],
          'time_s (median, p95)', statistics.median(times), summary['time_p95_s'],
          'minimum clearance_m', min(s['clearance_m'] for s in samples),
          'plan_ms p95', summary['plan_ms']['p95'], 'timeouts', summary['timeouts'],
          'late adoptions', summary['late_adoptions'], 'failures', summary['failures'])


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('history', type=Path, help='Historical matrix directory')
    parser.add_argument('current', type=Path, help='Parent of validated_SCENE batches')
    parser.add_argument('output', type=Path, help='Destination CSV')
    args = parser.parse_args()
    old_version, resources, old = manifest(args.history)
    new_version = None
    rows = []
    for scene in ('oncoming', 'fork', 'hold'):
        folder = args.current / ('validated_' + scene)
        version, res, new = manifest(folder)
        if res != resources or new_version not in (None, version):
            raise ValueError(f'Inconsistent resources or source version in {folder}')
        new_version = version
        samples = {'history': [], 'current': []}
        for seed in range(1, 21):
            key = f'{scene}-{seed:02d}-C3_P3'
            if old[key] != dict(new[key], version=old[key]['version']):
                raise ValueError(f'Mismatched settings for {key}')
            for batch, root, spec in (('history', args.history, old[key]), ('current', folder, new[key])):
                s = read_result(root / key, spec)
                if not s.get('isolated') or not s['complete'] or s['collision'] is None:
                    raise ValueError(f'Incomplete or non-isolated record at {root / key}')
                samples[batch].append(s)
                rows.append(dict(scene=scene, seed=seed, batch=batch, complete=s['complete'],
                                 arrived=s['arrived'], reason=s['reason'], collision=s['collision'],
                                 time_s=round(s['time_s'] if s['arrived'] else s['cutoff'], 4),
                                 clearance_m=s['clearance_m'], length_m=s['length_m'],
                                 plan_p95_ms=quantile(s['plan_ms'], .95), timeouts=s['timeouts'],
                                 invalidations=s['invalidations'], late_adoptions=s['late_adoptions'],
                                 protocol=s['protocol']))
        for batch, group in samples.items():
            summarize(scene, batch, group)
    print('history', old_version, 'current', new_version)
    with args.output.open('w', newline='') as out:
        writer = csv.DictWriter(out, fieldnames=rows[0].keys(), lineterminator='\n')
        writer.writeheader()
        writer.writerows(rows)


if __name__ == '__main__':
    main()
