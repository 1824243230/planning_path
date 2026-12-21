#!/usr/bin/env python3
"""Measure empirical errors for trusted moving tracks in a frozen four or matrix run.

Match the nearest measured actor at observation time. This is a geometric
association only. Multiple tracks can select the same actor and a track can
change matches. Velocity uses that same actor's positions 50 ms on either
side, so it estimates average velocity over 100 ms. Each matched observation
has equal weight. Blank rates indicate missing evidence or a zero denominator.
"""
import argparse
import csv
import json
from collections import defaultdict
from pathlib import Path
import sys

import numpy as np

ROOT = next(p for p in Path(__file__).resolve().parents if (p / 'Utils/traj_analysis/scripts').is_dir())
sys.path.insert(0, str(ROOT / 'Utils/traj_analysis/scripts'))
from score_trial import ordered
from summarize_trials import quantile


def centers(truth, stamp):
    """Use the scorer's 200 ms maximum gap and never extrapolate."""
    i = truth[:, 0].searchsorted(stamp)
    if i < len(truth) and truth[i, 0] == stamp:
        return truth[i, 1:].reshape(-1, 2)
    if i == 0 or i == len(truth):
        return None
    left, right = truth[i-1:i+1]
    dt = right[0] - left[0]
    if dt > .2 + 1e-9:
        return None
    return (left[1:] + (right[1:] - left[1:]) * ((stamp - left[0]) / dt)).reshape(-1, 2)


def errors(spec, rec, duration):
    start = rec['t0']
    end = start + duration
    truth = ordered(rec['truth']) if rec['truth'] else np.empty((0, 1))
    if len(truth) and truth.shape[1] != 1 + 2 * len(spec['actors']):
        raise ValueError('actor count differs from registration')
    seen = set()
    for event in rec['decisions']:
        if not start <= event['stamp'] <= end:
            continue
        for tr in event['tracks']:
            t = tr['stamp']
            key = tr['id'], t
            if (not tr['moving'] or not tr['trusted'] or key in seen
                    or not start <= t <= event['stamp']):
                continue
            seen.add(key)
            actors = centers(truth, t)
            if actors is None or not len(actors):
                yield None, None
                continue
            distances = np.linalg.norm(actors - spec['offset'] - [tr['x'], tr['y']], axis=1)
            actor = distances.argmin()
            before, after = centers(truth, t - .05), centers(truth, t + .05)
            speed_error = None
            if before is not None and after is not None:
                velocity = (after[actor] - before[actor]) / .1
                speed_error = np.linalg.norm(velocity - [tr['vx'], tr['vy']])
            yield distances[actor], speed_error


def group_summary(root, runs, outcomes):
    spec = runs[0]
    row = dict(scene=spec['scene'], group=spec['group'], adversarial=spec['adversarial'],
               actors=len(spec['actors']), runs=len(runs), incomplete_runs=0, observations=0)
    limits = {}
    values = dict(position=[], velocity=[])
    for run in runs:
        outcome = outcomes[run['id']]
        if any(run[k] != outcome[k] for k in ('scene', 'group', 'seed')):
            raise ValueError('outcome differs from registration')
        if not outcome['complete'] or outcome['evaluation_end_s'] is None:
            row['incomplete_runs'] += 1
            continue
        if run['group'] == 'original':
            continue
        folder = root / run['id']
        if json.loads((folder / 'spec.json').read_text()) != run:
            raise ValueError('record differs from registration')
        rec = json.loads((folder / 'record.json').read_text())
        for kind in values:
            bound = rec['params'][kind + '_error']
            if not np.isfinite(bound) or bound < 0 or limits.setdefault(kind, bound) != bound:
                raise ValueError('missing or inconsistent error bound')
        for position, velocity in errors(run, rec, outcome['evaluation_end_s']):
            row['observations'] += 1
            for kind, error in [('position', position), ('velocity', velocity)]:
                if error is not None and np.isfinite(error):
                    values[kind].append(error)

    for kind, unit in [('position', 'm'), ('velocity', 'm_s')]:
        samples = values[kind]
        n = len(samples)
        # Subtracting two Gazebo coordinates near 20 m and dividing by
        # 0.1 s can move a value exactly at the limit by a few ULPs.
        above = sum(error > limits[kind] + 1e-12 for error in samples)
        row[kind + '_limit_' + unit] = limits.get(kind)
        row[kind + '_n'] = n
        row[kind + '_p95_' + unit] = quantile(samples, .95)
        row[kind + '_exceeded'] = above
        row[kind + '_rate'] = above / n if n else None
    return row


def export(root, output):
    manifest = json.loads((root / 'manifest.json').read_text())
    report = json.loads((root / 'report.json').read_text())
    outcomes = {row['id']: row for row in report['outcomes']}
    runs = manifest['runs']
    if (not runs or report['suite'] != manifest['suite'] or len(outcomes) != len(report['outcomes'])
            or len(outcomes) != len(runs) or set(outcomes) != {r['id'] for r in runs}):
        raise ValueError('expected one outcome per registered run')
    groups = defaultdict(list)
    for run in runs:
        groups[run['scene'], run['group']].append(run)
    rows = [group_summary(root, group, outcomes) for group in groups.values()]
    with output.open('w', newline='') as stream:
        writer = csv.DictWriter(stream, fieldnames=list(rows[0]), lineterminator='\n')
        writer.writeheader()
        writer.writerows(rows)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('suite', type=Path, help='directory with manifest.json and report.json')
    parser.add_argument('output', type=Path, help='per-scene and group CSV')
    args = parser.parse_args()
    export(args.suite, args.output)
