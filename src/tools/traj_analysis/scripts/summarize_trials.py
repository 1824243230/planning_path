#!/usr/bin/env python3
"""Regenerate an experiment report from the frozen manifest, including lost sessions."""
import argparse
from collections import Counter
import json
import math
from pathlib import Path

import numpy as np

from score_trial import LATENCY_STAGES, score, settings_match


def quantile(values, p):
    return sorted(values)[math.ceil(p * len(values)) - 1] if values else None


def ratio(n, d):
    return float(n / d) if d else None


def read_result(folder, spec):
    """Keep measured contacts even when the session cannot count as a success."""
    lost = (folder / 'control_lost.json').exists()
    failure = None
    result = dict(arrived=False, time_s=spec['cutoff'], collision=None,
                  reason='MISSING_RECORD', complete=False)
    try:
        if (folder / 'failure.txt').exists():
            failure = (folder / 'failure.txt').read_text().strip() or 'INVALID_RECORD'
        if (folder / 'record.json').exists() and (folder / 'spec.json').exists():
            observed = json.loads((folder / 'spec.json').read_text())
            record = json.loads((folder / 'record.json').read_text())
            if observed != spec:
                result['reason'] = 'SPEC_MISMATCH'
            elif not settings_match(spec, record):
                result['reason'] = 'PARAMS_MISMATCH'
            else:
                failure = failure or record.get('failure')
                # Always reconstruct metrics from the measured evidence. A
                # detached or stale score.json is never sufficient for pairing.
                if not failure or record.get('t0'):
                    result.update(score(spec, record))
    except (OSError, ValueError, KeyError, TypeError, IndexError, AttributeError):
        result.update(reason='INVALID_RECORD', complete=False)
    # A partial sweep can prove a contact, but cannot rule one out for
    # the missing interval. Check evidence before applying exit status.
    if not result['complete'] and result['collision'] is False:
        result.update(collision=None, clearance_m=None, contacts=None, first_contact_s=None)
    if lost or failure:
        result.update(arrived=False, reason='CONTROL_LOST' if lost else failure,
                      complete=False, time_s=spec['cutoff'])
    return dict(spec, **result)


def aggregate(rows, cap):
    times = [r['time_s'] if r['arrived'] else cap for r in rows]
    collisions = [r['collision'] for r in rows if r.get('collision') is not None]
    success = [r['time_s'] for r in rows if r['arrived']]
    out = dict(n=len(rows), arrivals=len(success), collisions=sum(collisions),
               unknown_collision=len(rows)-len(collisions), arrival_rate=ratio(len(success), len(rows)),
               collision_rate=ratio(sum(collisions), len(rows)) if len(collisions) == len(rows) else None,
               time_p95_s=quantile(times, .95), success_s=success,
               failures=dict(Counter(r['reason'] for r in rows if not r['arrived'])))
    for key in ('attempted', 'constructed', 'precheck', 'postcheck', 'safe', 'unsafe',
                'false_rejections', 'missed', 'timeouts', 'invalidations', 'late_adoptions',
                'unexplored', 'switches'):
        out[key] = sum(r.get(key, 0) for r in rows)
    for key in ('constructed', 'precheck', 'postcheck'):
        out[key + '_rate'] = ratio(out[key], out['attempted'])
    out['false_rejection_rate'] = ratio(out['false_rejections'], out['safe'])
    out['miss_rate'] = ratio(out['missed'], out['unsafe'])
    for key in ('plan_ms', 'latency_ms', 'prediction_m', *LATENCY_STAGES):
        values = [value for r in rows for value in r.get(key, [])]
        out[key] = {f'p{p}': quantile(values, p / 100) for p in (50, 95, 99)}
    for key in ('length_m', 'wait_s', 'peak_steer_rad', 'jerk_sq_integral', 'clearance_m'):
        values = [r[key] for r in rows if r.get(key) is not None]
        out[key + '_mean'] = ratio(sum(values), len(values))
    return out


def interval(samples):
    return [quantile(samples, p) for p in (.025, .975)]


def compare(rows, test, base, seeds):
    """Pair by the registered seed, resampling whole seed pairs with replacement."""
    pairs, issues = [], []
    for seed in seeds:
        match = [[r for r in rows if r['seed'] == seed and r['group'] == g] for g in (test, base)]
        if any(len(items) != 1 for items in match):
            issues.append(f'{seed}: missing or duplicate')
            continue
        a, b = match[0][0], match[1][0]
        bad = [key for key in ('budget_ms', 'protocol', 'resources', 'version')
               if a.get(key) != b.get(key)]
        if any(r['group'] != 'original' and not r.get('budget_enforced', True) for r in (a, b)):
            bad.append('missing hard planning deadline')
        if any(r.get('collision') is None or not r.get('complete') for r in (a, b)):
            bad.append('missing evidence')
        if bad:
            issues.append(f'{seed}: ' + ', '.join(bad))
        pairs.append((a, b))
    if issues or not pairs:
        return dict(valid=False, issues=issues or ['no pairs'])
    times = np.array([[r['time_s'] if r['arrived'] else r['cutoff'] for r in p] for p in pairs])
    deltas = dict(zip(seeds, (times[:, 0] - times[:, 1]).tolist()))
    if 'original' in (test, base):
        return dict(valid=False, descriptive_only=True, deltas_s=deltas,
                    issues=['original planner has no enforced wall-clock deadline'])
    indices = np.random.default_rng(1).integers(0, len(pairs), (2000, len(pairs)))
    k = math.ceil(.95 * len(pairs)) - 1
    p95 = np.sort(times, axis=0)[k]
    samples = np.sort(times[indices], axis=1)[:, k]
    result = dict(valid=True, deltas_s=deltas,
                  p95_delta_s=float(p95[0] - p95[1]),
                  p95_ci_s=interval((samples[:, 0] - samples[:, 1]).tolist()),
                  arrivals_delta=sum(int(a['arrived']) - int(b['arrived']) for a, b in pairs),
                  collisions_delta=sum(int(a['collision']) - int(b['collision']) for a, b in pairs))
    # The two vehicles can have different views. Match pre-optimization
    # rollouts and expose how much independently labelled evidence overlaps.
    matched = []
    result['seed_profile_coverage'] = {}
    for seed, (a, b) in zip(seeds, pairs):
        left, right = a.get('fixed', {}), b.get('fixed', {})
        common = left.keys() & right.keys()
        labelled = [(left[key][0], left[key][1], right[key][1]) for key in common
                    if left[key][0] == right[key][0]]
        matched.append(labelled)
        result['seed_profile_coverage'][seed] = dict(test=len(left), base=len(right),
                                                    common=len(common), same_label=len(labelled))
    for name, collision in (('false_rejection', False), ('miss', True)):
        counts = []
        for labelled in matched:
            errors = [int(a == collision) - int(b == collision)
                      for hit, a, b in labelled if hit == collision]
            counts.append((sum(errors), len(errors)))
        result[name + '_counts'] = dict(zip(seeds, counts))
        if all(n > 0 for _, n in counts):
            total = np.array(counts)[indices].sum(axis=1)
            result[name + '_ci'] = interval((total[:, 0] / total[:, 1]).tolist())
            result[name + '_delta'] = sum(k for k, _ in counts) / sum(n for _, n in counts)
    return result


def summarize(root):
    manifest = json.loads((root / 'manifest.json').read_text())
    runs = manifest['runs']
    expected = {(scene, seed, group) for scene in manifest['scenes']
                for seed in manifest['seeds'] for group in manifest['groups']}
    actual = {(r['scene'], r['seed'], r['group']) for r in runs}
    report = dict(suite=manifest['suite'], runs=len(runs), expected_runs=len(expected),
                  complete=not manifest['partial'] and bool(runs) and len(actual)==len(runs)
                  and actual==expected, scenes={}, hypotheses=manifest['hypotheses'], outcomes=[])
    # Bound the lifetime of per-frame prediction and candidate arrays to
    # one scene, regardless of the total matrix size.
    for scene in sorted({r['scene'] for r in runs}):
        trials = [read_result(root / r['id'], r) for r in runs if r['scene'] == scene]
        report['complete'] &= all(r['complete'] for r in trials)
        report['outcomes'].extend({k: r.get(k) for k in (
            'id', 'scene', 'group', 'seed', 'complete', 'arrived', 'time_s', 'collision', 'reason',
            'clearance_m', 'first_contact_s', 'contacts', 'behavior', 'late_adoptions',
            'budget_enforced', 'evaluation_end_s', 'excluded_decisions')} for r in trials)
        groups = {g: aggregate([r for r in trials if r['group'] == g], trials[0]['cutoff'])
                  for g in manifest['groups']}
        entry = dict(groups=groups, adversarial=trials[0]['adversarial'])
        report['scenes'][scene] = entry
        if manifest['suite'] == 'four':
            entry['functional_pass'] = (len(trials) == 1 and trials[0]['complete'] and
                                        trials[0]['arrived'] and bool(trials[0].get('behavior')))
            continue
        tests = [('C3_P2', g) for g in ('C0_P2', 'C1_P2', 'C2_P2', 'C3_P1')]
        tests += [('C3_P3', g) for g in ('C3_P2', 'no_retime', 'no_margin', 'original')]
        tests += [('A', 'prediction')]
        comparisons = {a + '-' + b: compare(trials, a, b, manifest['seeds']) for a, b in tests}
        entry['pairs'] = comparisons
        if not all(c['valid'] or c.get('descriptive_only') for c in comparisons.values()):
            report['complete'] = False
            entry['conclusion'] = 'incomplete pairing'
        elif not entry['adversarial']:
            c1, c2 = comparisons['C3_P2-C1_P2'], comparisons['C3_P2-C2_P2']
            entry['C3_lower_rejection'] = (c1['false_rejection_delta'] < 0
                                           if 'false_rejection_delta' in c1 else None)
            entry['C3_vs_C2_miss_delta'] = c2.get('miss_delta')
            if scene == 'fork':
                p = comparisons['C3_P3-C3_P2']
                entry['P3_improves_fork'] = (p['p95_delta_s'] < 0 and p['arrivals_delta'] >= 0
                                             and p['collisions_delta'] <= 0)
    from record_trial import write
    write(root, 'report.json', report, indent=2)
    return report


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('folder', type=Path)
    report = summarize(parser.parse_args().folder)
    print(json.dumps(report, indent=2))
    raise SystemExit(0 if report['complete'] else 1)
