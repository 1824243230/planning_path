#!/usr/bin/env python3
"""Supplement the closed-loop matrix with a single fixed-input P2 replay.

Run outside the timed batch. Each group sees the same previously recorded
clouds, odometry and TF. The offline labels come from independent Gazebo
truth, never from a replay subscriber on a planning node.
"""
import argparse
from collections import Counter
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import time
from unittest.mock import patch

HERE = Path(__file__).resolve()
ROOT = next(p for p in HERE.parents if (p / 'Utils/traj_analysis/scripts').is_dir())
sys.path.insert(0, str(ROOT / 'Utils/traj_analysis/scripts'))
import record_trial
import run_trials
from score_trial import ordered, sweep

GROUPS = ('C0_P2', 'C1_P2', 'C2_P2', 'C3_P2')


def read(path):
    return json.loads(path.read_text())


def index(events):
    entries, occurrences = {}, Counter()
    for d in events:
        for c in d['candidates']:
            path = c['seed_profile']
            if len(path) < 2:
                raise ValueError('missing timed rollout')
            identity = (d['snapshot'], d['observation_stamp'], d['stamp'], d['tracks'],
                        c['route'], path)
            key = json.dumps(identity, sort_keys=True, allow_nan=False)
            entries[key, occurrences[key]] = (path, c['accepted'])
            occurrences[key] += 1
    return entries


def compare(decisions, spec, record, end):
    truth = ordered(record['truth'])
    tables = {g: index(decisions[g]) for g in GROUPS}
    common = set.intersection(*(set(t) for t in tables.values()))
    labels = []
    counts = Counter()
    for key in sorted(common):
        path = tables[GROUPS[0]][key][0]
        if not record['t0'] <= path[0][0] < path[-1][0] <= end:
            counts['out_of_window'] += 1
            continue
        hit = sweep(spec, path, truth)['collision']
        if hit is None:
            counts['missing_truth'] += 1
            continue
        labels.append((key, hit))
    safe = sum(not hit for _, hit in labels)
    unsafe = len(labels) - safe
    groups = {}
    for g, table in tables.items():
        rejected = sum(not hit and not table[key][1] for key, hit in labels)
        missed = sum(hit and table[key][1] for key, hit in labels)
        groups[g] = dict(attempted=len(table), unmatched=len(table)-len(common),
                         false_rejections=rejected, missed=missed,
                         false_rejection_rate=rejected/safe if safe else None,
                         miss_rate=missed/unsafe if unsafe else None)
    return dict(matched=len(common), safe=safe, unsafe=unsafe, groups=groups,
                out_of_window=counts['out_of_window'], missing_truth=counts['missing_truth'])


def listen(folder):
    import rospy
    from std_msgs.msg import String
    if os.getenv('TGH_PRIVATE_MASTER') != os.environ['ROS_MASTER_URI']:
        raise RuntimeError('use a private master')
    rospy.init_node('candidate_observer')
    with (folder / 'decisions.jsonl').open('x', buffering=1) as stream:
        sub = rospy.Subscriber(record_trial.DECISION, String,
                               lambda msg: print(msg.data.strip(), file=stream), queue_size=500)
        (folder / 'ready').touch()
        rospy.spin()
        sub.unregister()


def capture(folder, spec, bag):
    # Attach a passive observer after the original private master is up
    # and before launching the planner. Reuse the frozen replay unmodified.
    start = run_trials.start_master
    observer = None

    def observed_start(root, env, log, cancel):
        nonlocal observer
        master = start(root, env, log, cancel)
        try:
            observer = subprocess.Popen([sys.executable, '-B', str(HERE), '--listen', str(root)],
                                        env=env, cwd=root, stdout=log, stderr=subprocess.STDOUT,
                                        start_new_session=True)
            deadline = time.monotonic() + 15
            while not (root / 'ready').exists():
                if observer.poll() is not None or time.monotonic() >= deadline:
                    raise RuntimeError('decision observer unavailable')
                time.sleep(.05)
            return master
        except BaseException:
            run_trials.stop(master)
            raise

    try:
        with patch.object(run_trials, 'start_master', observed_start):
            run_trials.session(folder, spec, 240, replay=bag, mode='off')
    finally:
        run_trials.stop(observer)


def study(runs, output, four, replay):
    manifest = read(runs / 'matrix/manifest.json')
    control = read(runs / four / 'manifest.json')
    if not manifest['version'] == control['version'] == run_trials.version():
        raise ValueError('source mismatch')
    base = runs / four / 'cross-01-C3_P3'
    spec, record = read(base / 'spec.json'), read(base / 'record.json')
    reference = read(runs / replay / 'off/isolation.json')
    decisions = {}
    output.mkdir(parents=True, exist_ok=False)
    for group in GROUPS:
        entry, = [r for r in manifest['runs'] if r['id'] == 'cross-01-' + group]
        if entry['protocol'] != spec['protocol']:
            raise ValueError('different environment')
        folder = output / group
        capture(folder, entry, base / 'inputs.bag')
        proof = read(folder / 'isolation.json')
        rows = [json.loads(line) for line in (folder / 'decisions.jsonl').read_text().splitlines()]
        events = [[d['stamp'], d['observation_stamp'], d['reason'], d['plan_ms']] for d in rows]
        choices = [[d['snapshot'], d['action'], d['branch'], d['tracks']] for d in rows]
        if (not record_trial.audit_graph(proof['graph']) or proof['truth_count'] or
                proof['cloud_sha'] != reference['cloud_sha'] or not events or
                events != proof['decisions'] or choices != proof['choices'] or
                [r[:2] for r in events] != [r[:2] for r in reference['decisions']] or
                any(d['committed'] or d['timeout'] or d['model'] != group[:2] for d in rows)):
            raise ValueError('incomplete or inconsistent replay for ' + group)
        decisions[group] = rows
    end = record['t0'] + read(base / 'score.json')['evaluation_end_s']
    result = compare(decisions, spec, record, end)
    result.update(source=spec['id'], frames=len(events), cloud_sha=reference['cloud_sha'],
                  version=manifest['version'], diagnostic_only=True)
    record_trial.write(output, 'summary.json', result, indent=2)
    print(json.dumps(result, indent=2))


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--listen', type=Path, help=argparse.SUPPRESS)
    parser.add_argument('--runs', type=Path)
    parser.add_argument('--four', default='four11')
    parser.add_argument('--replay', default='replay31')
    parser.add_argument('--out', type=Path)
    args = parser.parse_args()
    if args.listen:
        listen(args.listen)
    elif args.runs and args.out:
        signal.signal(signal.SIGTERM, run_trials.shutdown_request)
        study(args.runs.resolve(), args.out.resolve(), args.four, args.replay)
    else:
        parser.error('expected --runs and --out')
