import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'scripts'))


class Statistics(unittest.TestCase):
    def test_latency_breakdown_uses_only_measured_stages(self):
        from summarize_trials import aggregate
        row = dict(arrived=True, collision=False, time_s=10., reason='')
        out = aggregate([dict(row, latency_ms=[180.]),
                         dict(row, latency_ms=[90., 100.], decision_to_start_ms=[64., 65.],
                              start_to_active_ms=[-1., 8.])], 60)
        self.assertEqual(out['latency_ms']['p95'], 180.)
        self.assertEqual(out['decision_to_start_ms']['p95'], 65.)
        self.assertEqual(out['start_to_active_ms']['p50'], -1.)
        self.assertIsNone(out['input_to_launch_ms']['p95'])

    def test_match_the_seed_even_when_one_corridor_rejects_it(self):
        from score_trial import diagnostics
        from summarize_trials import compare
        import numpy as np
        spec = dict(body=[.6, .4], offset=[0, 0], actors=[dict(radius=.3)], walls=[])

        def row(group, start, accepted, speed=1., actor_x=2.):
            seed = [[start, 0., 0., 0., speed, 0.], [start+.1, .1, 0., 0., speed, 0.]]
            final = [[start, 0., 0., 0.], [start+.05, .05, 0., 0.], [start+.2, .15, 0., 0.]]
            candidate = dict(seed_profile=seed, path=final if accepted else [], accepted=accepted)
            rec = dict(t0=start, decisions=[dict(candidates=[candidate])])
            truth = np.array([[start+t, actor_x, 0.] for t in (0, .1, .2)])
            stats = diagnostics(spec, rec, truth, start+.2)
            return dict(stats, seed=1, group=group, complete=True, collision=False,
                        arrived=True, time_s=5.)

        a, b = row('C3_P2', 12., True), row('C1_P2', 10., False)
        result = compare([a, b], 'C3_P2', 'C1_P2', [1])
        self.assertEqual(result['seed_profile_coverage'][1],
                         dict(test=1, base=1, common=1, same_label=1))
        self.assertEqual(result['false_rejection_counts'][1], (-1, 1))
        self.assertEqual(result['false_rejection_delta'], -1.)
        self.assertEqual(result['false_rejection_ci'], [-1., -1.])
        # A different incoming speed cannot be paired by matching geometry.
        mismatch = compare([a, row('C1_P2', 10., False, .8)], 'C3_P2', 'C1_P2', [1])
        self.assertEqual(mismatch['seed_profile_coverage'][1]['common'], 0)
        self.assertEqual(mismatch['false_rejection_counts'][1], (0, 0))
        self.assertNotIn('false_rejection_delta', mismatch)
        # A shared profile with contradictory ground truth cannot be labelled.
        conflict = compare([a, row('C1_P2', 10., False, actor_x=0.)], 'C3_P2', 'C1_P2', [1])
        self.assertEqual(conflict['seed_profile_coverage'][1],
                         dict(test=1, base=1, common=1, same_label=0))
        self.assertNotIn('false_rejection_delta', conflict)
        self.assertNotIn('miss_delta', conflict)

    def test_include_failures(self):
        from summarize_trials import aggregate
        rows = [dict(arrived=t is not None, collision=c, time_s=t, reason=r)
                for t, c, r in [(8, False, ''), (12, False, ''),
                                (None, True, 'COLLISION'), (None, False, 'TIMEOUT')]]
        out = aggregate(rows, 60)
        self.assertEqual(out['arrival_rate'], .5)
        self.assertEqual(out['collision_rate'], .25)
        self.assertEqual(out['time_p95_s'], 60)
        self.assertEqual(out['success_s'], [8, 12])
        self.assertEqual(out['failures'], dict(COLLISION=1, TIMEOUT=1))

    def test_orphan_score_and_changed_settings(self):
        from run_trials import manifest
        from summarize_trials import read_result
        from tempfile import TemporaryDirectory
        import json
        spec = manifest('four')[0]
        with TemporaryDirectory() as folder:
            trial = Path(folder)
            (trial / 'score.json').write_text(json.dumps(dict(arrived=True, time_s=1, collision=False,
                                                              complete=True, reason='')))
            self.assertFalse(read_result(trial, spec)['complete'])
            (trial / 'spec.json').write_text(json.dumps(dict(spec, budget_ms=500)))
            (trial / 'record.json').write_text('{}')
            self.assertEqual(read_result(trial, spec)['reason'], 'SPEC_MISMATCH')
            (trial / 'spec.json').write_text(json.dumps(spec))
            (trial / 'record.json').write_text(json.dumps(dict(params={'budget_ms': 500})))
            self.assertEqual(read_result(trial, spec)['reason'], 'PARAMS_MISMATCH')

    def test_controller_exit(self):
        from summarize_trials import aggregate, read_result
        from tempfile import TemporaryDirectory
        with TemporaryDirectory() as folder:
            trial = Path(folder)
            (trial / 'control_lost.json').write_text('{"reason":"CONTROL_LOST"}')
            row = read_result(trial, dict(cutoff=60))
            out = aggregate([row], 60)
        self.assertEqual(out['failures']['CONTROL_LOST'], 1)
        self.assertEqual(out['arrival_rate'], 0)
        self.assertIsNone(out['collision_rate'])
        self.assertEqual(out['time_p95_s'], 60)

    def test_failure_preserves_measured_contact_only_with_matching_inputs(self):
        import json
        from tempfile import TemporaryDirectory
        from summarize_trials import aggregate, read_result
        spec = dict(group='original', cutoff=60, goal=[8., 0.], body=[.6, .4],
                    offset=[20., 0.], walls=[], actors=[dict(radius=.3)])
        rec = dict(params=dict(enabled=False), control_params=dict(enabled=False),
                   t0=10., odom=[[10., 0., 0., 0., 0.], [10.02, 0., 0., 0., 0.]],
                   truth=[[10., 19., 0.], [10.02, 21., 0.]])
        with TemporaryDirectory() as tmp:
            trial = Path(tmp)
            (trial / 'spec.json').write_text(json.dumps(spec))
            (trial / 'record.json').write_text(json.dumps(rec))
            (trial / 'failure.txt').write_text('RECORDER_EXIT')
            for failure in ('RECORDER_EXIT', 'CONTROL_LOST'):
                if failure == 'CONTROL_LOST':
                    (trial / 'control_lost.json').write_text('{}')
                row = read_result(trial, spec)
                self.assertEqual(row['reason'], failure)
                self.assertFalse(row['complete'])
                self.assertFalse(row['arrived'])
                self.assertEqual(row['time_s'], 60)
                self.assertIs(row['collision'], True)
                self.assertEqual(row['contacts'], 1)
                self.assertAlmostEqual(row['first_contact_s'], .004, places=5)
                self.assertEqual(aggregate([row], 60)['collisions'], 1)
            self.assertIsNone(read_result(trial, dict(spec, cutoff=30))['collision'])
            for record in (dict(rec, params=dict(enabled=True)), dict(rec, truth=[]),
                           dict(rec, truth=[[10., 19., 0.], [10.02, 19., 0.]])):
                (trial / 'record.json').write_text(json.dumps(record))
                row = read_result(trial, spec)
                self.assertEqual(row['reason'], 'CONTROL_LOST')
                self.assertIsNone(row['collision'])
                self.assertIsNone(aggregate([row], 60)['collision_rate'])

            # Complete evidence up to a measured arrival still cannot
            # override a failure reported independently by the guard.
            graph = [['/trial/cloud', ['/fast_planner_node']]]
            times = (10., 10.01, 10.02)
            rec.update(odom=[[t, 8., 0., 0., 0.] for t in times],
                       commands=[[t, 0., 0.] for t in times],
                       truth=[[t, 19., 0.] for t in times],
                       graph=graph, end_graph=graph, goals=[[10., [[8., 0.]]]],
                       clouds=[[10., 123]])
            (trial / 'record.json').write_text(json.dumps(rec))
            row = read_result(trial, spec)
            self.assertIs(row['collision'], False)
            self.assertFalse(row['arrived'])
            self.assertFalse(row['complete'])
            self.assertEqual(row['reason'], 'CONTROL_LOST')
            self.assertEqual(row['time_s'], 60)

    def test_original_is_a_required_descriptive_reference(self):
        from run_trials import manifest
        from summarize_trials import summarize
        import json
        from tempfile import TemporaryDirectory
        from unittest.mock import patch
        rows = [r for r in manifest() if r['scene'] == 'fork' and r['seed'] == 1]
        summary = dict(suite='matrix', partial=False, runs=rows, hypotheses=[],
                       groups=[r['group'] for r in rows], seeds=[1], scenes=['fork'])
        def measurement(_, spec):
            return dict(spec, complete=True, arrived=True, time_s=15., collision=False, reason='')
        with TemporaryDirectory() as tmp, patch('summarize_trials.read_result', measurement):
            root = Path(tmp)
            (root / 'manifest.json').write_text(json.dumps(summary))
            report = summarize(root)
            self.assertTrue(report['complete'])
            self.assertFalse(report['scenes']['fork']['pairs']['C3_P3-original']['valid'])
            summary['runs'] = [r for r in rows if r['group'] != 'original']
            (root / 'manifest.json').write_text(json.dumps(summary))
            self.assertFalse(summarize(root)['complete'])

    def test_interrupted_report_preserves_previous_summary(self):
        import json
        from tempfile import TemporaryDirectory
        from unittest.mock import patch
        from summarize_trials import summarize
        with TemporaryDirectory() as folder:
            root = Path(folder)
            manifest = dict(suite='four', partial=True, runs=[], scenes=[], groups=[], seeds=[],
                            hypotheses=[])
            (root / 'manifest.json').write_text(json.dumps(manifest))
            report = root / 'report.json'
            report.write_text('{"runs": 1}')
            with patch.object(Path, 'replace', side_effect=OSError('interrupted')), \
                    self.assertRaises(OSError):
                summarize(root)
            self.assertEqual(report.read_text(), '{"runs": 1}')
