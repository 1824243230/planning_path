import unittest

from export_matrix import decisions, paired


class ExportMatrix(unittest.TestCase):
    def test_control_window_excludes_warmup_and_postroll(self):
        from export_matrix import control_window
        rec = dict(t0=10., commands=[[t, 0., 0.] for t in (9., 10., 10.05, 10.05, 10.1, 11.)])
        full = control_window(rec, .1)
        self.assertEqual(full['command_samples'], 3)
        self.assertAlmostEqual(full['max_command_gap_ms'], 50.)
        self.assertTrue(full['command_coverage'])
        self.assertFalse(control_window(rec, .3)['command_coverage'])
        self.assertFalse(control_window(dict(rec, commands=[]), .1)['command_coverage'])

    def test_partial_contact_preserves_observed_crossing_without_bridging_gaps(self):
        from export_matrix import partial_contact
        spec = dict(body=[.6, .4], offset=[20, 0], walls=[], actors=[dict(radius=.3)])
        rec = dict(t0=10, odom=[[10 + i / 20, 0, 0, 0] for i in range(25)],
                   truth=[[10, 19, 0], [10.1, 21, 0], [11, 19, 0], [11.1, 21, 0]])
        # The real body first touches at x = -0.6 m, 20% into the crossing.
        self.assertAlmostEqual(partial_contact(spec, rec, 1.2), .02)
        rec['truth'][1][1] = 19
        self.assertAlmostEqual(partial_contact(spec, rec, 1.2), 1.02)
        self.assertIsNone(partial_contact(spec, rec, 1.01))
        rec['truth'][2][1] = 21
        self.assertIsNone(partial_contact(spec, rec, 1.2))
        self.assertIsNone(partial_contact(spec, dict(rec, truth=[]), 1.2))

    def test_partial_contact_needs_overlapping_measurements(self):
        from export_matrix import partial_contact
        spec = dict(body=[.6, .4], offset=[20, 0], walls=[], actors=[dict(radius=.3)])
        rec = dict(t0=10, odom=[[10, 0, 0, 0], [10.3, 0, 0, 0]],
                   truth=[[10.04, 19, 0], [10.14, 21, 0]])
        self.assertIsNone(partial_contact(spec, rec, .3))
        rec['odom'].insert(1, [10.08, 0, 0, 0])
        self.assertAlmostEqual(partial_contact(spec, rec, .3), .06)

    def test_no_imputation(self):
        missing = paired(dict(valid=False, issues=['11: missing evidence']))
        self.assertEqual(missing['valid'], False)
        self.assertIsNone(missing['miss_n'])
        self.assertNotIn('seed_11_s', missing)
        row = paired(dict(valid=True, deltas_s={'1': -2, '2': 4}, p95_delta_s=0,
                          p95_ci_s=[-2, 4], false_rejection_counts={'1': [0, 4], '2': [0, 0]},
                          miss_counts={'1': [0, 0], '2': [0, 0]}))
        self.assertEqual(row['seed_01_s'], -2)
        self.assertEqual(row['p95_lower_s'], -2)
        self.assertEqual(row['false_rejection_n'], 4)
        self.assertEqual(row['false_rejection_seeds'], 1)
        self.assertEqual(row['miss_n'], 0)
        self.assertIsNone(row['miss_delta'])

    def test_publications(self):
        ok = dict(stamp=2., trajectory_id=1, committed=True, action='YIELD',
                  timeout=False, plan_ms=50., fallback='untrusted-motion')
        bad = dict(ok, stamp=3., action='FAULT', trajectory_id=2, timeout=True)
        rec = dict(t0=1., decisions=[ok, bad], publications=[dict(id=1)])
        first = decisions(rec, 1.5)
        self.assertEqual(first['fallback_decisions'], 1)
        self.assertEqual(first['invalid_commits'], 0)
        self.assertTrue(first['publication_mismatch'])
        all_events = decisions(rec, 2.)
        self.assertEqual(all_events['invalid_commits'], 1)
        self.assertTrue(all_events['publication_mismatch'])
        rec['publications'].append(dict(id=2))
        self.assertFalse(decisions(rec, 2.)['publication_mismatch'])
        rec['publications'].append(dict(id=2))
        self.assertTrue(decisions(rec, 2.)['publication_mismatch'])
