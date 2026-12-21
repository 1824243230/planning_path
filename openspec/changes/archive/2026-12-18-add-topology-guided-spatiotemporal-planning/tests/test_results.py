"""Cross-check the exported study without requiring the local ROS workspace."""
from collections import Counter
import csv
import itertools
import json
from pathlib import Path
import unittest

import numpy as np


SCENES = ('static', 'cross', 'fork', 'hold', 'blind', 'oncoming', 'slow', 'multiple',
          'noise', 'dropout', 'acceleration', 'unavoidable')
GROUPS = ('original', 'prediction', 'A', 'C0_P2', 'C1_P2', 'C2_P2', 'C3_P1', 'C3_P2',
          'C3_P3', 'no_retime', 'no_margin')
COMPARISONS = ('C3_P2-C0_P2', 'C3_P2-C1_P2', 'C3_P2-C2_P2', 'C3_P2-C3_P1',
               'C3_P3-C3_P2', 'C3_P3-no_retime', 'C3_P3-no_margin', 'C3_P3-original',
               'A-prediction')


def table(name):
    with Path(__file__).with_name(name + '.csv').open(newline='') as stream:
        return list(csv.DictReader(stream))


class MatrixResults(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.rows = table('outcomes')
        cls.runs = {(r['scene'], r['group'], int(r['seed'])): r for r in cls.rows}

    def test_registration_and_failures(self):
        self.assertEqual(len(self.rows), 2640)
        self.assertEqual(set(self.runs), set(itertools.product(SCENES, GROUPS, range(1, 21))))
        for (scene, group, seed), row in self.runs.items():
            self.assertEqual(row['id'], f'{scene}-{seed:02d}-{group}')
            self.assertEqual(row['budget_enforced'], str(group != 'original'))
            if row['arrived'] == 'True':
                self.assertEqual(row['collision'], 'False')
                self.assertLessEqual(float(row['time_s']), 60)
                self.assertFalse(row['reason'])
            else:
                self.assertEqual(float(row['time_s']), 60)
                self.assertTrue(row['reason'])
            if row['partial_contact_s']:
                self.assertFalse(row['collision'])
                self.assertEqual(row['complete'], 'False')
                self.assertTrue(0 <= float(row['partial_contact_s']) <= float(row['evaluation_end_s']))
            self.assertIn(row['late_adoptions'], ('', '0'))
            self.assertIn(row['invalid_commits'], ('', '0'))

    def test_denominators_and_observed_contacts(self):
        groups = table('groups')
        self.assertCountEqual([(g['scene'], g['group']) for g in groups],
                              itertools.product(SCENES, GROUPS))
        for g in groups:
            rows = [self.runs[g['scene'], g['group'], i] for i in range(1, 21)]
            self.assertEqual(int(g['n']), 20)
            self.assertEqual(int(g['arrivals']), sum(r['arrived'] == 'True' for r in rows))
            self.assertEqual(json.loads(g['failures']), Counter(r['reason'] for r in rows if r['reason']))
            self.assertEqual(float(g['time_p95_s']), sorted(float(r['time_s']) for r in rows)[18])
            known = sum(r['collision'] == 'True' for r in rows)
            additional = sum(bool(r['partial_contact_s']) for r in rows)
            missing = sum(not r['collision'] for r in rows)
            self.assertEqual(int(g['confirmed_collisions']), known + additional)
            self.assertEqual(int(g['unresolved_collision']), missing - additional)
            self.assertEqual(g['collision_rate'], '' if missing else str(known / 20))
            if g['group'] == 'original':
                self.assertFalse(g['control_metrics_n'])
                continue
            count = 0
            for row in rows:
                ok = int(row['command_samples']) >= 2 and float(row['max_command_gap_ms']) <= 100 + 1e-6
                self.assertEqual(row['command_coverage'], str(ok))
                if not ok:
                    self.assertEqual(row['complete'], 'False')
                    self.assertEqual(row['arrived'], 'False')
                    self.assertFalse(row['peak_steer_rad'] or row['jerk_sq_integral'])
                count += int(ok)
            self.assertEqual(int(g['control_metrics_n']), count)
            for metric in ('peak_steer_rad', 'jerk_sq_integral'):
                values = [float(r[metric]) for r in rows if r[metric]]
                self.assertEqual(len(values), count)
                self.assertEqual(float(g[metric + '_mean']), sum(values) / count)

    def test_paired_intervals(self):
        pairs = table('pairs')
        self.assertCountEqual([(p['scene'], p['comparison']) for p in pairs],
                              itertools.product(SCENES, COMPARISONS))
        draws = np.random.default_rng(1).integers(0, 20, (2000, 20))
        for p in pairs:
            names = p['comparison'].split('-')
            rows = [[self.runs[p['scene'], g, i] for i in range(1, 21)] for g in names]
            complete = all(r['complete'] == 'True' and r['collision'] for r in sum(rows, []))
            valid = complete and 'original' not in names
            self.assertEqual(p['valid'], str(valid))
            self.assertEqual(p['descriptive_only'], str(complete and not valid))
            times = np.array([[float(r['time_s']) for r in group] for group in rows])
            for i, delta in enumerate(times[0] - times[1]):
                value = p[f'seed_{i+1:02d}_s']
                self.assertEqual(float(value) if value else None, delta if complete else None)
            if not valid:
                self.assertTrue(p['issues'])
                self.assertFalse(p['p95_delta_s'] or p['p95_lower_s'] or p['p95_upper_s'])
                continue
            for field in ('arrived', 'collision'):
                n = [sum(r[field] == 'True' for r in group) for group in rows]
                key = 'arrivals_delta' if field == 'arrived' else 'collisions_delta'
                self.assertEqual(int(p[key]), n[0] - n[1])
            # The 19th time is the second largest of 20. Resample both groups
            # with the same indices, then take nearest ranks 50 and 1950.
            a, b = np.partition(times[:, draws], -2, axis=-1)[:, :, -2]
            samples = sorted(a - b)
            self.assertEqual(float(p['p95_delta_s']), sorted(times[0])[-2] - sorted(times[1])[-2])
            self.assertEqual(float(p['p95_lower_s']), samples[49])
            self.assertEqual(float(p['p95_upper_s']), samples[1949])
