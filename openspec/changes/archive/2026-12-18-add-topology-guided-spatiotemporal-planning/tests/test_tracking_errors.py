import csv
import json
from pathlib import Path
import subprocess
import sys
from tempfile import TemporaryDirectory
import unittest


class TrackingErrors(unittest.TestCase):
    def setUp(self):
        folder = TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        self.root = Path(folder.name)
        self.runs, self.outcomes = [], []
        self.track = dict(id=7, stamp=11., moving=True, trusted=True,
                          x=0., y=0., vx=1., vy=0.)

    def register(self, scene, seed, tracks, truth, actors=1, complete=True, adversarial=False):
        key = dict(id=f'{scene}-{seed:02d}-C3_P3', scene=scene, group='C3_P3', seed=seed)
        spec = dict(key, adversarial=adversarial, offset=[20., -3.], actors=[{}] * actors)
        self.runs.append(spec)
        self.outcomes.append(dict(key, complete=complete, evaluation_end_s=2.))
        if complete:
            path = self.root / spec['id']
            path.mkdir()
            rec = dict(t0=10., truth=truth, params=dict(position_error=.18, velocity_error=.25),
                       decisions=[dict(stamp=11.1, tracks=tracks), dict(stamp=11.2, tracks=tracks),
                                  dict(stamp=12.1, tracks=[dict(self.track, id=100)])])
            (path / 'record.json').write_text(json.dumps(rec))
            (path / 'spec.json').write_text(json.dumps(spec))

    def export(self, suite='matrix'):
        (self.root / 'manifest.json').write_text(json.dumps(dict(suite=suite, runs=self.runs)))
        (self.root / 'report.json').write_text(json.dumps(dict(suite=suite, outcomes=self.outcomes)))
        output = self.root / 'errors.csv'
        result = subprocess.run([sys.executable, '-B', str(Path(__file__).with_name('tracking_errors.py')),
                                 str(self.root), str(output)], capture_output=True, text=True)
        self.assertEqual(result.returncode, 0, result.stderr)
        with output.open(newline='') as stream:
            return {row['scene']: row for row in csv.DictReader(stream)}

    def test_deduplicate_and_measure_with_offset_and_recorded_limits(self):
        # Actor travels 0.1 m in 0.1 s. Only the second run exceeds either limit.
        truth = [[10.95, 19.95, -3.], [11., 20., -3.], [11.05, 20.05, -3.]]
        self.register('cross', 1, [self.track, dict(self.track, id=8, moving=False),
                                   dict(self.track, id=9, trusted=False),
                                   dict(self.track, id=10, stamp=9.)], truth)
        self.register('cross', 2, [dict(self.track, x=.12, y=.16, vy=.3)], truth)
        self.register('cross', 3, [], [], complete=False)
        row = self.export()['cross']
        self.assertEqual(row['incomplete_runs'], '1')
        self.assertEqual(row['observations'], '2')
        for kind, unit, limit, error in [('position', 'm', .18, .2), ('velocity', 'm_s', .25, .3)]:
            self.assertEqual(row[kind + '_n'], '2')
            self.assertEqual(row[kind + '_exceeded'], '1')
            self.assertEqual(float(row[kind + '_rate']), .5)
            self.assertAlmostEqual(float(row[kind + '_limit_' + unit]), limit)
            self.assertAlmostEqual(float(row[kind + '_p95_' + unit]), error)

    def test_interpolate_fresh_truth_only_and_never_extrapolate(self):
        self.register('cross', 1, [self.track], [[10.9, 19.9, -3.], [11.1, 20.1, -3.]])
        self.register('blind', 1, [self.track], [[10.899, 20., -3.], [11.1, 20., -3.]])
        self.register('hold', 1, [self.track], [[11., 20., -3.], [11.05, 20., -3.]])
        self.register('fork', 1, [self.track], [[10.79, 20., -3.], [11., 20., -3.],
                                               [11.06, 20., -3.]])
        rows = self.export('four')
        self.assertAlmostEqual(float(rows['cross']['position_p95_m']), 0.)
        self.assertAlmostEqual(float(rows['cross']['velocity_p95_m_s']), 0.)
        self.assertEqual(rows['blind']['observations'], '1')
        self.assertEqual(rows['blind']['position_n'], '0')
        self.assertEqual(rows['blind']['position_rate'], '')
        self.assertEqual(rows['hold']['position_n'], '1')
        self.assertEqual(rows['hold']['velocity_n'], '0')
        self.assertEqual(rows['hold']['velocity_rate'], '')
        self.assertEqual(rows['fork']['position_n'], '1')
        self.assertEqual(rows['fork']['velocity_n'], '0')

    def test_keep_same_nearest_actor_for_velocity(self):
        # First actor travels in the opposite direction. Independently choosing
        # the nearest velocity would hide this discrepancy.
        self.register('adversary', 1, [self.track], [[10.95, 20.05, -3., 19.96, -3.],
                      [11., 20., -3., 20.01, -3.], [11.05, 19.95, -3., 20.06, -3.]],
                      actors=2, adversarial=True)
        row = self.export()['adversary']
        self.assertEqual(row['adversarial'], 'True')
        self.assertEqual(row['actors'], '2')
        self.assertEqual(row['position_exceeded'], '0')
        self.assertAlmostEqual(float(row['velocity_p95_m_s']), 2.)
        self.assertEqual(row['velocity_exceeded'], '1')

    def test_at_recorded_bounds_and_no_actor(self):
        truth = [[10.95, 19.95, -3.], [11., 20., -3.], [11.05, 20.05, -3.]]
        self.register('cross', 1, [dict(self.track, x=.2, vx=.75)], truth)
        path = self.root / 'cross-01-C3_P3/record.json'
        rec = json.loads(path.read_text())
        rec['params']['position_error'] = .2
        path.write_text(json.dumps(rec))
        self.register('static', 1, [self.track], [[11.]], actors=0)
        rows = self.export()
        for kind in ('position', 'velocity'):
            self.assertEqual(rows['cross'][kind + '_exceeded'], '0')
            self.assertEqual(rows['static'][kind + '_rate'], '')
