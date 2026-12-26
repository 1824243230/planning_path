#!/usr/bin/env python3
"""Runs all four sessions against the built stack, never on the rostest master."""
import json
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'scripts'))


@unittest.skipUnless(__name__ == '__main__', 'run via rostest closed_loop.test')
class ClosedLoop(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        results = os.getenv('ROS_TEST_RESULTS_DIR')
        if results:
            Path(results).mkdir(parents=True, exist_ok=True)
        folder = Path(tempfile.mkdtemp(prefix='tgh-four-', dir=results))
        proc = subprocess.run([sys.executable, str(ROOT / 'scripts/run_trials.py'), '--suite',
                               'four', '--out', str(folder), '--execute'])
        cls.folder = folder
        cls.proc = proc
        cls.bag = folder / 'cross-01-C3_P3/inputs.bag'

    def test_closed_loop_four(self):
        from run_trials import FOUR
        folder, proc = self.folder, self.proc
        report = json.loads((folder / 'report.json').read_text())
        self.assertEqual(set(FOUR), set(report['scenes']))
        for scene in FOUR:
            row = json.loads((folder / (scene + '-01-C3_P3/score.json')).read_text())
            with self.subTest(scene=scene, records=str(folder)):
                self.assertTrue(row['isolated'])
                self.assertFalse(row['collision'])
                self.assertGreater(row['clearance_m'], 0)
                self.assertEqual(row['late_adoptions'], 0)
                self.assertTrue(row['arrived'], row['reason'])
                self.assertTrue(row['behavior'])
                self.assertTrue(row['latency_ms'])
                for key in ('observation_to_decision_ms', 'decision_to_start_ms', 'start_to_active_ms',
                            'input_to_launch_ms', 'launch_to_decision_ms', 'input_to_active_ms'):
                    self.assertEqual(len(row[key]), len(row['latency_ms']), key)
                for source, latest in zip(row['input_to_active_ms'], row['latency_ms']):
                    self.assertGreaterEqual(source, latest)
                self.assertTrue(report['scenes'][scene]['functional_pass'])
        self.assertEqual(proc.returncode, 0, str(folder))

    def test_truth_isolation(self):
        from run_trials import run_replay
        from record_trial import verify_replays
        source = Path(self.bag)
        self.assertTrue(source.is_file())
        self.assertTrue(verify_replays(run_replay(source.parent / 'replay', source, 240)))


if __name__ == '__main__':
    import rostest
    rostest.rosrun('traj_analysis', 'closed_loop', ClosedLoop)
