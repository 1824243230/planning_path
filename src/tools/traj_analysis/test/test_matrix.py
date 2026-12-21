import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'scripts'))


class SourceVersion(unittest.TestCase):
    def test_source_changes_without_git(self):
        from tempfile import TemporaryDirectory
        from unittest.mock import patch
        from run_trials import version
        with TemporaryDirectory() as folder:
            root = Path(folder)
            package = root / 'src/tools/traj_analysis'
            script = package / 'scripts/run_trials.py'
            planner = root / 'src/planning/plan_manage/src/planner.cpp'
            for path in (script, planner):
                path.parent.mkdir(parents=True)
                path.write_text('original')
            with patch('run_trials.package_dir', return_value=package):
                original = version()
                self.assertIsNone(original['git'])
                self.assertEqual(len(original['sources_sha256']), 64)
                (root / '.git').mkdir()
                (root / 'build.py').write_text('ignored')
                self.assertEqual(version(), original)
                script.write_text('edited')
                changed = version()
                self.assertNotEqual(changed, original)
                planner.write_text('edited')
                self.assertNotEqual(version(), changed)

    def test_installed_package_skips_source_scan(self):
        from unittest.mock import patch
        from run_trials import version
        package = Path('/opt/ros/noetic/share/traj_analysis')
        with patch('run_trials.package_dir', return_value=package), \
                patch.object(Path, 'rglob', side_effect=AssertionError('unexpected scan')):
            self.assertEqual(version(), {'git': None})


class Matrix(unittest.TestCase):
    def test_paired_matrix(self):
        from run_trials import manifest, launch_args
        from summarize_trials import compare
        cases = manifest()
        rows = [r for r in cases if r['scene'] == 'fork']
        self.assertEqual(len(cases), 2640)
        self.assertEqual(len(rows), 220)
        self.assertEqual({r['seed'] for r in rows}, set(range(1, 21)))
        group = {r['group']: r for r in rows if r['seed'] == 1}
        self.assertEqual(set(group), {'original', 'prediction', 'A', 'no_retime', 'no_margin',
                                      'C0_P2', 'C1_P2', 'C2_P2', 'C3_P2', 'C3_P1', 'C3_P3'})
        self.assertEqual({r['budget_ms'] for r in rows}, {100})
        for g in group.values():
            self.assertIn('map_size_x:=30.0', launch_args(g))
            self.assertIn('map_size_y:=30.0', launch_args(g))
        self.assertIn('kino_replan.launch', launch_args(group['original']))
        self.assertIn('time_optimization:=false', launch_args(group['no_retime']))
        self.assertIn('margin_weight:=0.0', launch_args(group['no_margin']))
        for row in rows:
            row.update(arrived=True, collision=False, complete=True,
                       time_s=10 if row['group'] == 'C3_P3' else 20)
        result = compare(rows, 'C3_P3', 'C3_P2', list(range(1, 21)))
        self.assertTrue(result['valid'])
        self.assertEqual(result['p95_ci_s'], [-10, -10])
        self.assertEqual(len(result['deltas_s']), 20)
        original = compare(rows, 'C3_P3', 'original', list(range(1, 21)))
        self.assertFalse(original['valid'])
        self.assertTrue(original['descriptive_only'])
        self.assertNotIn('p95_ci_s', original)
        self.assertEqual(len(original['deltas_s']), 20)
        self.assertFalse(group['original']['budget_enforced'])
        self.assertTrue(all(r['budget_enforced'] for g,r in group.items() if g != 'original'))
        group['C3_P2']['budget_ms'] += 1
        self.assertFalse(compare(rows, 'C3_P3', 'C3_P2', list(range(1, 21)))['valid'])

    def test_truth_isolation_and_missing_pair(self):
        from run_trials import manifest
        from summarize_trials import compare
        rows = [r for r in manifest() if r['scene'] == 'cross' and r['seed'] == 1
                and r['group'] in ('C1_P2', 'C3_P2')]
        for r in rows:
            r.update(arrived=True, collision=False, complete=True, time_s=9)
        self.assertFalse(compare(rows[:1], 'C3_P2', 'C1_P2', [1])['valid'])
        rows[0]['collision'] = None
        self.assertFalse(compare(rows, 'C3_P2', 'C1_P2', [1])['valid'])

    def test_resume_only_missing_sessions(self):
        from run_trials import manifest, prepare_runs
        from tempfile import TemporaryDirectory
        import json
        runs = manifest('four')
        registration = dict(suite='four', resources={'threads': 1}, version={'git': 'initial'},
                            runs=runs)
        with TemporaryDirectory() as temp:
            root = Path(temp)
            self.assertEqual(prepare_runs(root, registration, False), runs)
            measured = root / runs[0]['id']
            measured.mkdir()
            (measured / 'score.json').write_text(json.dumps(dict(arrived=False, reason='COLLISION')))
            partial = root / runs[1]['id']
            partial.mkdir()
            self.assertEqual(prepare_runs(root, registration, True), runs[2:])
            self.assertEqual(json.loads((measured / 'score.json').read_text())['reason'], 'COLLISION')
            for key in ('resources', 'version', 'runs'):
                with self.assertRaises(ValueError):
                    prepare_runs(root, dict(registration, **{key: None}), True)
            with self.assertRaises(ValueError):
                prepare_runs(root, registration, False)
            (root / 'dynamic_trials.yaml').write_text('changed: true')
            with self.assertRaises(ValueError):
                prepare_runs(root, registration, True)

    def test_invalid_wall_timeout(self):
        import contextlib
        import io
        from tempfile import TemporaryDirectory
        from unittest.mock import patch
        from run_trials import main
        for value in ('0', '-1', 'inf', 'nan'):
            with TemporaryDirectory() as temp, self.subTest(timeout=value):
                with patch.object(sys, 'argv', ['run_trials', '--out', temp, '--timeout', value]), \
                        contextlib.redirect_stderr(io.StringIO()), self.assertRaises(SystemExit) as error:
                    main()
                self.assertEqual(error.exception.code, 2)
                self.assertFalse(list(Path(temp).iterdir()))

    def test_sigterm_cleanup_without_ros(self):
        from tempfile import TemporaryDirectory
        from unittest.mock import Mock, patch, call
        import signal
        from run_trials import manifest, session, shutdown_request
        with TemporaryDirectory() as temp:
            folder = Path(temp) / 'trial'
            master, launch, capture = Mock(), Mock(), Mock()
            capture.poll.side_effect = lambda: shutdown_request(signal.SIGTERM, None)
            with patch('run_trials.start_master', return_value=master), \
                    patch('run_trials.subprocess.Popen', side_effect=[launch, capture]), \
                    patch('run_trials.stop') as stop, self.assertRaises(KeyboardInterrupt):
                session(folder, manifest('four')[0], 240)
            self.assertEqual(stop.call_args_list, [call(capture), call(launch), call(master)])
            self.assertEqual((folder / 'failure.txt').read_text(), 'INTERRUPTED')

    def test_parallel_registration_and_resume(self):
        import contextlib
        import io
        import json
        from tempfile import TemporaryDirectory
        from unittest.mock import patch
        from run_trials import main

        def invoke(folder, *args):
            with patch.object(sys, 'argv', ['run_trials', '--out', str(folder), *args]), \
                    patch('run_trials.version', return_value={'git': 'fixed'}), \
                    contextlib.redirect_stderr(io.StringIO()):
                return main()

        with TemporaryDirectory() as temp:
            root = Path(temp)
            for count in ('0', '-1', '5'):
                with self.assertRaises(SystemExit):
                    invoke(root, '--jobs', count)
            self.assertEqual(invoke(root / 'default'), 0)
            self.assertEqual(invoke(root / 'parallel', '--jobs', '4'), 0)
            default, parallel = [json.loads((root / p / 'manifest.json').read_text())
                                 for p in ('default', 'parallel')]
            self.assertEqual(default['resources']['jobs'], 1)
            self.assertEqual(parallel['resources']['jobs'], 4)
            self.assertEqual(parallel['resources']['threads'], 1)
            self.assertEqual(parallel['resources']['wall_timeout_s'], 240.)
            self.assertNotEqual(default['runs'][0]['resources'], parallel['runs'][0]['resources'])
            self.assertEqual([r['protocol'] for r in default['runs']],
                             [r['protocol'] for r in parallel['runs']])
            for args in (('--jobs', '2'), ('--jobs', '4', '--timeout', '120')):
                with patch('run_trials.session') as session, self.assertRaises(SystemExit):
                    invoke(root / 'parallel', '--resume', '--execute', *args)
                session.assert_not_called()

    def test_fixed_parallelism_and_cancellation(self):
        import threading
        from unittest.mock import patch
        from tempfile import TemporaryDirectory
        from run_trials import execute_runs, manifest
        runs = manifest('four')
        started = []
        barrier = threading.Barrier(2, timeout=5)

        def interrupt(folder, spec, timeout, save_inputs, cancel):
            folder.mkdir()
            started.append(spec['id'])
            barrier.wait()
            if spec == runs[0]:
                raise KeyboardInterrupt
            self.assertTrue(cancel.wait(5))

        with TemporaryDirectory() as temp, patch('run_trials.session', side_effect=interrupt):
            with self.assertRaises(KeyboardInterrupt):
                execute_runs(Path(temp), runs, 'four', 240., 2)
            self.assertCountEqual(started, [r['id'] for r in runs[:2]])
            self.assertEqual(set(Path(temp).iterdir()), {Path(temp) / r['id'] for r in runs[:2]})

    def test_cancel_after_launch_before_capture(self):
        import threading
        from unittest.mock import Mock, patch, call
        from tempfile import TemporaryDirectory
        from run_trials import session, manifest
        cancel = threading.Event()
        master, launch = Mock(), Mock()

        def start(*args, **kwargs):
            cancel.set()
            return launch

        with TemporaryDirectory() as temp:
            folder = Path(temp) / 'trial'
            with patch('run_trials.start_master', return_value=master), \
                    patch('run_trials.subprocess.Popen', side_effect=start) as popen, \
                    patch('run_trials.stop') as stop, self.assertRaises(KeyboardInterrupt):
                session(folder, manifest('four')[0], 240, cancel=cancel)
            self.assertEqual(popen.call_count, 1)
            self.assertEqual(stop.call_args_list, [call(None), call(launch), call(master)])
            self.assertEqual((folder / 'failure.txt').read_text(), 'INTERRUPTED')

    def test_detached_process_cleanup_is_private(self):
        import os
        import subprocess
        import uuid
        from tempfile import TemporaryDirectory
        from run_trials import stop_orphans
        token = uuid.uuid4().hex
        with TemporaryDirectory() as temp:
            procs = []
            try:
                for marker in (token, uuid.uuid4().hex):
                    procs.append(subprocess.Popen(
                        [sys.executable, '-B', '-c', 'import time; time.sleep(10)'],
                        cwd=temp, env=dict(os.environ, TGH_TRIAL_TOKEN=marker),
                        start_new_session=True, stderr=subprocess.DEVNULL))
                stop_orphans(Path(temp), token)
                self.assertIsNotNone(procs[0].wait(2))
                self.assertIsNone(procs[1].poll())
            finally:
                for proc in procs:
                    if proc.poll() is None:
                        proc.terminate()
                    proc.wait(2)

    def test_replay_order_and_four_input_bag(self):
        from unittest.mock import patch
        from run_trials import execute_runs, manifest, run_replay
        folder = Path('/unused')
        with patch('run_trials.session', side_effect=lambda *a, **kw: kw['mode']):
            self.assertEqual(run_replay(folder, 'a.bag', 240, 3), ['on', 'off', 'opposite'])
        with patch('run_trials.session', return_value={'reason': '', 'time_s': 1}) as session:
            for suite in ('four', 'matrix'):
                session.reset_mock()
                execute_runs(folder, manifest('four'), suite, 240, 4)
                self.assertEqual(len(session.call_args_list), 4)
                for call in session.call_args_list:
                    self.assertEqual(call.kwargs['save_inputs'],
                                     suite == 'four' and call.args[1]['scene'] == 'cross')
