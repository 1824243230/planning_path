import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'scripts'))


class Isolation(unittest.TestCase):
    def test_truth_isolation(self):
        from record_trial import audit_graph, verify_replays
        graph = [['/jackal/velodyne/velodyne_points', ['/fast_planner_node']],
                 ['/gazebo/model_states', ['/trial_recorder']]]
        record = dict(graph=graph, cloud_sha='e8', choices=[[1, 'TRACK', 7, []]])
        variants = [dict(record, truth=mode, truth_sha=mode, truth_count=int(mode != 'off')) for mode in ('on', 'off', 'opposite')]
        self.assertTrue(verify_replays(variants))
        self.assertFalse(verify_replays(variants + [variants[0]]))
        self.assertFalse(verify_replays([dict(r, truth_count=0) for r in variants]))
        self.assertFalse(verify_replays([dict(r, truth_sha='same') for r in variants]))
        faults = [dict(r, choices=[[1, 'FAULT', 0, []]]) for r in variants]
        self.assertFalse(verify_replays(faults))
        variants[-1]['choices'] = [[1, 'HOLD', 1, []]]
        self.assertFalse(verify_replays(variants))
        self.assertFalse(verify_replays([dict(r, choices=[]) for r in variants]))
        for topic in ('/gazebo/model_states', '/trial/truth', '/gazebo/link_states'):
            self.assertFalse(audit_graph(graph + [[topic, ['/fast_planner_node']]]))
        self.assertFalse(audit_graph([]))

    def test_replay_clock(self):
        from record_trial import frame_times
        latest = 0.
        for stamp in [1.174, 1.273, 1.373, 1.474, 1.573]:
            receive, plan = frame_times(stamp, latest)
            self.assertGreater(receive, stamp + .01)
            self.assertGreater(plan, receive)
            self.assertLess(plan - stamp, .08)
            if latest:
                self.assertLess(receive, latest + .1)
                self.assertGreater(plan, latest + .1)
            latest = plan

    def test_replay_short_startup_interval(self):
        from record_trial import frame_times
        # The first scans in a real Gazebo recording were only 29 ms apart.
        latest = previous = 0.
        for stamp in (.173, .202, .301, .400, .500, .600, .700, .800, .901, 1.001, 1.101):
            planning = stamp > .901
            receive, plan = frame_times(stamp, latest, previous, planning=planning)
            self.assertGreater(receive, latest)
            self.assertGreaterEqual(receive, stamp + .020)
            self.assertLess(receive, plan)
            if planning:
                self.assertGreater(plan, latest + .1)
            if stamp == .901:
                # The last recorded odometry before this first goal frame.
                self.assertLessEqual(plan - .869, .1)
            self.assertLess(plan - stamp, .08)
            previous, latest = stamp, plan

    def test_replay_duplicate_scan(self):
        from record_trial import frame_times
        _, instant = frame_times(15.042, 14.994118)
        self.assertIsNone(frame_times(15.042, instant, 15.042))
        self.assertIsNone(frame_times(15.02, instant, 15.042))
        receive, next_plan = frame_times(15.142, instant, 15.042)
        self.assertGreater(receive, instant)
        self.assertLess(next_plan-15.142, .08)

    def test_no_master_reuse(self):
        from run_trials import isolated_env
        import os
        from tempfile import TemporaryDirectory
        from unittest.mock import patch
        with TemporaryDirectory() as temp, patch.dict(os.environ, {
                'ROS_MASTER_URI': 'http://192.0.2.2:11311', 'ROS_HOSTNAME': 'test.invalid'}):
            env = isolated_env(Path(temp))
            self.assertTrue(env['ROS_MASTER_URI'].startswith('http://127.0.0.1:'))
            self.assertTrue(env['GAZEBO_MASTER_URI'].startswith('http://127.0.0.1:'))
            self.assertNotEqual(env['ROS_MASTER_URI'], env['GAZEBO_MASTER_URI'])
            self.assertEqual(env['ROS_IP'], '127.0.0.1')
            self.assertNotIn('ROS_HOSTNAME', env)
            self.assertEqual(env['ROS_HOME'], temp)

    def test_gazebo_avoids_ros_ephemeral_ports(self):
        from run_trials import isolated_env
        from unittest.mock import patch
        from urllib.parse import urlparse
        lo, hi = map(int, Path('/proc/sys/net/ipv4/ip_local_port_range').read_text().split())
        leases = []
        try:
            # Simulate concurrent launchers choosing the very same random ports.
            with patch('random.SystemRandom.sample', lambda _, pool, n: list(pool[:n])):
                sessions = [isolated_env(Path('/tmp'), leases) for _ in range(2)]
            ports = [urlparse(env[k]).port for env in sessions
                     for k in ('ROS_MASTER_URI', 'GAZEBO_MASTER_URI')]
            self.assertEqual(len(set(ports)), 4)
            self.assertFalse(any(lo <= port <= hi for port in ports))
        finally:
            for lock in leases:
                lock.close()

class SimulationEvidence(unittest.TestCase):
    def test_base_pose_excludes_actors(self):
        from types import SimpleNamespace as Row
        from record_trial import base_pose
        base = Row(position=Row(x=20, y=0, z=.1), orientation=Row(x=0, y=0, z=0, w=1))
        msg = Row(name=['actor0'], pose=[None])
        self.assertIsNone(base_pose(msg, .1))
        msg.name.append('simple_box')
        msg.pose.append(base)
        self.assertEqual([.2, 20, 0, .1, 0, 0, 0, 1], base_pose(msg, .2))
