#!/usr/bin/env python3
"""Only terminate the nodelet started as a child of this test's roslaunch."""
import importlib.util
import json
import os
from pathlib import Path
import signal
import subprocess
import tempfile
import time
import unittest
from unittest.mock import patch
import xmlrpc.client

from nav_msgs.msg import Odometry
import rosgraph
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import PointCloud2
from sensor_msgs.point_cloud2 import create_cloud_xyz32
from std_msgs.msg import Header
import rospy
import rostest
from std_msgs.msg import String
from std_srvs.srv import Empty, EmptyResponse


class ControllerExit(unittest.TestCase):
    def test_pause_clock_confirmation(self):
        # Service replies and /clock updates use separate transports.
        # Deliver the last timestamp after an immediate pause reply.
        path = Path(__file__).resolve().parents[1] / 'scripts' / 'research_guard.py'
        spec = importlib.util.spec_from_file_location('research_guard', path)
        guard = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(guard)

        class Timer:
            elapsed = 0.

            def monotonic(self):
                return self.elapsed

            def sleep(self, dt):
                self.elapsed += dt

        for moving in (False, True):
            timer = Timer()
            with patch.object(guard, 'time', timer), patch.object(guard, 'rospy') as ros:
                ros.Time.now.side_effect = lambda: timer.elapsed if moving else int(timer.elapsed >= .015)
                self.assertEqual(guard.pause(), not moving)
                self.assertGreaterEqual(timer.elapsed, .055)
                self.assertLess(timer.elapsed, .25)

    def test_controller_exit(self):
        self.clock = rospy.Publisher('/clock', Clock, queue_size=1, latch=True)
        self.cloud = rospy.Publisher('/fixture/scan', PointCloud2, queue_size=1)
        self.odom = rospy.Publisher('/car_odom', Odometry, queue_size=1)
        self.events = []
        self.state = rospy.Subscriber('/tgh_research/guard', String, lambda m: self.events.append(m.data))
        self.service = rospy.Service('/gazebo/pause_physics', Empty, self.pause)
        self.ms = 1000
        for mode in ('available', 'timeout', 'command_gap'):
            with tempfile.TemporaryDirectory() as directory:
                self.exercise(mode, Path(directory))

    def pause(self, _):
        self.pause_called = time.monotonic()
        if self.mode == 'timeout':
            time.sleep(1)
        else:
            self.paused = True
        return EmptyResponse()

    def step(self):
        if not self.paused:
            self.ms += 10
            stamp = rospy.Time(0, self.ms * 1000000)
            msg = Odometry()
            msg.header.stamp = stamp
            msg.pose.pose.orientation.w = 1.0
            msg.twist.twist.linear.x = 1.0
            self.odom.publish(msg)
            self.clock.publish(Clock(clock=stamp))
        time.sleep(0.01)

    def exercise(self, mode, folder):
        self.mode, self.paused, self.pause_called = mode, False, None
        self.events.clear()
        report = folder / 'control_lost.json'
        launch = folder / 'test.launch'
        launch.write_text('''<launch>
          <rosparam ns="car_mpc/research">
            {read_only: false, sim_pose: true, diff_model: false,
             wheel_base: 0.5, steering_deg: 45.0, max_vel: 2.0, max_acc: 1.5, ddelta_max: 2.5,
             brake_decel: 1.2, tracking_error: 0.1, odom_timeout_s: 0.1, control_timeout_s: 0.5}
          </rosparam>
          <include file="$(find car_mpc)/launch/car_mpc.launch">
            <arg name="research_enabled" value="true"/>
            <arg name="headless" value="true"/>
            <arg name="wheel_base_" value="0.5"/>
            <arg name="max_steering_angel_" value="45.0"/>
            <arg name="max_vel" value="2.0"/>
            <arg name="max_acc" value="1.5"/>
            <arg name="odometry_topic" value="/car_odom"/>
            <arg name="startup_cloud" value="/fixture/scan"/>
            <arg name="guard_log" value="%s"/>
          </include>
        </launch>''' % report)
        process = subprocess.Popen(['roslaunch', '--wait', str(launch)], start_new_session=True)
        try:
            end = time.monotonic() + 6
            while self.cloud.get_num_connections() == 0 and time.monotonic() < end and process.poll() is None:
                self.step()
            self.assertGreater(self.cloud.get_num_connections(), 0)
            for _ in range(20):
                self.step()
            time.sleep(0.2)  # Gazebo pauses while installing sensor plugins.
            self.assertEqual(self.events, [])
            self.cloud.publish(create_cloud_xyz32(Header(stamp=rospy.Time.now()), [(1, 0, 1)]))
            while 'READY' not in self.events and time.monotonic() < end and process.poll() is None:
                self.step()
            self.assertEqual(self.events, ['READY'])
            for _ in range(5):
                self.step()
            if mode != 'command_gap':
                uri = rosgraph.Master('/controller_exit').lookupNode('/car_mpc')
                pid = xmlrpc.client.ServerProxy(uri).getPid('/controller_exit')[2]
                # Verify ownership before injecting the process failure.
                self.assertEqual(int(Path('/proc/%s/stat' % pid).read_text().split()[3]), process.pid)
                os.kill(pid, signal.SIGTERM)
            start = time.monotonic()
            while process.poll() is None and time.monotonic() < start + 5:
                if mode == 'command_gap':
                    time.sleep(0.01)
                else:
                    self.step()
            self.assertIsNotNone(process.poll(), 'Required guard must terminate the test launch')
            self.assertIsNotNone(self.pause_called)
            self.assertLess(self.pause_called - start, 0.22)
            if mode == 'command_gap':
                self.assertGreater(self.pause_called - start, 0.07)
            outcome = json.loads(report.read_text())
            self.assertEqual(outcome['reason'], 'CONTROL_LOST')
            self.assertEqual(outcome['speed_m_s'], 1.0)
            self.assertFalse(outcome['arrived'])
            self.assertFalse(outcome['stop_confirmed'])
            self.assertEqual(outcome['paused'], mode != 'timeout')
            self.assertLess(outcome['pause_elapsed_s'], 0.25)
            self.assertEqual(self.events, ['READY', 'CONTROL_LOST'])
        finally:
            if process.poll() is None:
                process.send_signal(signal.SIGINT)
                process.wait(timeout=8)


if __name__ == '__main__':
    rospy.init_node('controller_exit')
    rostest.rosrun('car_mpc', 'controller_exit', ControllerExit)
