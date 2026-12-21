#!/usr/bin/env python3
"""Measure the research controller against the repository's bicycle simulator."""
import json
import math
import os
from pathlib import Path
import time
import unittest

import rospy
import rostest
from car_msgs.msg import CarCmd
from gazebo_msgs.msg import ModelState, ModelStates
from geometry_msgs.msg import Point, Pose, Twist
from nav_msgs.msg import Odometry
from plan_manage.msg import Bspline
from rosgraph_msgs.msg import Clock
from std_msgs.msg import Int64, String


class BrakeSimulation(unittest.TestCase):
    def setUp(self):
        self.x = self.v = self.now = 0.0
        self.position = None
        self.odom = []
        self.commands = []
        self.active = []
        self.status = ''
        # Gazebo advertises its state topic before the vehicle is spawned.
        self.models = rospy.Publisher('/gazebo/model_states', ModelStates, queue_size=1, latch=True)
        self.models.publish(ModelStates(name=['ground_plane'], pose=[Pose()], twist=[Twist()]))
        self.clock = rospy.Publisher('/clock', Clock, queue_size=1, latch=True)
        self.plan = rospy.Publisher('/planning/bspline', Bspline, queue_size=1)
        self.revoke = rospy.Publisher('/tgh_research/invalidate_through', Int64, queue_size=1)
        self.subs = [
            rospy.Subscriber('/car_odom', Odometry, self.on_odom),
            rospy.Subscriber('/gazebo/set_model_state', ModelState,
                             lambda m: setattr(self, 'position', m.pose.position)),
            rospy.Subscriber('/car/cmd', CarCmd, self.commands.append),
            rospy.Subscriber('/tgh_research/control', String, lambda m: setattr(self, 'status', m.data)),
            rospy.Subscriber('/tgh_research/active', Int64, lambda m: self.active.append(m.data)),
        ]
        end = time.monotonic() + 10
        while not (self.plan.get_num_connections() and self.revoke.get_num_connections()
                   and self.models.get_num_connections()
                   and all(sub.get_num_connections() for sub in self.subs[:3])):
            self.assertLess(time.monotonic(), end, 'Controller or simulated odometry unavailable')
            time.sleep(0.01)
        time.sleep(0.2)
        self.step(10)
        self.assertIsNone(self.position, 'A model-state command preceded vehicle creation')
        self.models.publish(ModelStates(name=['simple_box'], pose=[Pose()], twist=[Twist()]))
        self.step(40)

    def on_odom(self, msg):
        self.x = msg.pose.pose.position.x
        self.v = msg.twist.twist.linear.x
        self.odom.append((msg.header.stamp.to_sec(), self.x, self.v, msg.pose.pose.position.y))

    def step(self, count):
        for _ in range(count):
            self.now = round(self.now + 0.005, 3)
            self.clock.publish(Clock(clock=rospy.Time(0, round(self.now * 1e9))))
            # Pace the simulator's 200 Hz odometry independently from wall-time load.
            end = time.monotonic() + 0.2
            while not self.odom or self.odom[-1][0] + 1e-6 < self.now:
                if time.monotonic() > end:
                    self.fail('No simulated odometry at %.3f s' % self.now)
                time.sleep(0.001)
            time.sleep(0.002)

    def test_stationary_hold(self):
        self.assertIsNotNone(self.position)
        self.assertAlmostEqual(self.position.x - self.x, 20.0, places=3)
        self.assertAlmostEqual(self.position.y, 0.0, places=3)
        peak_error = 0.0
        for identifier in range(1, 16):
            start_x = self.x + 0.02 * self.v
            speed = min(1.0, self.v + 0.45)
            start = self.now + 0.02
            msg = Bspline(order=3, traj_id=identifier, start_time=rospy.Time.from_sec(start),
                          knots=[(i - 3) * 0.5 for i in range(12)], yaw_dt=0.5,
                          yaw_pts=[0.0] * 8, pos_pts=[
                              Point(x=start_x + (i - 1) * speed * 0.5) for i in range(8)])
            self.plan.publish(msg)
            time.sleep(0.015)
            self.step(20)
            self.assertIn(identifier, self.active)
            peak_error = max(peak_error, abs(self.x - start_x - speed * (self.now - start)))
            if self.v > 0.93:
                break
        self.assertGreater(self.v, 0.93)
        t0, x0, v0, _ = self.odom[-1]
        self.revoke.publish(Int64(data=identifier))
        time.sleep(0.02)
        self.step(500)
        braking = [m for m in self.commands if m.header.stamp.to_sec() > t0 + 1e-6]
        self.assertTrue(braking)
        self.assertLess(braking[0].a, 0.0)
        delay = braking[0].header.stamp.to_sec() - t0
        self.assertLessEqual(delay, 0.01001)
        self.assertTrue(all(math.isfinite(m.delta) and -1.50001 <= m.a <= 1.50001 for m in self.commands))
        after = [sample for sample in self.odom if sample[0] >= t0]
        stop = next((s for s in after if abs(s[2]) <= 0.02), None)
        self.assertIsNotNone(stop, 'No measured stop')
        hold = [s for s in after if s[0] >= stop[0]]
        self.assertGreaterEqual(hold[-1][0] - hold[0][0], 1.0)
        self.assertEqual(self.status, 'HOLD')
        drift = max(abs(s[1] - stop[1]) for s in hold)
        minimum = min(s[2] for s in after)
        distance = stop[1] - x0
        self.assertGreaterEqual(minimum, -1e-5)
        self.assertLessEqual(drift, 0.03)
        # Staying inside the stop threshold alone can hide continuous motion.
        # Require the measured residual to settle within a second of HOLD.
        residual = max(abs(s[2]) for s in hold if s[0] >= stop[0] + 1.)
        self.assertLess(residual * 60., .001)
        self.assertAlmostEqual(distance, v0 ** 2 / (2 * 1.2), delta=0.05)
        self.assertLess(peak_error, 0.1)
        report = dict(speed_m_s=v0, distance_m=distance, stop_s=stop[0] - t0,
                      command_delay_s=delay, max_tracking_error_m=peak_error, drift_m=drift,
                      minimum_speed_m_s=minimum, residual_speed_m_s=residual,
                      offset_x_m=20.0, reference='base_link',
                      commanded_decel_m_s2=1.2, observed_decel_m_s2=v0 ** 2 / (2 * distance))
        output = Path(os.environ.get('ROS_HOME', Path.home() / '.ros')) / 'brake_calibration.json'
        output.write_text(json.dumps(report, indent=2, allow_nan=False) + '\n')
        rospy.loginfo('Bicycle simulator calibration %s', report)


if __name__ == '__main__':
    rospy.init_node('brake_sim_test')
    rostest.rosrun('car_mpc', 'brake_sim_test', BrakeSimulation)
