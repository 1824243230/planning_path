#!/usr/bin/env python3
"""Run the differential simulator and legacy controller on a manual clock."""
import math
import time
import unittest

import rospy
import rostest
from car_msgs.msg import CarCmd
from gazebo_msgs.msg import ModelState, ModelStates
from geometry_msgs.msg import Point, Pose, Twist
from nav_msgs.msg import Odometry, Path
from plan_manage.msg import Bspline
from rosgraph_msgs.msg import Clock
from std_msgs.msg import Empty


class LegacyVehicle(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.odom, cls.model, cls.commands, cls.twists = [], [], [], []
        cls.clock = rospy.Publisher('/clock', Clock, queue_size=1, latch=True)
        cls.drive = rospy.Publisher('/cmd_vel', Twist, queue_size=1)
        cls.pause = rospy.Publisher('/car_simulator/mpc_pause', Empty, queue_size=1)
        cls.plans = rospy.Publisher('/planning/bspline', Bspline, queue_size=1)
        cls.models = rospy.Publisher('/gazebo/model_states', ModelStates, queue_size=1, latch=True)
        cls.subs = [rospy.Subscriber('/car_odom', Odometry, cls.odom.append),
                    rospy.Subscriber('/gazebo/set_model_state', ModelState, cls.model.append),
                    rospy.Subscriber('/car/cmd', CarCmd, cls.commands.append),
                    rospy.Subscriber('/car_mpc/cmd_ros', Twist, cls.twists.append)]
        deadline = time.monotonic() + 10
        while not all(item.get_num_connections() for item in
                      [cls.drive, cls.pause, cls.plans, cls.models] + cls.subs):
            if time.monotonic() > deadline:
                raise RuntimeError('Vehicle nodes did not connect')
            time.sleep(.01)
        cls.models.publish(ModelStates(name=['simple_box'], pose=[Pose()], twist=[Twist()]))
        cls.clock.publish(Clock(rospy.Time(0, 10000000)))
        time.sleep(.1)
        cls.stamp = 1

    def ticks(self, count):
        for _ in range(count):
            LegacyVehicle.stamp += 1
            now = rospy.Time(0, self.stamp * 10000000)
            self.clock.publish(Clock(now))
            limit = time.monotonic() + 1
            while not self.odom or self.odom[-1].header.stamp < now:
                self.assertLess(time.monotonic(), limit, 'No odometry')
                time.sleep(.001)
        time.sleep(.05)

    def test_differential_timeout_stops_pose_and_twist(self):
        self.ticks(5)
        msg = Twist()
        msg.linear.x, msg.angular.z = .6, .3
        self.drive.publish(msg)
        time.sleep(.05)
        self.ticks(5)
        moving = self.odom[-1].twist.twist
        self.assertAlmostEqual(math.hypot(moving.linear.x, moving.linear.y), .6)
        self.assertAlmostEqual(moving.angular.z, .3)
        self.ticks(10)
        stop = self.odom[-1].pose.pose
        self.ticks(5)
        self.assertEqual(self.odom[-1].pose.pose, stop)
        self.assertEqual(self.odom[-1].twist.twist, Twist())
        self.assertEqual(self.model[-1].twist, Twist())

    def test_invalid_spline_does_not_release_pause(self):
        self.ticks(5)
        self.pause.publish(Empty())
        time.sleep(.05)
        origin = self.odom[-1].pose.pose.position.x
        msg = Bspline(order=3, traj_id=1, start_time=self.odom[-1].header.stamp,
                      yaw_pts=[0.] * 8, yaw_dt=.5, pos_pts=[Point(x=origin+.1*(i-1)) for i in range(8)],
                      knots=[.5*(i-3) for i in range(12)])
        msg.knots[-1] = msg.knots[-2] - .1  # Invalid even outside the lookahead window.
        self.plans.publish(msg)
        time.sleep(.05)
        self.ticks(4)
        self.assertFalse(self.commands or self.twists, 'Malformed trajectory released pause')
        msg.knots[-1] = 4.
        self.plans.publish(msg)
        time.sleep(.05)
        self.ticks(4)
        self.assertTrue(self.commands and self.twists)
        self.assertGreater(self.commands[-1].a, 0.)

    def test_visualization_accepts_late_subscribers_independently(self):
        def listen(topic):
            received = []
            sub = rospy.Subscriber('/car_mpc/' + topic, Path, received.append)
            self.addCleanup(sub.unregister)
            deadline = time.monotonic() + 3
            while not sub.get_num_connections():
                self.assertLess(time.monotonic(), deadline, topic)
                time.sleep(.01)
            return received

        self.ticks(2)
        origin = self.odom[-1].pose.pose.position
        # A half-second reference is shorter than the 30-step MPC horizon.
        plan = Bspline(order=3, traj_id=2, start_time=self.odom[-1].header.stamp,
                       yaw_pts=[0.] * 8, yaw_dt=.1, knots=[.1*(i-3) for i in range(12)],
                       pos_pts=[Point(x=origin.x+.02*(i-1), y=origin.y) for i in range(8)])
        previous = len(self.commands)
        self.plans.publish(plan)
        time.sleep(.05)
        self.ticks(3)
        self.assertGreater(len(self.commands), previous)

        predicted = listen('mpc_path_pred')
        self.ticks(3)
        self.assertTrue(predicted)
        raw = listen('mpc_path_ref')
        reference = listen('mpc_path_ref_new')
        self.ticks(3)
        for paths in (raw, reference, predicted):
            self.assertTrue(paths)
            self.assertEqual(paths[-1].header.frame_id, 'world')
            self.assertEqual(len(paths[-1].poses), 30)
            for pose in paths[-1].poses:
                point = pose.pose.position
                self.assertTrue(math.isfinite(point.x) and math.isfinite(point.y))
                self.assertEqual(point.z, -.5)
        for path in (raw[-1], reference[-1]):
            points = [pose.pose.position for pose in path.poses]
            self.assertAlmostEqual(points[1].x - points[0].x, .006)
            self.assertAlmostEqual(points[-1].x, origin.x + .1)
            self.assertAlmostEqual(points[-1].y, origin.y)
            self.assertEqual(points[-1], points[-2])


if __name__ == '__main__':
    rospy.init_node('legacy_vehicle_test')
    rostest.rosrun('car_mpc', 'legacy_vehicle', LegacyVehicle)
