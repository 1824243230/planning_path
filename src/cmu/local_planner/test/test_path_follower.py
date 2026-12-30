#!/usr/bin/env python3
"""Check the transition from path tracking to final heading alignment."""
import math
import time
import unittest

import rospy
import rostest
from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import Odometry, Path


def pose(x, yaw=0.0):
    msg = PoseStamped()
    msg.pose.position.x = x
    msg.pose.orientation.z = math.sin(yaw / 2)
    msg.pose.orientation.w = math.cos(yaw / 2)
    return msg


class PathFollower(unittest.TestCase):
    def wait_for(self, condition):
        deadline = time.monotonic() + 5
        while not condition():
            self.assertLess(time.monotonic(), deadline, 'Timed out waiting for pathFollower')
            time.sleep(.005)

    def test_alignment_and_arrival(self):
        commands = []
        sub = rospy.Subscriber('/cmd_vel', Twist, commands.append)
        odom = rospy.Publisher('/state_estimation', Odometry, queue_size=1)
        goal = rospy.Publisher('/move_base_simple/goal', PoseStamped, queue_size=1)
        path = rospy.Publisher('/track_path', Path, queue_size=1)
        self.wait_for(lambda: all(t.get_num_connections() for t in (sub, odom, goal, path)))

        state = Odometry()
        state.pose.pose = pose(0.).pose
        odom.publish(state)
        goal.publish(pose(2., -math.pi + .01))
        path.publish(Path(poses=[pose(0.), pose(3.)]))
        self.wait_for(lambda: commands and commands[-1].linear.x > .3)

        # The previous path still extends beyond the goal as we enter the 0.2 m radius.
        state.pose.pose = pose(1.9).pose
        odom.publish(state)
        self.wait_for(lambda: commands[-1].angular.z < 0.)
        start = len(commands)
        self.wait_for(lambda: len(commands) >= start + 12)
        for cmd in commands[start:start+12]:
            self.assertEqual(cmd.linear.x, 0.)
            self.assertLess(cmd.angular.z, 0.)

        # The yaw error across the angle wrap is only 0.02 rad.
        state.pose.pose = pose(1.9, math.pi - .01).pose
        odom.publish(state)
        self.wait_for(lambda: commands[-1] == Twist())
        state.pose.pose = pose(0.).pose
        odom.publish(state)
        start = len(commands)
        self.wait_for(lambda: len(commands) >= start + 12)
        self.assertEqual(commands[start:start+12], [Twist()] * 12)

        goal.publish(pose(3.))
        self.wait_for(lambda: commands[-1].linear.x > 0.)
        first = next(cmd for cmd in commands[start:] if cmd.linear.x > 0.)
        self.assertLessEqual(first.linear.x, .05, 'New goal reused the previous approach speed')


if __name__ == '__main__':
    rospy.init_node('path_follower_test')
    rostest.rosrun('local_planner', 'path_follower', PathFollower)
