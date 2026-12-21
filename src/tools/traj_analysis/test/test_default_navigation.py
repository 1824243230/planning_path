#!/usr/bin/env python3
"""Exercise the default scene through the same goal topic used by RViz."""
from collections import deque
import json
from math import hypot
import time
import unittest


@unittest.skipUnless(__name__ == '__main__', 'run via rostest default_navigation.test')
class DefaultNavigation(unittest.TestCase):
    def test_first_goal(self):
        from gazebo_msgs.msg import ModelStates
        from geometry_msgs.msg import PoseStamped
        from nav_msgs.msg import Odometry
        from std_msgs.msg import String

        odom = deque(maxlen=1)
        measurements = []
        decisions = []

        def observe(sample):
            velocity = sample.twist.twist.linear
            measurements.append((sample.header.stamp.to_sec(), rospy.get_time(),
                                 hypot(velocity.x, velocity.y)))
            odom.append(sample)

        goal_pub = rospy.Publisher('/move_base_simple/goal', PoseStamped, queue_size=1)
        odom_sub = rospy.Subscriber('/car_odom', Odometry, observe, queue_size=64, tcp_nodelay=True)
        decision_sub = rospy.Subscriber('/tgh_research/decision', String, decisions.append,
                                        queue_size=100)
        self.addCleanup(odom_sub.unregister)
        self.addCleanup(decision_sub.unregister)
        self.addCleanup(goal_pub.unregister)

        # READY includes a valid lidar scan. Allow the map to collect more
        # observations, but never block on a paused simulation clock.
        guard = rospy.wait_for_message('/tgh_research/guard', String, timeout=40)
        self.assertEqual(guard.data, 'READY')
        ready_at = rospy.Time.now() + rospy.Duration(1)
        deadline = time.monotonic() + 10
        while not rospy.is_shutdown() and time.monotonic() < deadline:
            if (goal_pub.get_num_connections() and decision_sub.get_num_connections()
                    and odom and odom[-1].header.stamp >= ready_at):
                break
            time.sleep(.05)
        else:
            self.fail('No live goal, decision or odometry connection after READY')

        x, y = -10.124, 0.594
        goal = PoseStamped()
        goal.header.frame_id = 'world'
        goal.header.stamp = rospy.Time.now()
        goal.pose.position.x, goal.pose.position.y = x, y
        goal.pose.orientation.w = 1.0
        first = len(decisions)
        first_sample = len(measurements)
        goal_pub.publish(goal)

        deadline = time.monotonic() + 60
        stopped_since = None
        while not rospy.is_shutdown() and time.monotonic() < deadline:
            sample = odom[-1]
            p, v = sample.pose.pose.position, sample.twist.twist.linear
            error, speed = hypot(p.x - x, p.y - y), hypot(v.x, v.y)
            if error < .2 and speed < .02:
                stopped_since = stopped_since or sample.header.stamp
                if (sample.header.stamp - stopped_since).to_sec() >= .2:
                    break
            else:
                stopped_since = None
            time.sleep(.05)
        else:
            self.fail(f'Goal not reached and held, last odometry {odom[-1]}')

        # Check the spawned car independently. Gazebo's x origin is displaced
        # by 20 m from the planner's world frame.
        models = rospy.wait_for_message('/gazebo/model_states', ModelStates, timeout=5)
        self.assertIn('simple_box', models.name)
        car = models.pose[models.name.index('simple_box')].position
        self.assertLess(hypot(car.x - (x + 20), car.y - y), .2, str(car))
        reports = [json.loads(msg.data) for msg in decisions[first:]]
        # Retain evidence in the test log even when a later recovery reaches
        # the goal. Compare the planner's sample with an independent subscriber.
        samples = measurements[first_sample:]
        self.assertGreater(len(samples), 1)
        peak = max(s[2] for s in samples)
        gap = max(b[0] - a[0] for a, b in zip(samples, samples[1:]))
        faults = []
        for d in reports:
            if d['action'] != 'FAULT':
                continue
            row = {k: d.get(k) for k in ('stamp', 'reason', 'stop_reason', 'observation_stamp',
                                         'odom_stamp', 'odom_receipt_stamp', 'tick_stamp',
                                         'tick_gap_ms', 'tick_queue_wall_ms')}
            row['observer_stamp_receipt_speed'] = max(
                (s for s in samples if max(s[:2]) <= d['stamp']), default=None)
            faults.append(row)
        rospy.loginfo('Default navigation peak=%.9f m/s, observer max gap=%.3f ms, faults=%s',
                      peak, gap * 1000., faults)
        self.assertFalse(faults)
        self.assertLessEqual(peak, rospy.get_param('/fast_planner_node/research/max_vel') + 1e-9)
        self.assertTrue(any(d['committed'] for d in reports), 'No trajectory committed')


if __name__ == '__main__':
    import rospy
    import rostest

    rospy.init_node('default_navigation')
    rostest.rosrun('traj_analysis', 'default_navigation', DefaultNavigation)
