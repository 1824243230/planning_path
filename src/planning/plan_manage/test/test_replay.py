#!/usr/bin/env python3
"""Exercise TF, cloud, map, planner, publication and watchdog on one ROS clock."""
import json
import time
import unittest

from geometry_msgs.msg import PoseStamped, TransformStamped
from nav_msgs.msg import Odometry, Path
from plan_manage.msg import Bspline
from rosgraph_msgs.msg import Clock
import rospy
import rostest
from sensor_msgs.msg import PointCloud2
from sensor_msgs.point_cloud2 import create_cloud_xyz32
from std_msgs.msg import Empty, Header, Int64, String
import tf2_ros


LIDAR = 'jackal/velodyne/VLP_16'


def room(front=12.0, divider=False):
    # Wall spacing is finer than one voxel. Keep horizontal coordinates
    # fixed in the world until each scan is projected into the sensor.
    points = [(x, i / 40, 0.2) for i in range(-320, 321) for x in (-5.0, front)]
    points += [(i / 40, y, 0.2) for i in range(-200, int(front * 40) + 1) for y in (-8, 8)]
    if divider:
        # The center panel leaves a passage on each side.
        points = [p for p in points if p[0] <= 4. or abs(p[1]) > p[0] / 8]
        points += [(4., i / 40, .2) for i in range(-20, 21)]
    return points


def transform(parent, child, z):
    tf = TransformStamped(header=Header(frame_id=parent), child_frame_id=child)
    tf.transform.translation.z = z
    tf.transform.rotation.w = 1
    return tf


class Replay(unittest.TestCase):
    def setUp(self):
        self.emit = rospy.get_param('~emit')
        self.clock = rospy.Publisher('/clock', Clock, queue_size=1, latch=True, tcp_nodelay=True)
        self.odom = rospy.Publisher('/car_odom', Odometry, queue_size=1)
        self.scan = rospy.Publisher('/jackal/velodyne/velodyne_points', PointCloud2, queue_size=1)
        self.goal = rospy.Publisher('/waypoint_generator/waypoints', Path, queue_size=1)
        self.events, self.plans, self.invalidated, self.replans, self.guides = [], [], [], [], []
        self.subscriptions = [
            rospy.Subscriber('/tgh_research/decision', String, lambda m: self.events.append(json.loads(m.data))),
            rospy.Subscriber('/planning/bspline', Bspline, self.plans.append),
            rospy.Subscriber('/tgh_research/invalidate_through', Int64, self.invalidated.append),
            rospy.Subscriber('/planning/replan', Empty, self.replans.append),
            rospy.Subscriber('/TopoPlan/guide_path', Path, self.guides.append),
        ]
        self.mount = tf2_ros.StaticTransformBroadcaster()
        self.mount.sendTransform(transform('base_link', LIDAR, 0.4))
        self.tf = tf2_ros.TransformBroadcaster()
        self.millis = 10000
        self.goals = 0
        self.speed = self.x = 0.
        self.open = room(divider=self.emit)
        self.tick()
        end = time.monotonic() + 12
        for peer in (self.scan, self.goal, self.odom, self.subscriptions[0]):
            while not peer.get_num_connections():
                self.assertLess(time.monotonic(), end, 'Planner not connected to ' + peer.name)
                self.tick()
        for i in range(25):
            self.tick(self.open if i % 5 == 0 else None)

    def tick(self, cloud=None, orientation_w=1.):
        self.millis += 20
        stamp = rospy.Time(0, self.millis * 1000000)
        self.clock.publish(Clock(clock=stamp))
        odom = Odometry(header=Header(frame_id='world', stamp=stamp), child_frame_id='base_link')
        odom.pose.pose.orientation.w = orientation_w
        odom.pose.pose.position.z = 0.1
        self.x += .02 * self.speed
        odom.pose.pose.position.x = self.x
        odom.twist.twist.linear.x = self.speed
        self.odom.publish(odom)
        base = transform('world', 'base_link', .1)
        base.header.stamp = stamp
        base.transform.translation.x = self.x
        self.tf.sendTransform(base)
        if cloud is not None:
            # /clock, TF and the cloud use distinct TCP connections. Stage
            # scans after the clock update, as in the recorded replay.
            time.sleep(.01)
            relative = [(x-self.x, y, z) for x, y, z in cloud]
            self.scan.publish(create_cloud_xyz32(Header(frame_id=LIDAR, stamp=stamp), relative))
        time.sleep(0.025)

    def target(self, x=8.):
        pose = PoseStamped(header=Header(frame_id='world', stamp=rospy.Time.now()))
        pose.pose.position.x = x
        pose.pose.orientation.w = 1
        self.goal.publish(Path(header=pose.header, poses=[pose]))
        self.goals += 1

    def wait_for(self, predicate, cloud, limit=150):
        start = len(self.events)
        for i in range(limit):
            self.tick(cloud if i % 5 == 0 else None)
            for event in self.events[start:]:
                if predicate(event):
                    return event
        self.fail('No matching decision. Recent outcomes ' +
                  repr([(e['action'], e['reason'], e['snapshot']) for e in self.events[-8:]]))

    def track(self):
        result = self.wait_for(lambda e: e['action'] == 'TRACK' and e['postcheck'] >= 1, self.open)
        self.assertGreater(result['snapshot'], 0)
        self.assertLessEqual(result['plan_ms'], 100)
        self.assertFalse(result['timeout'])
        self.assertTrue(any(candidate['accepted'] for candidate in result['candidates']))
        self.assertLessEqual(result['stamp'] - result['observation_stamp'], 0.35)
        self.assertGreater(result['odom_stamp'], 0.)
        self.assertLessEqual(result['odom_stamp'], result['tick_stamp'])
        self.assertLessEqual(result['tick_stamp'] - result['odom_stamp'], .100000001)
        self.assertLessEqual(result['odom_receipt_stamp'], result['tick_stamp'])
        self.assertGreaterEqual(result['tick_gap_ms'], 0.)
        return result

    def hold_resume(self, first):
        branches = {c['branch'] for c in first['candidates']}
        self.assertGreaterEqual(len(branches), 2)
        # Close both approaches after the first plan. Keep fresh moving
        # odometry until a brake decision and the revocation are observed.
        wall = room(1.3)
        for i in range(8):
            self.speed = (i+1) * .02
            self.tick(self.open if i % 5 == 0 else None)
        start = len(self.events)
        closure = self.millis / 1000.
        brake = self.wait_for(lambda e: e['action'] == 'BRAKE' and
                              e['observation_stamp'] > closure, wall, limit=50)
        self.assertGreater(brake['snapshot'], first['snapshot'])
        self.assertFalse(brake['committed'])
        self.assertTrue(self.invalidated)
        self.assertGreaterEqual(self.invalidated[-1].data, first['trajectory_id'])
        for i in range(10):
            self.tick(wall if i % 5 == 0 else None)
        self.assertNotIn('HOLD', [e['action'] for e in self.events[start:]])
        self.assertGreater(self.x, 0.)
        for i in range(8):
            self.speed = (7-i) * .02
            self.tick(wall if i % 5 == 0 else None)
        stopped_at = self.millis / 1000.
        hold = self.wait_for(lambda e: e['action'] == 'HOLD', wall, limit=50)
        self.assertGreater(hold['stamp'], stopped_at)
        self.assertGreater(hold['snapshot'], brake['snapshot'])
        self.assertFalse(hold['committed'])
        for i in range(10):
            self.tick(wall if i % 5 == 0 else None)
        blocked = self.events[self.events.index(brake):]
        self.assertTrue(all(e['action'] in ('BRAKE', 'HOLD') and not e['committed']
                            for e in blocked), [(e['action'], e['reason']) for e in blocked])
        self.assertTrue(all(e['action'] == 'HOLD' for e in self.events[self.events.index(hold):]))
        self.assertFalse(any(c['accepted'] for e in blocked for c in e['candidates']))
        self.assertLessEqual(self.plans[-1].traj_id, self.invalidated[-1].data)
        count = len(self.plans)
        release = self.millis / 1000.
        resumed = self.track()
        self.assertEqual(self.goals, 1)
        self.assertTrue(resumed['committed'])
        self.assertGreater(resumed['snapshot'], hold['snapshot'])
        self.assertGreater(resumed['observation_stamp'], release)
        self.assertGreater(resumed['trajectory_id'], self.invalidated[-1].data)
        time.sleep(.05)
        self.assertGreater(len(self.plans), count)
        self.assertEqual(self.plans[count].traj_id, resumed['trajectory_id'])
        self.assertGreater(self.plans[count].start_time.to_sec(), resumed['stamp'])
        self.assertAlmostEqual(self.guides[-1].poses[0].pose.position.x, self.x)
        self.assertAlmostEqual(self.guides[-1].poses[-1].pose.position.x, 8.)
        rospy.loginfo('hold_resume goals=%d branches=%d BRAKE=%d HOLD=%d TRACK=%d restart_x=%.4f',
                      self.goals, len(branches), brake['snapshot'], hold['snapshot'],
                      resumed['snapshot'], self.x)

    def test_mode_guard_replay(self):
        # A later odometry packet may beat /clock. It must not hide the
        # current pose, authorize future motion or reject the next fresh samples.
        future = Odometry(header=Header(frame_id='world',
                                       stamp=rospy.Time.now() + rospy.Duration(3.)))
        future.pose.pose.orientation.w = 1
        future.pose.pose.position.x = 20.
        self.odom.publish(future)
        time.sleep(.04)
        self.target()
        first = self.track()
        self.assertFalse(any('stale-odometry' in e['reason'] for e in self.events))
        if self.emit:
            time.sleep(0.05)
            self.assertTrue(self.plans and self.guides)
            msg = self.plans[0]
            self.assertEqual(msg.traj_id, first['trajectory_id'])
            self.assertGreaterEqual(msg.start_time.to_sec()-first['stamp'], .0199)
            # A normal solve targets half a grid plus the timing allowance
            # and one command period, not the full 100 ms timeout.
            self.assertLessEqual(msg.start_time.to_sec()-first['stamp'], .0701)
            self.assertLessEqual(first['input_stamp'], first['launch_stamp'])
            self.assertLessEqual(first['launch_stamp'], first['stamp'])
            self.assertLessEqual(first['input_stamp'], first['observation_stamp'])
            self.assertAlmostEqual(msg.start_time.to_sec()-first['launch_stamp'], .070, places=6)
            self.assertEqual(msg.order, 3)
            self.assertEqual(len(msg.knots), len(msg.pos_pts) + 4)
            self.assertAlmostEqual(msg.knots[-4] - msg.knots[3], (len(msg.yaw_pts) - 3) * msg.yaw_dt)
            self.hold_resume(first)
        stale = self.wait_for(lambda e: e['action'] == 'FAULT' and e['reason'].endswith('stale-scene'),
                              None, limit=50)
        self.assertEqual(stale['reason'], 'UNVERIFIED_STOP stale-scene')
        self.assertEqual(stale['stop_reason'], 'stale-scene')
        self.assertFalse(stale['committed'])
        self.assertEqual(stale['snapshot'], 0)
        self.assertGreater(self.track()['snapshot'], first['snapshot'])  # No second goal.

        # A fresh timestamp cannot keep an invalid orientation usable.
        # Keep publishing real scans so only the odometry expires.
        start = len(self.events)
        for i in range(15):
            self.tick(self.open if i % 5 == 0 else None, orientation_w=2.)
        faults = [e for e in self.events[start:] if e.get('stop_reason') == 'stale-odometry']
        self.assertTrue(faults)
        self.assertTrue(all(e['snapshot'] and e['action'] == 'FAULT' and not e['committed']
                            for e in faults))
        self.assertTrue(all(e['stamp'] - e['odom_stamp'] > .1 for e in faults))
        self.track()

        # Rewind with no fresh scan. A prior scene or goal cannot start the next run.
        self.millis = 1000
        self.tick()
        time.sleep(0.1)
        before = len(self.events)
        for _ in range(10):
            self.tick()
        self.assertEqual(len(self.events), before)
        self.target()
        self.wait_for(lambda e: e['action'] == 'FAULT' and e['reason'] == 'UNVERIFIED_STOP stale-scene', None)
        self.track()
        self.assertFalse(self.replans)
        if not self.emit:
            self.assertFalse(self.plans or self.invalidated or self.guides)
            self.assertTrue(all(s.get_num_connections() == 0 for s in self.subscriptions[1:]))
        else:
            ids = [msg.traj_id for msg in self.plans]
            self.assertEqual(ids, sorted(set(ids)))
            self.check_arrival_coverage()
            self.check_short_handover()

    def check_short_handover(self):
        # Horizontal coverage ends halfway to each floor return (z=.50
        # sensor, z=.25 cutoff). Remember the open route but only a short
        # prefix can be certified against the new shadow on each scan.
        narrow = [(self.x + x, i / 40., -.50)
                  for i in range(-240, 241) for x in (-6., 2.30)]
        narrow += [(self.x + i / 40., y, -.50)
                   for i in range(-240, 93) for y in (-6., 6.)]
        for i in range(10):
            self.tick(narrow if i % 5 == 0 else None)
        start = len(self.events)
        self.target(self.x + 2.)
        for i in range(65):
            self.tick(narrow if i % 5 == 0 else None)
        # Even with a short lead the controller must have a full command
        # interval and timing error left after the final commit check.
        leads = []
        for event in self.events[start:]:
            if not event['committed']:
                continue
            self.assertFalse(event['timeout'])
            path = next(c['path'] for c in event['candidates'] if c['accepted'])
            self.assertGreaterEqual(path[0][0] - event['stamp'], .020 - 1e-6)
            if path[-1][0] - path[0][0] <= .30 + 1e-6:
                leads.append(round(path[0][0] - event['observation_stamp'], 3))
        self.assertGreaterEqual(len(leads), 2, repr([(e['action'], e['reason'])
                                                     for e in self.events[start:]]))
        self.assertLess(min(leads), .12, repr(leads))

    def check_arrival_coverage(self):
        # Only rear-facing rays remain. Establish that the measured pose
        # cannot be certified for a stop before changing just the goal.
        blind = [p for p in self.open if p[0] < self.x]
        unsafe = self.wait_for(lambda e: e.get('stop_reason') == 'unknown', blind, limit=50)
        self.assertEqual(unsafe['action'], 'FAULT')
        # A single clear scan between two blind stretches must not restart
        # the vehicle, even when many wall timers see that same snapshot.
        for i in range(10):
            self.tick(blind if i % 5 == 0 else None)
        start = len(self.events)
        for i in range(8):
            self.tick(self.open if i == 0 else None)
        isolated = self.events[start:]
        self.assertFalse(any(e['committed'] for e in isolated), 'released on one clear scan')
        self.assertTrue(any(e['reason'] == 'confirming-clearance' for e in isolated),
                        [(e['snapshot'], e['action'], e['reason'], e.get('stop_reason')) for e in isolated])
        self.wait_for(lambda e: e.get('stop_reason') == 'unknown', blind, limit=50)
        start = len(self.events)
        restored = self.track()
        confirming = {e['snapshot'] for e in self.events[start:]
                      if e['reason'] == 'confirming-clearance'}
        self.assertEqual(len(confirming), 2)
        self.assertGreater(restored['snapshot'], max(confirming))
        self.wait_for(lambda e: e.get('stop_reason') == 'unknown', blind, limit=50)
        self.target(self.x)
        count = self.goals
        start = len(self.events)
        for i in range(20):
            self.tick(blind if i % 5 == 0 else None)
        blocked = self.events[start:]
        self.assertNotIn('HOLD', [e['action'] for e in blocked])
        self.assertTrue(any(e['action'] == 'FAULT' and e['reason'].startswith('UNVERIFIED_STOP')
                            and e.get('stop_reason') == 'unknown' and e['snapshot'] > unsafe['snapshot']
                            for e in blocked))
        self.assertFalse(any(e['committed'] for e in blocked))
        hold = self.wait_for(lambda e: e['action'] == 'HOLD' and not e['reason'], self.open, limit=50)
        self.assertGreater(hold['snapshot'], blocked[-1]['snapshot'])
        self.assertFalse(hold['committed'])
        self.assertEqual(count, self.goals)


if __name__ == '__main__':
    rospy.init_node('research_replay')
    rostest.rosrun('plan_manage', 'research_replay', Replay)
