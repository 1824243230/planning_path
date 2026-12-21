#!/usr/bin/env python3
"""Compare emitted markers and recorded desired poses against simulation time."""
import math
from pathlib import Path
import time
import unittest

from common_srvs.srv import traj_record
from geometry_msgs.msg import Point
from plan_manage.msg import Bspline
from rosgraph_msgs.msg import Clock
import rospy
import rostest
from std_msgs.msg import Int64
from visualization_msgs.msg import Marker


def trajectory(identifier, start, x):
    return Bspline(order=3, traj_id=identifier, start_time=rospy.Time.from_sec(start),
                   knots=[(i - 3) * 0.5 for i in range(8)], pos_pts=[Point(x=x)] * 4,
                   yaw_pts=[0.0] * 4, yaw_dt=0.5)


class Display(unittest.TestCase):
    def tick(self, millis):
        self.clock.publish(Clock(clock=rospy.Time(0, millis * 1000000)))
        time.sleep(0.04)

    def test_display_handover(self):
        self.clock = rospy.Publisher('/clock', Clock, queue_size=1, latch=True)
        names = ('empty', 'previous', 'revoked')
        series = {n: [] for n in names}
        markers = [rospy.Subscriber('/' + n + '/planning/position_cmd_vis', Marker, series[n].append)
                   for n in names]
        plans = {n: rospy.Publisher('/' + n + '/planning/bspline', Bspline, queue_size=1)
                 for n in names}
        revoke = rospy.Publisher('/revoked/revoke', Int64, queue_size=1)
        for name in names:
            rospy.wait_for_service('/' + name + '/record', timeout=5)
        for t in range(9000, 11551, 100):
            self.tick(t)
        for name, marker in zip(names, markers):
            self.assertGreater(plans[name].get_num_connections(), 0)
            self.assertGreater(marker.get_num_connections(), 0)
            self.assertTrue(rospy.ServiceProxy('/' + name + '/record', traj_record)(True).success)
        plans['previous'].publish(trajectory(1, 11.8, 1.0))
        time.sleep(0.04)
        self.tick(11820)
        self.tick(11950)
        self.assertTrue(series['previous'])
        for plan in plans.values():
            plan.publish(trajectory(2, 12.0, 2.0))
        time.sleep(0.04)
        self.tick(11970)
        revoke.publish(Int64(data=2))
        time.sleep(0.04)
        self.tick(11990)
        self.assertFalse(series['empty'])
        self.assertTrue(all(m.points[0].x == 1.0 for m in series['previous']))
        self.tick(12010)
        self.tick(12030)
        plans['empty'].publish(trajectory(3, 12.1, float('nan')))
        time.sleep(0.04)
        self.tick(12150)
        self.tick(12510)
        self.tick(12530)
        self.assertFalse(series['revoked'])
        prefix = rospy.get_param('~prefix')
        for name in names:
            path = Path(prefix + '_' + name + '_cmd.txt')
            rows = [list(map(float, line.split())) for line in path.read_text().splitlines()]
            self.assertEqual(len(rows), len(series[name]))
            if name == 'revoked':
                continue
            self.assertTrue(any(t >= 12 for t, *_ in rows))
            if name == 'previous':
                self.assertTrue(any(11.95 < t < 12 for t, *_ in rows))
            for row, marker in zip(rows, series[name]):
                self.assertTrue(all(math.isfinite(value) for value in row))
                self.assertTrue(all(math.isfinite(value) for p in marker.points for value in (p.x, p.y, p.z)))
                t, x = row[:2]
                self.assertAlmostEqual(marker.header.stamp.to_sec(), t)
                self.assertLess(t, 12.5)
                self.assertEqual(x, 1.0 if t < 12 and name == 'previous' else 2.0)
                self.assertEqual(marker.points[0].x, x)


if __name__ == '__main__':
    rospy.init_node('display_handover')
    rostest.rosrun('plan_manage', 'display_handover', Display)
