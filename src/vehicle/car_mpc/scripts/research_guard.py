#!/usr/bin/env python3
"""Independent wall-clock watchdog for one local, isolated research launch."""
import json
import math
import os
from pathlib import Path
import threading
import time
import xmlrpc.client

import rosgraph
import rospy
from car_msgs.msg import CarCmd
from nav_msgs.msg import Odometry
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import String
from std_srvs.srv import Empty


def pause():
    """Bound both the service call and verification of the simulation clock."""
    deadline = time.monotonic() + .19
    done = threading.Event()

    def request():
        try:
            rospy.ServiceProxy('/gazebo/pause_physics', Empty)()
        except (rospy.ServiceException, rospy.ROSException):
            return
        done.set()

    threading.Thread(target=request, daemon=True).start()
    if not done.wait(0.15):
        return False
    # A final /clock message can still be in transit when the service
    # replies. Require 40 ms of consecutive stability within the original
    # 150 + 40 ms budget, restarting only the quiet interval on a new tick.
    stamp = rospy.Time.now()
    stable_since = time.monotonic()
    while True:
        current = rospy.Time.now()
        now = time.monotonic()
        if current != stamp:
            stamp, stable_since = current, now
        if now - stable_since >= .04:
            return True
        if now >= deadline:
            return False
        time.sleep(min(.005, deadline - now))


def persist(output, record):
    output.parent.mkdir(parents=True, exist_ok=True)
    temporary = output.with_suffix('.tmp')
    with temporary.open('w') as stream:
        json.dump(record, stream, allow_nan=False)
        stream.flush()
        os.fsync(stream.fileno())
    os.replace(temporary, output)


class Guard:
    def __init__(self):
        self.controller = rospy.resolve_name('car_mpc')
        self.last_command = self.observation = None
        self.publisher = rospy.Publisher('/tgh_research/guard', String, queue_size=1, latch=True)
        self.commands = rospy.Subscriber('/car/cmd', CarCmd, self.command, queue_size=1)
        self.odom = rospy.Subscriber('/car_odom', Odometry, self.odometry, queue_size=1)
        # Gazebo can pause the clock for seconds while spawning the lidar.
        # Do not arm the watchdog until that startup pause is behind us.
        topic = rospy.get_param('~startup_cloud', '')
        self.scan_ready = not topic
        self.cloud = rospy.Subscriber(topic, PointCloud2, self.scan, queue_size=1) if topic else None
        home = Path(os.environ.get('ROS_HOME', Path.home() / '.ros'))
        self.output = Path(rospy.get_param('~guard_log', '') or home / 'control_lost.json')

    def scan(self, msg):
        if msg.header.stamp.to_sec() > 0 and msg.width and msg.height and msg.data:
            self.scan_ready = True

    def command(self, msg):
        if (msg._connection_header.get('callerid') == self.controller and
                math.isfinite(msg.a) and math.isfinite(msg.delta)):
            self.last_command = time.monotonic(), msg.header.stamp.to_sec()

    def odometry(self, msg):
        velocity = msg.twist.twist.linear
        speed = math.hypot(velocity.x, velocity.y)
        if math.isfinite(speed):
            self.observation = msg.header.stamp.to_sec(), speed

    def fail(self, trigger):
        stamp, speed = self.observation
        record = dict(reason='CONTROL_LOST', trigger=trigger, arrived=False, stop_confirmed=False,
                      speed_m_s=speed, odom_stamp_s=stamp, command_stamp_s=self.last_command[1],
                      command_age_s=time.monotonic() - self.last_command[0], paused=False)
        persist(self.output, record)
        self.publisher.publish('CONTROL_LOST')
        start = time.monotonic()
        record['paused'] = pause()
        record['pause_elapsed_s'] = time.monotonic() - start
        persist(self.output, record)
        rospy.logerr('CONTROL_LOST (%s), ending isolated launch, paused=%s', trigger, record['paused'])
        return 1

    def run(self):
        # Resolve once during the handshake. Do not block on ROS RPC inside
        # the monitor loop, which must continue even if /clock stops.
        pid = None
        while not rospy.is_shutdown():
            if pid is None:
                if (self.scan_ready and self.last_command and self.observation and self.observation[0] > 0 and
                        time.monotonic() - self.last_command[0] < 0.1):
                    uri = rosgraph.Master(rospy.get_name()).lookupNode(self.controller)
                    pid = xmlrpc.client.ServerProxy(uri).getPid(rospy.get_name())[2]
                    if self.cloud:
                        self.cloud.unregister()
                    self.publisher.publish('READY')
            else:
                try:
                    os.kill(pid, 0)  # Local process existence check only.
                except ProcessLookupError:
                    return self.fail('PROCESS_EXIT')
                if self.commands.get_num_connections() == 0:
                    return self.fail('DISCONNECTED')
                if time.monotonic() - self.last_command[0] > 0.1:
                    return self.fail('COMMAND_TIMEOUT')
            time.sleep(0.01)
        return 0


if __name__ == '__main__':
    rospy.init_node('research_guard')
    if not rospy.get_param('/use_sim_time', False):
        raise SystemExit('The research guard requires simulation time')
    raise SystemExit(Guard().run())
