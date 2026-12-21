#!/usr/bin/env python3
"""ROS-side trial capture, invoked by run_trials on its own private master."""
import argparse
import hashlib
import json
import math
import os
from pathlib import Path
import threading
import time

import numpy as np

from dynamic_scene import drive
from score_trial import arrival, ordered, settings_match


PLANNER = '/fast_planner_node'
CLOUD = '/jackal/velodyne/velodyne_points'
TRUTH = '/gazebo/model_states'
DECISION = '/tgh_research/decision'


def audit_graph(subscribers):
    topics = {name for name, nodes in subscribers if PLANNER in nodes}
    return bool(topics & {CLOUD, '/trial/cloud'}) and not any(
        name.startswith('/gazebo/') or 'truth' in name or 'gazebo_gt' in name
        for name in topics)


def verify_replays(records):
    by_mode = {r['truth']: r for r in records}
    if len(records) != 3 or set(by_mode) != {'on', 'off', 'opposite'}:
        return False
    on, off, opposite = (by_mode[k] for k in ('on', 'off', 'opposite'))
    return (on['truth_count'] == opposite['truth_count'] > 0 and off['truth_count'] == 0
            and on['truth_sha'] != opposite['truth_sha']
            and any(choice[1] != 'FAULT' for choice in on['choices'])
            and all(audit_graph(r['graph']) and r['choices'] and
                    r['choices'] == records[0]['choices'] and
                    r['cloud_sha'] == records[0]['cloud_sha'] for r in records))


def graph():
    import rospy
    status, error, state = rospy.get_master().getSystemState()
    if status != 1:
        raise RuntimeError(error)
    return state[1]


def write(folder, filename, obj, indent=None):
    temp = folder / (filename + '.partial')
    temp.write_text(json.dumps(obj, allow_nan=False, indent=indent))
    temp.replace(folder / filename)


def base_pose(msg, stamp):
    """Independent pose evidence for simulator and sensor startup diagnostics."""
    if 'simple_box' not in msg.name:
        return None
    pose = msg.pose[msg.name.index('simple_box')]
    p, q = pose.position, pose.orientation
    return [stamp, p.x, p.y, p.z, q.x, q.y, q.z, q.w]


def live(folder, spec, save_inputs, startup):
    import rospy
    import rosbag
    from car_msgs.msg import CarCmd
    from gazebo_msgs.msg import ModelState, ModelStates
    from geometry_msgs.msg import PoseStamped
    from nav_msgs.msg import Odometry, Path as Waypoints
    from plan_manage.msg import Bspline
    from sensor_msgs.msg import PointCloud2
    from std_msgs.msg import Int64, String
    from tf2_msgs.msg import TFMessage

    now = rospy.get_time
    bag = rosbag.Bag(str(folder / 'inputs.bag'), 'w') if save_inputs else None
    lock = threading.Lock()
    rec = dict(t0=None, odom=[], truth=[], commands=[], decisions=[], guard=[], control=[],
               active=[], invalid=[], publications=[], clouds=[], goals=[], graph=[], base_pose=[])
    rng = np.random.default_rng(spec['seed'])
    moving = rospy.Publisher('/gazebo/set_model_state', ModelState, queue_size=10)
    publisher = rospy.Publisher('/move_base_simple/goal', PoseStamped, queue_size=1)
    camera = rospy.Publisher('/trial/cloud', PointCloud2, queue_size=1) if spec['disturbance'] else None

    def save(topic, msg):
        if bag is not None:
            with lock:
                if bag is not None:
                    bag.write(topic, msg, rospy.Time.now())

    def odom(msg):
        pose, v = msg.pose.pose, msg.twist.twist.linear
        yaw = 2 * math.atan2(pose.orientation.z, pose.orientation.w)
        rec['odom'].append([msg.header.stamp.to_sec(), pose.position.x, pose.position.y,
                            yaw, v.x*math.cos(yaw) + v.y*math.sin(yaw)])
        save('/car_odom', msg)

    def actual(msg):
        t = now()
        if rec['truth'] and t - rec['truth'][-1][0] < .008:
            return
        # The simulated base and the controller's measured odometry are
        # independent streams. Never publish this diagnostic to the planner.
        if not rec['base_pose'] or t - rec['base_pose'][-1][0] >= .05:
            base = base_pose(msg, t)
            if base is not None:
                rec['base_pose'].append(base)
        row = [t]
        for i in range(len(spec['actors'])):
            name = 'actor' + str(i)
            if name not in msg.name:
                return
            p = msg.pose[msg.name.index(name)].position
            row.extend([p.x, p.y])
        rec['truth'].append(row)
        save(TRUTH, msg)

    def observe(msg):
        if not msg.width * msg.height:
            return
        if camera is not None:
            if spec['disturbance'] == 'dropout' and msg.header.seq % spec['sensor']['drop_every'] == 0:
                return
            if spec['disturbance'] == 'noise':
                data = bytearray(msg.data)
                for field in msg.fields:
                    if field.name in ('x', 'y'):
                        values = np.ndarray((msg.height, msg.width), dtype='<f4', buffer=data,
                                            offset=field.offset, strides=(msg.row_step, msg.point_step))
                        values += rng.normal(0, spec['sensor']['noise_m'], values.shape)
                msg.data = bytes(data)
            camera.publish(msg)
        rec['clouds'].append([msg.header.stamp.to_sec(), msg.width*msg.height])
        save(CLOUD, msg)

    def goal(msg):
        rec['goals'].append([now(), [[p.pose.position.x, p.pose.position.y] for p in msg.poses]])
        save('/waypoint_generator/waypoints', msg)

    def trajectory(msg):
        rec['publications'].append(dict(stamp=now(), id=msg.traj_id, start=msg.start_time.to_sec(),
                                        order=msg.order, knots=list(msg.knots), yaw=list(msg.yaw_pts),
                                        points=[[p.x, p.y, p.z] for p in msg.pos_pts]))

    def decision(msg):
        try:
            rec['decisions'].append(json.loads(msg.data))
        except ValueError:
            rec['failure'] = 'INVALID_DIAGNOSTICS'

    def subscribe(topic, kind, callback):
        return rospy.Subscriber(topic, kind, callback, queue_size=100, buff_size=2**22)

    subscriptions = [subscribe('/car_odom', Odometry, odom), subscribe(TRUTH, ModelStates, actual),
                     subscribe(spec['sensor']['cloud'], PointCloud2, observe),
                     subscribe('/waypoint_generator/waypoints', Waypoints, goal),
                     subscribe('/planning/bspline', Bspline, trajectory),
                     subscribe('/car/cmd', CarCmd, lambda m: rec['commands'].append(
                         [m.header.stamp.to_sec() or now(), m.a, m.delta])),
                     subscribe(DECISION, String, decision)]
    for topic, key, kind in [('guard', 'guard', String), ('active', 'active', Int64),
                             ('control', 'control', String), ('invalidate_through', 'invalid', Int64)]:
        subscriptions.append(subscribe('/tgh_research/' + topic, kind,
                                       lambda m, k=key: rec[k].append([now(), m.data])))
    if bag:
        subscriptions.extend(subscribe(topic, TFMessage, lambda m, name=topic: save(name, m))
                             for topic in ('/tf', '/tf_static'))

    try:
        deadline = time.monotonic() + startup
        original = spec['group'] == 'original'
        while not rospy.is_shutdown():
            if time.monotonic() > deadline:
                raise RuntimeError('STARTUP_TIMEOUT')
            if rec['guard'] and rec['guard'][-1][1] == 'CONTROL_LOST':
                raise RuntimeError('CONTROL_LOST')
            if (len(rec['clouds']) >= 5 and rec['truth'] and rec['odom'] and now() > 0 and
                    publisher.get_num_connections() and moving.get_num_connections() and
                    (original or (rec['guard'] and rec['guard'][-1][1] == 'READY'))):
                rec['graph'] = graph()
                if (audit_graph(rec['graph']) and PLANNER in
                        dict(rec['graph']).get('/waypoint_generator/waypoints', [])):
                    # ROS master registration precedes TCPROS negotiation.
                    time.sleep(.3)
                    break
            time.sleep(.05)
        else:
            raise RuntimeError('LAUNCH_EXIT')
        rec['params'] = rospy.get_param(PLANNER + '/research', {})
        rec['control_params'] = rospy.get_param('/car_mpc/research', {})
        rec['map'] = {k: rospy.get_param(PLANNER + '/sdf_map/' + k, None) for k in spec['map']}
        if not settings_match(spec, rec):
            raise RuntimeError('PARAMS_MISMATCH')
        if math.dist(rec['odom'][-1][1:3], spec['start'][:2]) > .1:
            raise RuntimeError('START_MISMATCH')
        target = PoseStamped()
        target.header.frame_id = 'world'
        target.header.stamp = rospy.Time.now()
        target.pose.position.x, target.pose.position.y = spec['goal']
        target.pose.orientation.w = 1
        rec['t0'] = t0 = target.header.stamp.to_sec()
        publisher.publish(target)
        last = t0
        last_check = t0
        while not rospy.is_shutdown():
            t = now()
            if t < last:
                raise RuntimeError('CLOCK_RESET')
            if rec['guard'] and rec['guard'][-1][1] == 'CONTROL_LOST':
                raise RuntimeError('CONTROL_LOST')
            if t - last >= .01:
                drive(spec, t - t0, moving)
                last = t
            if t - last_check >= .05 and rec['commands'] and rec['odom']:
                arrived = arrival(ordered(rec['odom'][-100:]), ordered(rec['commands'][-25:]),
                                  spec['goal'])
                if arrived and arrived > t0:
                    break
                last_check = t
            if t - t0 >= spec['cutoff']:
                break
            time.sleep(.002)
        time.sleep(.1)
        rec['end_graph'] = graph()
    except RuntimeError as exc:
        rec['failure'] = str(exc)
    finally:
        for sub in subscriptions:
            sub.unregister()
        with lock:
            if bag:
                bag.close()
                bag = None
        write(folder, 'record.json', rec)


def frame_times(stamp, latest, previous_scan=0., planning=True):
    """Feed each recorded scan before advancing the 10 Hz planning clock."""
    if stamp <= previous_scan:
        return None
    # A short startup interval can put the next scan's nominal receive
    # time before the previous plan. A /clock rewind clears the ROS goal.
    receive = max(stamp + .020, latest + .000001)
    # Before the first goal there is no previous planning round to wait
    # for. Carrying a 100 ms delay forward would age out the odometry.
    if not planning:
        return receive, receive + .030
    return receive, max(stamp + .050, latest + .100001)


def replay(folder, source, mode):
    """Replay recorded scans with a deterministic simulated clock per frame."""
    import rosbag
    import rospy
    from rosgraph_msgs.msg import Clock
    from std_msgs.msg import String
    from tf2_msgs.msg import TFMessage
    clock = rospy.Publisher('/clock', Clock, queue_size=20, tcp_nodelay=True)
    choices, decisions = [], []
    digest = hashlib.sha256()
    truth = hashlib.sha256()

    def observe(msg):
        d = json.loads(msg.data)
        state = [d['snapshot'], d['action'], d['branch'], d.get('tracks', [])]
        choices.append(state)
        decisions.append([d['stamp'], d['observation_stamp'], d['reason'], d['plan_ms']])

    def advance(stamp):
        clock.publish(Clock(rospy.Time.from_sec(stamp)))
        until = time.monotonic() + 1
        while rospy.get_time() + 1e-8 < stamp:
            if time.monotonic() > until:
                raise RuntimeError('REPLAY_CLOCK_TIMEOUT')
            time.sleep(.001)

    sub = rospy.Subscriber(DECISION, String, observe, queue_size=100)
    goal = '/waypoint_generator/waypoints'
    odom = '/car_odom'
    topics = {CLOUD, goal, odom, '/tf_static', '/tf', TRUTH}
    with rosbag.Bag(str(source)) as bag:
        publishers = {}
        if not topics.issubset(bag.get_type_and_topic_info().topics):
            raise RuntimeError('REPLAY_INCOMPLETE')
        if mode == 'off':
            topics.remove(TRUTH)
        for topic, msg, _ in bag.read_messages(topics=list(topics)):
            if topic not in publishers:
                publishers[topic] = rospy.Publisher(topic, type(msg), queue_size=100, tcp_nodelay=True,
                                                    latch=topic == '/tf_static')
            if len(publishers) == len(topics):
                break
        until = time.monotonic() + 30
        while not (audit_graph(graph()) and sub.get_num_connections() and clock.get_num_connections()
                   and all(publishers[t].get_num_connections() for t in (CLOUD, goal, odom))):
            if time.monotonic() > until:
                raise RuntimeError('REPLAY_STARTUP_TIMEOUT')
            time.sleep(.05)

        # Deliver the recorded transforms and odometry as one frame ahead of
        # the cloud, then wait for this planning round before advancing again.
        static, dynamic, samples = [], [], []
        waypoint = None
        planning = False
        plan = previous_scan = 0.
        redundant_scans = 0
        truth_count = 0
        for topic, msg, _ in bag.read_messages(topics=list(topics)):
            if topic == TRUTH:
                for i, name in enumerate(msg.name):
                    if name.startswith('actor'):
                        if mode == 'opposite':
                            msg.pose[i].position.y *= -1
                            msg.twist[i].linear.y *= -1
                        truth.update(str(msg.pose[i].position).encode())
                        truth_count += 1
                publishers[topic].publish(msg)
            elif topic == '/tf_static':
                static.extend(msg.transforms)
                publishers[topic].publish(TFMessage(static))
            elif topic == '/tf':
                dynamic.extend(msg.transforms)
            elif topic == odom:
                samples.append(msg)
            elif topic == goal:
                waypoint = msg
            elif topic == CLOUD:
                stamp = msg.header.stamp.to_sec()
                times = frame_times(stamp, plan, previous_scan, planning=planning)
                if times is None:
                    # Deliver duplicates and out-of-order frames, but never
                    # advance (or rewind) /clock for a rejected observation.
                    digest.update(msg.data)
                    publishers[CLOUD].publish(msg)
                    redundant_scans += 1
                    continue
                previous_scan = stamp
                receive, plan = times
                if dynamic:
                    publishers['/tf'].publish(TFMessage(dynamic))
                    dynamic = []
                pending = []
                for sample in samples:
                    if sample.header.stamp.to_sec() < receive - .0001:
                        publishers[odom].publish(sample)
                    else:
                        pending.append(sample)
                samples = pending
                time.sleep(.065)
                advance(receive)
                digest.update(msg.data)
                publishers[CLOUD].publish(msg)
                time.sleep(.040)
                before = len(decisions)
                advance(plan)
                if waypoint:
                    publishers[goal].publish(waypoint)
                    waypoint = None
                    planning = True
                if planning:
                    until = time.monotonic() + 2
                    while len(decisions) == before and time.monotonic() < until:
                        time.sleep(.002)
                    if len(decisions) == before:
                        raise RuntimeError(f'REPLAY_DECISION_TIMEOUT {plan} previous {decisions[-4:]}')
                    if choices[-1][1] == 'HOLD' and decisions[-1][3] == 0:
                        planning = False
        time.sleep(.2)
        write(folder, 'isolation.json', dict(graph=graph(), truth=mode, choices=choices,
                                            decisions=decisions, truth_count=truth_count, redundant_scans=redundant_scans,
                                            truth_sha=truth.hexdigest(), cloud_sha=digest.hexdigest()))


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('folder', type=Path)
    parser.add_argument('--save-inputs', action='store_true')
    parser.add_argument('--startup', type=float, default=45)
    parser.add_argument('--replay', type=Path)
    parser.add_argument('--truth', choices=['on', 'off', 'opposite'])
    args = parser.parse_args()
    if not os.environ.get('TGH_PRIVATE_MASTER') or os.environ.get('ROS_MASTER_URI') != os.environ['TGH_PRIVATE_MASTER']:
        parser.error('Start through run_trials.py in an isolated session')
    import rospy
    rospy.init_node('trial_recorder')
    if not rospy.get_param('/use_sim_time', False):
        raise RuntimeError('NO_SIM_CLOCK')
    if args.replay:
        replay(args.folder, args.replay, args.truth)
    else:
        live(args.folder, json.loads((args.folder / 'spec.json').read_text()),
             args.save_inputs, args.startup)
