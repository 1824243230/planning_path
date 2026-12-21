#!/usr/bin/env python3
"""Generate the Gazebo scene and drive obstacles solely from simulated time."""
from bisect import bisect_right
import json
from math import hypot, radians
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np

from score_trial import sweep


def package_dir():
    source = Path(__file__).resolve().parents[1]
    if (source / 'package.xml').exists():
        return source
    import rospkg
    return Path(rospkg.RosPack().get_path('traj_analysis'))


def positions(spec, elapsed):
    result = []
    for actor in spec['actors']:
        knots = actor['knots']
        i = min(len(knots) - 2, max(0, bisect_right([k[0] for k in knots], elapsed) - 1))
        a, b = knots[i:i + 2]
        u = max(0., min(1., (elapsed - a[0]) / (b[0] - a[0])))
        f = u * u * (3 - 2 * u)
        result.extend(spec['offset'][k] + a[k + 1] + f * (b[k + 1] - a[k + 1])
                      for k in (0, 1))
    return result


def simulator_launch(spec):
    """Reuse the simulator launch file with the trial's initial pose."""
    source = package_dir().parents[1] / 'simulation/gazebo_simulator'
    if not (source / 'launch/gazebo_sim.launch').is_file():
        import rospkg
        source = Path(rospkg.RosPack().get_path('gazebo_simulator'))
    launch = ET.parse(source / 'launch/gazebo_sim.launch').getroot()
    spawners = launch.findall("./node[@type='spawn_model']")
    if len(spawners) != 1:
        raise ValueError('expected a single Gazebo vehicle spawner')
    spawn = spawners[0]
    args = spawn.attrib['args']
    if set(args.split()).intersection({'-x', '-y', '-z', '-Y'}):
        raise ValueError('vehicle spawner already specifies a pose')
    x, y, heading = spec['start']
    dx, dy = spec['offset']
    # Every group uses simulator.xml's 0.1 m base height and yaw in
    # degrees. Set the complete assembly here, before the first ODE step.
    spawn.set('args', f'{args} -x {x+dx} -y {y+dy} -z 0.1 -Y {radians(heading)}')
    return ET.tostring(launch, encoding='unicode')


def world(spec):
    sdf = ET.parse(package_dir() / 'world/dynamic_trials.world').getroot()

    def model(name, x, y, geometry, fixed):
        node = ET.SubElement(sdf.find('world'), 'model', name=name)
        ET.SubElement(node, 'static').text = 'true' if fixed else 'false'
        ET.SubElement(node, 'pose').text = f'{x} {y} 0.9 0 0 0'
        link = ET.SubElement(node, 'link', name='body')
        if not fixed:
            ET.SubElement(link, 'gravity').text = 'false'
            ET.SubElement(link, 'kinematic').text = 'true'
        for kind in ('visual', 'collision'):
            shape = ET.SubElement(link, kind, name=kind)
            shape.append(ET.fromstring('<geometry>' + geometry + '</geometry>'))

    for k, (x, y, w, h) in enumerate(spec['walls']):
        model(f'wall{k}', x + spec['offset'][0], y + spec['offset'][1],
              f'<box><size>{w} {h} 1.8</size></box>', True)
    starts = positions(spec, 0)
    for k, actor in enumerate(spec['actors']):
        model(f'actor{k}', *starts[2*k:2*k + 2],
              '<cylinder><radius>{}</radius><length>1.8</length></cylinder>'.format(actor['radius']),
              False)
    return ET.tostring(sdf, encoding='unicode')


def drive(spec, elapsed, publisher):
    from gazebo_msgs.msg import ModelState
    xy = positions(spec, elapsed)
    for k in range(len(spec['actors'])):
        state = ModelState(model_name='actor' + str(k), reference_frame='world')
        state.pose.position.x, state.pose.position.y = xy[2*k:2*k + 2]
        state.pose.position.z = .9
        state.pose.orientation.w = 1
        publisher.publish(state)


def blind_visibility(spec, path, centers):
    # VLP-16 is 0.2 m forward of base_link. At the near face of the
    # vertical screen, the ray tangent to the top of the disc must clear it.
    x, y, w, h = spec['walls'][-1]
    lidar = path[:, 1:3] + spec['sensor']['x'] * np.c_[np.cos(path[:, 3]), np.sin(path[:, 3])]
    dx, dy = (centers - lidar).T
    distance = np.maximum(np.hypot(dx, dy), 1e-9)
    ray = np.arctan2(dy, dx) + np.arcsin(np.minimum(1, spec['bounds']['radius']/distance))
    return ((lidar[:, 0] >= x-w/2) |
            (y+h/2 <= lidar[:, 1] + (x-w/2-lidar[:, 0]) * np.tan(ray)))


def verify_fixture(spec):
    """Check kinematic witnesses independently of all planner decisions."""
    variant = spec['scene']
    vehicle, bounds = spec['vehicle'], spec['bounds']
    for actor in spec['actors']:
        for a, b in zip(actor['knots'], actor['knots'][1:]):
            dt, d = b[0] - a[0], hypot(b[1] - a[1], b[2] - a[2])
            if dt <= 0 or 1.5*d/dt > bounds['speed'] or 6*d/dt**2 > bounds['acceleration']:
                raise ValueError('actor outside nominal bounds')

    def witness(delay, speed, detour=False):
        accel = vehicle['max_acc'] if speed == 2 else .6
        duration = 8 / speed + speed / accel
        t = np.arange(0, duration + delay + .01, .01)
        u = np.clip(t - delay, 0, duration)
        v = np.minimum(np.minimum(u, duration - u) * accel, speed)
        z = np.minimum(u, duration - u)
        x = np.where(z <= speed/accel, .5 * accel * z*z, speed * (z - speed / (2*accel)))
        x = np.where(u > duration/2, 8 - x, x)
        q = x / 8
        y = 3 * 64 * q**3 * (1 - q)**3 if detour else x * 0
        dy = 72 * q**2 * (1 - q)**2 * (1 - 2*q) if detour else x * 0
        ddy = 18 * q * (1 - q) * (1 - 5*q + 5*q*q) if detour else x * 0
        delta = np.arctan(vehicle['wheel_base'] * ddy / (1 + dy**2)**1.5)
        velocity = v * np.hypot(1, dy)
        if (velocity.max() > vehicle['max_vel'] or
                np.abs(np.diff(velocity)).max() > .01 * vehicle['max_acc'] + 1e-8 or
                np.abs(np.diff(delta)).max() > .01 * vehicle['ddelta_max'] or
                np.abs(np.rad2deg(delta)).max() > vehicle['max_steering_angel']):
            raise ValueError('witness violates vehicle limits')
        path = np.column_stack((t, x, y, np.arctan(dy)))
        truth = np.array([[stamp, *positions(spec, stamp)] for stamp in t])
        return path, truth, sweep(spec, path, truth)

    path, truth, fast = witness(0, 2)
    route, _, good = witness({'cross': 2, 'fork': 0, 'hold': 14, 'blind': 2}[variant],
                              .6 if variant == 'fork' else 1.5, variant == 'fork')
    if not fast['collision'] or good['collision'] is not False:
        raise ValueError('missing conflict or infeasible witness')
    good.update(duration_s=float(route[-1, 0]), unimpeded_collision=fast['collision'])
    if variant == 'blind':
        centers = truth[:, 1:] - spec['offset']
        distance = np.linalg.norm(centers - path[:, 1:3], axis=1)
        visible = blind_visibility(spec, path, centers)
        first = np.flatnonzero(visible)[0]
        clearance = distance[first] - bounds['radius'] - hypot(*spec['body']) / 2
        v = vehicle['max_vel']
        if not first or clearance <= v*bounds['reaction_s'] + v*v/(2*bounds['brake']):
            raise ValueError('invalid first sight distance')
        good.update(first_visible_s=float(path[first, 0]), first_visible_clearance_m=float(clearance))
    return good


if __name__ == '__main__':
    import argparse
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('spec', type=Path)
    parser.add_argument('--verify', action='store_true')
    args = parser.parse_args()
    case = json.loads(args.spec.read_text())
    print(json.dumps(verify_fixture(case), indent=2) if args.verify else world(case))
