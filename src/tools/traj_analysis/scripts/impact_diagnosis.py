#!/usr/bin/env python3
"""Offline sufficient test for unavoidable contact under forward bicycle motion.

Hold the recorded actor centres fixed across counterfactual driving policies.
Use only actual truth samples and allow immediate acceleration and steering.
An inconclusive result makes no claim about the existence of an escape.
The bound does not address reversing, pre-positioning or reactive actors.
"""
import argparse
import json
from math import cos, hypot, isfinite, pi, radians, remainder, sin, sqrt, tan
from pathlib import Path


MODEL = 'forward_bicycle_from_rest'


def _finite(values):
    if not all(type(x) in (int, float) and isfinite(x) for x in values):
        raise ValueError('expected finite numbers')


def _samples(rows, width, t0):
    if len(rows) < 2:
        raise ValueError('missing observations')
    previous = -1.
    for row in rows:
        _finite(row)
        if len(row) != width or row[0] < 0 or row[0] <= previous:
            raise ValueError('invalid sample width or time order')
        previous = row[0]
    if not rows[0][0] <= t0 <= rows[-1][0]:
        raise ValueError('goal time outside recording')


def _initial_state(spec, odom, t0):
    _samples(odom, 5, t0)
    x, y, heading = spec['start']
    _finite((x, y, heading))
    index = next(i for i, row in enumerate(odom) if row[0] >= t0)
    first = index if odom[index][0] == t0 else index - 1
    if odom[index][0] - odom[first][0] > .1:
        raise ValueError('stale initial odometry')
    for _, px, py, yaw, speed in odom[first:index+1]:
        if (speed != 0 or hypot(px-x, py-y) > 1e-6 or
                abs(remainder(yaw-radians(heading), 2*pi)) > 1e-6):
            raise ValueError('initial odometry must match the stationary start')
    # Grant motion even in the fraction of a tick before the goal. This
    # avoids interpolating a later measurement back into the initial state.
    return odom[first]


def _limits(spec, record):
    car = spec['vehicle']
    speed, acc = car['max_vel'], car['max_acc']
    base, steer = car['wheel_base'], car['max_steering_angel']
    _finite((speed, acc, base, steer))
    if min(speed, acc, base) <= 0 or not 0 <= steer < 90:
        raise ValueError('invalid vehicle limits')
    for p in (record['params'], record['control_params']):
        observed = p['max_vel'], p['max_acc'], p['wheel_base'], p['steering_deg']
        _finite(observed)
        if (p['enabled'] is not True or p['sim_pose'] is not True or
                p['diff_model'] is not False or p['read_only'] is not False or
                observed != (speed, acc, base, steer)):
            raise ValueError('simulated bicycle limits do not match')
    curvature = tan(radians(steer)) / base
    _finite((curvature,))
    return speed, acc, curvature


def _distance_upper(x, y, arc, curvature):
    """Upper bound on distance to (x,y) in the initial vehicle frame."""
    bound = hypot(x, y) + arc
    if x <= 0 or curvature*arc > pi:
        return bound
    # Over any forward arc s <= arc, |yaw(s)| <= k*s. Integrating
    # cos(yaw) gives longitudinal travel >= sin(k*s)/k. Displacement
    # is at most s, so squared distance to (x,0) is bounded by
    # x²+s²-2*x*sin(k*s)/k. This is convex for x>=0, k*s in [0,pi].
    # Maximise at the two endpoints, then allow the full lateral offset.
    forward = sin(curvature*arc)/curvature if curvature else arc
    axial = sqrt(x*x + max(0., arc*arc - 2*x*forward))
    return min(bound, axial + abs(y))


def diagnose(spec, record):
    """Return a JSON-compatible proof witness, inconclusive or invalid."""
    try:
        t0, cutoff = record['t0'], spec['cutoff']
        dx, dy = spec['offset']
        length, width = spec['body']
        radii = [a['radius'] for a in spec['actors']]
        _finite((t0, cutoff, dx, dy, length, width, *radii))
        if min(cutoff, length, width, *radii) <= 0:
            raise ValueError('invalid duration or footprint')
        speed, acc, curvature = _limits(spec, record)
        start, px, py, yaw, _ = _initial_state(spec, record['odom'], t0)
        truth = record['truth']
        _samples(truth, 1+2*len(radii), t0)
        end = min(t0+cutoff, record['odom'][-1][0])
        c, s = cos(yaw), sin(yaw)
        result = dict(status='inconclusive', model=MODEL)
        for row in truth:
            if not t0 <= row[0] <= end:
                continue
            dt = row[0] - start
            ramp = min(dt, speed / acc)
            arc = .5 * acc * ramp**2 + speed * (dt - ramp)
            _finite((arc,))
            for i, radius in enumerate(radii):
                # A disc inscribed in the centred rectangular body stays
                # inside it at every heading. Ignore all planning buffers.
                contact = min(length, width)/2 + radius
                u, v = row[2*i+1]-dx-px, row[2*i+2]-dy-py
                _finite((contact, u, v))
                if hypot(u, v) >= contact:
                    continue  # Remaining at rest precludes a witness here.
                upper = _distance_upper(c*u+s*v, c*v-s*u, arc, curvature)
                _finite((upper,))
                margin = contact-upper
                # Require strict overlap beyond metre-scale rounding error.
                if margin > max(1e-9 * max(1., contact), result.get('margin_m', 0.)):
                    result.update(status='proven', actor_index=i, witness_s=row[0]-t0,
                                  initial_offset_s=start-t0, arc_upper_m=arc,
                                  curvature_max_inv_m=curvature, distance_upper_m=upper,
                                  contact_radius_m=contact, margin_m=margin)
        return result
    except (KeyError, TypeError, ValueError, ArithmeticError) as error:
        return dict(status='invalid', model=MODEL, reason=str(error))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('trial', type=Path, help='directory with spec.json and record.json')
    parser.add_argument('--out', type=Path, help='write JSON here instead of stdout')
    args = parser.parse_args()
    try:
        spec, record = (json.loads((args.trial/name).read_text())
                        for name in ('spec.json', 'record.json'))
        result = diagnose(spec, record)
    except (OSError, ValueError) as error:
        result = dict(status='invalid', model=MODEL, reason=str(error))
    data = json.dumps(result, allow_nan=False, indent=2)
    if args.out:
        args.out.write_text(data + '\n')
    else:
        print(data)
    return int(result['status'] == 'invalid')


if __name__ == '__main__':
    raise SystemExit(main())
