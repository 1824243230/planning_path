#!/usr/bin/env python3
"""Independent 2-D swept ground-truth scorer. Times are absolute simulator seconds."""
import argparse
from bisect import bisect_right
from collections import Counter
import hashlib
import json
from math import hypot, isfinite
from pathlib import Path

import numpy as np


def _box_distance(a, b, heading, body, wall):
    """Signed distance to a swept rectangle + axis-aligned box (zero size for a disc).

    This Minkowski sum is a centrally symmetric polygon. Sort its edge directions
    once, then walk half of its boundary and reflect for the opposite edges.
    """
    c, s = np.cos(heading), np.sin(heading)
    axes = [np.column_stack((c, s)) * body[0], np.column_stack((-s, c)) * body[1]]
    if wall is not None:
        axes.extend(np.broadcast_to(edge, a.shape) for edge in ((wall[0], 0), (0, wall[1])))
    axes.append(b - a)
    edges = np.stack(axes, axis=1)
    edges[edges[:, :, 1] < 0] *= -1
    order = np.argsort(np.arctan2(edges[:, :, 1], edges[:, :, 0]), axis=1)
    edges = np.take_along_axis(edges, order[:, :, None], axis=1)
    vertices = edges.cumsum(axis=1) - edges.sum(axis=1, keepdims=True) / 2 - edges
    q = (a + b)[:, None, :] / 2
    # Check q and -q against the same edges. Degenerate edges carry no normal.
    rel = np.concatenate([q - vertices, -q - vertices], axis=1)
    e = np.tile(edges, (1, 2, 1))
    n2 = np.sum(e * e, axis=2)
    n2[n2 == 0] = np.inf
    u = (np.sum(rel * e, axis=2) / n2).clip(0, 1)
    delta = rel - u[:, :, None] * e
    distance = np.sqrt(np.min(np.sum(delta * delta, axis=2), axis=1))
    side = (rel[:, :, 0] * e[:, :, 1] - rel[:, :, 1] * e[:, :, 0]) / np.sqrt(n2)
    side[np.isinf(n2)] = -np.inf
    largest = side.max(axis=1)
    return np.where(largest <= 0, largest, distance)


def ordered(rows):
    """Collapse identical simulator ticks, reject gaps in the time direction."""
    data = np.asarray(rows, dtype=float)
    if data.ndim != 2 or not np.isfinite(data).all() or np.any(np.diff(data[:, 0]) < 0):
        raise ValueError('invalid or backwards timestamps')
    return data[np.r_[np.diff(data[:, 0]) > 0, True]]


def sweep(spec, path, truth):
    """path [t,x,y,yaw,...] in world and truth [t,gz_x0,gz_y0,...] in Gazebo."""
    missing = dict(clearance_m=None, contacts=None, first_contact_s=None, collision=None)
    if len(path) < 2 or len(truth) < 2:
        return missing
    path, truth = ordered(path), ordered(truth)
    if (truth.shape[1] != 1 + 2 * len(spec['actors']) or len(path) < 2 or
            truth[0, 0] > path[0, 0] or truth[-1, 0] < path[-1, 0]):
        return missing
    i = max(0, truth[:, 0].searchsorted(path[0, 0], side='right') - 1)
    j = truth[:, 0].searchsorted(path[-1, 0]) + 1
    truth = truth[i:j]
    if np.max(np.diff(truth[:, 0])) > .2 + 1e-9:
        return missing
    # Subdivide until rotation error is <= 0.5 mm per chord. Translation is swept
    # continuously, including actor state changes between odometry ticks.
    body = spec['body']
    radius = hypot(*body) / 2
    yaw = np.unwrap(path[:, 3])
    n = np.ceil(np.abs(np.diff(yaw)) * radius / .001).astype(int)
    extra = [np.linspace(path[i, 0], path[i + 1, 0], n[i] + 1)[1:-1]
             for i in np.where(n > 1)[0]]
    times = np.unique(np.concatenate([path[:, 0], truth[1:-1, 0]] + extra))
    angle = np.interp(times, path[:, 0], yaw)
    heading = .5 * (angle[1:] + angle[:-1])
    pad = radius * np.abs(np.diff(angle)) / 2
    ego = np.column_stack([np.interp(times, path[:, 0], path[:, k]) for k in (1, 2)])
    distances = np.full(len(times) - 1, np.inf)
    first = None

    def check(rel, wall=None, actor_radius=0):
        nonlocal first
        distance = _box_distance(rel[:-1], rel[1:], heading, body, wall) - actor_radius - pad
        np.minimum(distances, distance, out=distances)
        hit = np.flatnonzero(distance <= 1e-10)
        if not len(hit) or (first is not None and times[hit[0]] >= first):
            return
        k = hit[0]
        a, b = rel[k:k + 1], rel[k + 1:k + 2]
        low, high = 0., 1.
        for _ in range(22):
            mid = .5 * (low + high)
            d = _box_distance(a, a + (b - a) * mid, heading[k:k + 1], body, wall)[0]
            if d <= actor_radius + pad[k] + 1e-10:
                high = mid
            else:
                low = mid
        onset = times[k] + high * (times[k + 1] - times[k])
        first = onset if first is None else min(first, onset)

    for x, y, dx, dy in spec['walls']:
        check(ego - [x, y], [dx, dy])
    for k, actor in enumerate(spec['actors']):
        center = np.column_stack([np.interp(times, truth[:, 0], truth[:, 2*k + i])
                                  for i in (1, 2)])
        check(ego - (center - spec['offset']), actor_radius=actor['radius'])
    if not np.isfinite(distances).all():
        return missing
    hit = distances <= 1e-10
    return dict(clearance_m=float(distances.min()), collision=bool(hit.any()),
                contacts=int(np.sum(hit & ~np.r_[False, hit[:-1]])),
                first_contact_s=None if first is None else float(first - times[0]))


def arrival(odom, commands, goal):
    """Require three separate command cycles, each with fresh measured odometry."""
    if len(commands) < 3 or len(odom) < 3:
        return None
    t = commands[:, 0]
    i = np.searchsorted(odom[:, 0], t, side='right') - 1
    near = np.linalg.norm(odom[i, 1:3] - goal, axis=1) <= .2
    good = near & (np.abs(odom[i, 4]) <= .02) & (i >= 0) & (t - odom[i, 0] <= .02)
    consecutive = (np.diff(t) <= .025) & (np.diff(i) > 0)
    hits = np.flatnonzero(good[:-2] & good[1:-1] & good[2:] & consecutive[:-1] & consecutive[1:])
    return float(t[hits[0] + 2]) if len(hits) else None


# Id-only acknowledgements and revocations use the recorder's clock.
# Allow one 10 ms controller tick and the 10 ms clock bound.
CONTROL_TOLERANCE = .02
LATENCY_STAGES = ('observation_to_decision_ms', 'decision_to_start_ms', 'start_to_active_ms',
                  'input_to_launch_ms', 'launch_to_decision_ms', 'input_to_active_ms')


def _timestamp(value):
    return isinstance(value, (int, float)) and not isinstance(value, bool) and isfinite(value)


def _latency_stages(stages, decision, start, active):
    """Append complete sets of simulator-time deltas only, in decision order."""
    obs, stamp = decision['observation_stamp'], decision['stamp']
    if not _timestamp(start) or start <= stamp or active < start - CONTROL_TOLERANCE:
        return
    stages['observation_to_decision_ms'].append((stamp - obs) * 1000)
    stages['decision_to_start_ms'].append((start - stamp) * 1000)
    stages['start_to_active_ms'].append((active - start) * 1000)

    # The final safety check may use a scan newer than the solver input.
    # Neither the latest scan nor wall-clock plan_ms can recover a missing launch.
    source, launch = decision.get('input_stamp'), decision.get('launch_stamp')
    if (_timestamp(source) and _timestamp(launch) and
            0 <= source <= launch <= stamp and source <= obs):
        stages['input_to_launch_ms'].append((launch - source) * 1000)
        stages['launch_to_decision_ms'].append((stamp - launch) * 1000)
        stages['input_to_active_ms'].append((active - source) * 1000)


def diagnostics(spec, rec, truth, end):
    decisions = rec.get('decisions', [])
    active = {idx: t for t, idx in rec.get('active', [])}
    acknowledgements = Counter(idx for _, idx in rec.get('active', []))
    starts = {}
    for publication in rec.get('publications', []):
        idx = publication.get('id')
        starts[idx] = publication.get('start') if idx not in starts else None
    stages = {name: [] for name in LATENCY_STAGES}
    commits = Counter(d['trajectory_id'] for d in decisions if d.get('committed') is True)
    invalid = len(active) != len(rec.get('active', [])) or any(commits[i] != 1 for i in active)
    latency, errors, plan_ms, branches, reasons = [], [], [], [], []
    late = attempted = constructed = before = after = unexplored = timeouts = 0
    rejected = missed = safe = unsafe = 0
    fixed = {}
    for d in decisions:
        elapsed = d.get('plan_ms')
        if elapsed is not None:
            plan_ms.append(elapsed)
        attempted += d.get('attempted', 0)
        constructed += d.get('constructed', 0)
        before += d.get('precheck', 0)
        after += d.get('postcheck', 0)
        unexplored += d.get('unexplored', 0)
        timeouts += int(bool(d.get('timeout')))
        if d.get('reason'):
            reasons.append(d['reason'])
        idx = d.get('trajectory_id')
        if d.get('committed') is True and idx in active and commits[idx] == 1:
            obs = d.get('observation_stamp')
            if not (_timestamp(obs) and _timestamp(d.get('stamp')) and _timestamp(active[idx])
                    and obs <= d['stamp'] <= active[idx]):
                invalid = True
                continue
            late += int(d.get('timeout') or (elapsed is not None and elapsed > spec['budget_ms']))
            latency.append((active[idx] - obs) * 1000)
            if acknowledgements[idx] == 1:
                _latency_stages(stages, d, starts.get(idx), active[idx])
            if 'branch' in d:
                branches.append(d['branch'])
        if len(truth) < 2:
            continue
        for track in d.get('tracks', []):
            # Independent nearest-center 0.5 s constant-velocity prediction error.
            t = track['stamp'] + .5
            if rec['t0'] <= t <= end and truth[0, 0] <= t <= truth[-1, 0] and spec['actors']:
                p = np.array([track['x'] + .5 * track['vx'], track['y'] + .5 * track['vy']])
                future = np.array([np.interp(t, truth[:, 0], a) for a in truth[:, 1:].T])
                errors.append(float(np.linalg.norm(future.reshape(-1, 2) - spec['offset'] - p,
                                                   axis=1).min()))
        for candidate in d.get('candidates', []):
            # The same rollout can fail before spline construction or
            # succeed with a different duration and sampling density.
            # Older path-only logs still support descriptive statistics.
            path = candidate.get('seed_profile', candidate.get('path', []))
            if (len(path) < 2 or 'accepted' not in candidate
                    or path[0][0] < rec['t0'] or path[-1][0] > end):
                continue
            i = max(0, truth[:, 0].searchsorted(path[0][0]) - 1)
            j = truth[:, 0].searchsorted(path[-1][0]) + 1
            hit = sweep(spec, path, truth[i:j])['collision']
            if hit is not None and 'seed_profile' in candidate:
                # Keep the timed controls as well as position and yaw.
                relative = [[round(r[0] - rec['t0'], 6), *r[1:]] for r in path]
                key = hashlib.sha256(json.dumps(relative).encode()).hexdigest()
                fixed[key] = [hit, candidate['accepted']]
            if hit is False:
                safe += 1
                rejected += int(not candidate['accepted'])
            elif hit is True:
                unsafe += 1
                missed += int(candidate['accepted'])
    return dict(attempted=attempted, constructed=constructed, precheck=before, postcheck=after,
                unexplored=unexplored, timeouts=timeouts, invalidations=len(rec.get('invalid', [])),
                switches=sum(a != b for a, b in zip(branches, branches[1:])), prediction_m=errors,
                invalid_activation=invalid, latency_ms=latency, plan_ms=plan_ms, late_adoptions=late, safe=safe, unsafe=unsafe,
                false_rejections=rejected, missed=missed, decision_reasons=reasons, fixed=fixed,
                **stages)


def observed_actor(spec, decisions, clouds, truth, t0, crossing):
    """Match an actual scan and current track against the measured actor center."""
    stamps = {round(r[0], 5) for r in clouds}
    if not len(truth) or truth.shape[1] < 3:
        return
    for d in decisions:
        obs = d.get('observation_stamp', -1)
        if not (t0 <= obs <= d['stamp'] < crossing and truth[0, 0] <= obs <= truth[-1, 0]
                and round(obs, 5) in stamps):
            continue
        center = np.array([np.interp(obs, truth[:, 0], a) for a in truth[:, 1:3].T]) - spec['offset']
        for track in d.get('tracks', []):
            if (abs(track['stamp'] - obs) < 1e-5 and
                    hypot(track['x'] - center[0], track['y'] - center[1]) <= spec['actors'][0]['radius']):
                yield d
                break


def behavior(spec, rec):
    """A declared action alone cannot prove the car performed the manoeuvre."""
    if (not spec.get('actors') or len(rec.get('goals', [])) != 1 or not rec.get('clouds')
            or not rec.get('truth') or not rec.get('active')):
        return False
    t0 = rec['t0']
    path = [p for p in rec['odom'] if p[0] >= t0]
    crossing = next((p for p in path if p[1] >= 4.), None)
    if not crossing:
        return False
    active = {idx: t for t, idx in rec['active']}
    truth = ordered(rec['truth'])
    tracked = list(observed_actor(spec, rec['decisions'], rec['clouds'], truth, t0, crossing[0]))
    if not tracked:
        return False

    def applied(d):
        return (d.get('committed') is True and d.get('trajectory_id') in active
                and d['stamp'] <= active[d['trajectory_id']] < crossing[0])

    if spec['scene'] == 'fork':
        return crossing[2] > 1.64 and any(d['action'] == 'DETOUR' and applied(d) for d in tracked)
    if spec['scene'] == 'cross':
        return abs(crossing[2]) < .72 and crossing[0]-t0 > 3. and any(
            (d['action'] == 'YIELD' and applied(d)) or
            (d['action'] in ('BRAKE', 'HOLD') and
             any(abs(p[0]-d['stamp']) < .1 and abs(p[-1]) <= .02 for p in path))
            for d in tracked)
    if spec['scene'] == 'hold':
        stopped = [d['stamp'] for d in tracked if d['action'] == 'HOLD']
        releases = [active[d['trajectory_id']] for d in rec['decisions'] if applied(d)]
        moving = [q for q in path if q[0] < crossing[0] and abs(q[-1]) > .02]
        motion_times = [q[0] for q in moving]
        start = last = None
        for p in path:
            if p[0] > t0+12 or p[1] >= 4:
                break
            if abs(p[-1]) > .02:
                start = None
                continue
            if start is None or p[0]-last > .025 or hypot(p[1]-start[1], p[2]-start[2]) > .03:
                start = p
            last = p[0]
            if last-start[0] >= 1 and any(start[0] <= t <= last for t in stopped):
                resume = bisect_right(motion_times, last)
                if (resume < len(moving) and moving[resume][-1] > .02
                        and any(last < t <= motion_times[resume] for t in releases)):
                    return True
        return False
    if spec['scene'] == 'blind':
        from dynamic_scene import blind_visibility
        times = np.array([p[0] for p in path])
        centers = np.array([np.interp(times, truth[:, 0], a) for a in truth[:, 1:3].T]).T
        seen = blind_visibility(spec, np.asarray(path), centers - spec['offset'])
        if seen[0] or not seen.any():
            return False
        first = times[np.argmax(seen)]
        return any(d['observation_stamp'] >= first and d.get('postcheck', 0) > 0
                   and applied(d) for d in tracked)
    return False


def settings_match(spec, rec):
    if spec.get('map') != rec.get('map'):
        return False
    planning, control = rec.get('params', {}), rec.get('control_params', {})
    if spec['group'] == 'original':
        return planning.get('enabled') is False and control.get('enabled') is False
    vehicle = dict(spec['vehicle'])
    vehicle['steering_deg'] = vehicle.pop('max_steering_angel')
    expected = dict(vehicle, enabled=True, sim_pose=True, read_only=False, diff_model=False,
                    budget_ms=spec['budget_ms'], variant='standard', margin_weight=1.0,
                    time_optimization=True)
    expected.update(spec['mode'])
    return planning == control and all(planning.get(k) == value for k, value in expected.items())


def measured_path(odom, start, end):
    # Only interpolate a boundary where fresh measurements bracket it. These
    # points are for the sweep, never for confirming three independent stops.
    path = odom[(odom[:, 0] >= start) & (odom[:, 0] <= end)]
    for stamp in (start, end):
        i = odom[:, 0].searchsorted(stamp)
        if i == 0 or i == len(odom) or odom[i, 0] == stamp:
            continue
        a, b = odom[i-1:i+1]
        if b[0]-a[0] > .1:
            continue
        ratio = (stamp-a[0]) / (b[0]-a[0])
        p = a + ratio * (b-a)
        p[0] = stamp
        p[3] = a[3] + ratio * ((b[3]-a[3]+np.pi) % (2*np.pi)-np.pi)
        path = np.vstack((p, path) if stamp == start else (path, p))
    return path


def execution_evidence(window, end, reached):
    """Account for each committed id, including withdrawals before activation."""
    commits = Counter(d['trajectory_id'] for d in window['decisions'] if d.get('committed'))
    # The message id, not the recorder's receipt time, links a publication
    # to a decision. Post-roll publications for later decisions are excluded.
    sent = [p for p in window.get('publications', [])
            if p['id'] in commits or window['t0'] <= p['stamp'] <= end]
    if Counter(p['id'] for p in sent) != commits or any(n != 1 for n in commits.values()):
        return False
    active = {idx: t for t, idx in window['active']}
    decision_times = {d['trajectory_id']: d['stamp'] for d in window['decisions']
                      if d.get('committed')}
    if len(active) != len(window['active']) or not active.keys() <= commits.keys():
        return False
    if not active and (reached or any(abs(o[4]) > .02 for o in window['odom'])):
        return False
    for p in sent:
        idx = p['id']
        start = p.get('start')
        if not _timestamp(start) or not decision_times[idx] < start:
            return False
        if idx in active:
            if active[idx] < start - CONTROL_TOLERANCE:
                return False
            continue
        if start > end:
            continue
        if not any(through >= idx and decision_times[idx] - CONTROL_TOLERANCE <= t <= start + CONTROL_TOLERANCE
                   for t, through in window['invalid']):
            return False
    return True


def command_coverage(commands, start, end):
    """Require a usable derivative and the same 100 ms coverage as odometry."""
    if len(commands) < 2:
        return False
    gaps = np.diff(commands[:, 0], prepend=start, append=end)
    return bool(gaps.max() <= .1 + 1e-9)


def score(spec, rec):
    t0 = rec['t0']
    cap = spec['cutoff']
    samples = ordered(rec['odom'])
    odom = samples[(samples[:, 0] >= t0) & (samples[:, 0] <= t0 + cap)]
    commands = ordered(rec['commands']) if rec.get('commands') else np.empty((0, 3))
    commands = commands[(commands[:, 0] >= t0) & (commands[:, 0] <= t0 + cap)]
    truth = ordered(rec['truth']) if rec.get('truth') else np.empty((0, 1))
    arrived_at = arrival(odom, commands, spec['goal'])
    end = arrived_at if arrived_at is not None else t0+cap
    commands = commands[commands[:, 0] <= end]
    # Do not charge the warm-up or post-run drain interval to a decision.
    # Keep original observations and all raw evidence in record.json.
    window = dict(rec, decisions=[d for d in rec.get('decisions', []) if t0 <= d['stamp'] <= end],
                  odom=odom[odom[:, 0] <= end].tolist())
    for key in ('active', 'invalid', 'control'):
        window[key] = [r for r in rec.get(key, []) if t0 <= r[0] <= end]
    odom = measured_path(samples, t0, end)
    out = sweep(spec, odom, truth)
    out['evaluation_end_s'] = end - t0
    out['excluded_decisions'] = len(rec.get('decisions', [])) - len(window['decisions'])
    if out['first_contact_s'] is not None:
        out['first_contact_s'] += float(odom[0, 0] - t0)
    out.update(diagnostics(spec, window, truth, end))
    gap = len(odom) < 2 or odom[0, 0] - t0 > .1 or np.diff(odom[:, 0]).max() > .1
    if gap:
        out.update(collision=None, clearance_m=None, contacts=None, first_contact_s=None)
    # The research controller publishes even while stopped. The legacy
    # controller can be silent until a reference arrives and is descriptive only.
    research = spec.get('group') not in (None, 'original')
    commands_ok = not research or command_coverage(commands, t0, end)
    evidence = True
    if research:
        # State is latched and only changes on transitions. A stationary run
        # can stay in HOLD without publishing a second status after the goal.
        initial = any(t <= t0 and state in ('BRAKE', 'HOLD', 'TRACK', 'UNVERIFIED_STOP')
                      for t, state in rec.get('control', []))
        tracked = any(state == 'TRACK' for _, state in window['control'])
        evidence = (commands_ok and initial and (not window['active'] or tracked)
                    and execution_evidence(window, end, arrived_at is not None))
    reason = rec.get('failure')
    if not evidence and not reason:
        reason = 'MISSING_EXECUTION_EVIDENCE'
    if out['invalid_activation']:
        reason = 'INVALID_ACTIVATION'
    if out['late_adoptions']:
        reason = 'LATE_ADOPTION'
    # Older recordings lacked the stop marker on the monitor's stale-input
    # fault. An eventual geometric arrival cannot certify that earlier stop.
    stale_fault = any(d.get('action') == 'FAULT' and
                      d.get('reason') in ('stale-scene', 'stale-odometry')
                      for d in window['decisions'])
    if (stale_fault or any('UNVERIFIED_STOP' in r for r in out['decision_reasons']) or
            any(state == 'UNVERIFIED_STOP' for _, state in window['control'])):
        reason = 'UNVERIFIED_STOP'
    if out['collision']:
        reason = 'COLLISION'
        if research and spec['actors']:
            # Diagnose only after independent contact scoring, within the
            # same evaluation window. Never grant credit for a proof.
            from impact_diagnosis import diagnose
            out['impact_diagnosis'] = diagnose(dict(spec, cutoff=end-t0), rec)
    if out['collision'] is None:
        reason = reason or 'MISSING_TRUTH_OR_ODOMETRY'
    if not arrived_at and not reason:
        reason = 'TIMEOUT' if len(odom) and odom[-1, 0] >= t0 + cap - .1 else 'INTERRUPTED'
    if rec.get('control_lost'):
        reason = 'CONTROL_LOST'
    out.update(arrived=not reason, reason=reason or '', time_s=cap if reason else arrived_at - t0,
               length_m=float(np.linalg.norm(np.diff(odom[:, 1:3], axis=0), axis=1).sum()),
               wait_s=float(np.diff(odom[:, 0])[np.abs(odom[:-1, 4]) <= .02].sum()),
               peak_steer_rad=float(abs(commands[:, 2]).max()) if commands_ok and len(commands) else None,
               jerk_sq_integral=float(np.sum(np.diff(commands[:, 1]) ** 2 /
                                             np.diff(commands[:, 0]))) if commands_ok and len(commands) > 1 else None)
    from record_trial import audit_graph
    isolated = audit_graph(rec.get('graph', [])) and audit_graph(rec.get('end_graph', []))
    covered = len(odom) > 0 and bool(odom[-1, 0] >= end - .1)
    recorded = (covered and evidence and not rec.get('control_lost') and not out['invalid_activation']
                and isolated and len(rec.get('goals', [])) == 1 and bool(rec.get('clouds'))
                and out['collision'] is not None and not rec.get('failure') and
                (spec.get('group') == 'original' or (len(commands) > 0 and bool(window['decisions']))))
    out.update(behavior=behavior(spec, window), isolated=isolated, complete=recorded)
    return out


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('folder', type=Path)
    folder = parser.parse_args().folder
    spec = json.loads((folder / 'spec.json').read_text())
    record = json.loads((folder / 'record.json').read_text())
    record['control_lost'] = (folder / 'control_lost.json').exists()
    print(json.dumps(score(spec, record), allow_nan=False, indent=2))
