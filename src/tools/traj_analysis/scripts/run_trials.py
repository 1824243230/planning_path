#!/usr/bin/env python3
"""Freeze and run fresh, local ROS 1/Gazebo sessions."""
import argparse
from concurrent.futures import FIRST_COMPLETED, ThreadPoolExecutor, wait
import copy
import fcntl
import hashlib
import json
import math
import os
from pathlib import Path
import platform
import random
import signal
import socket
import subprocess
import sys
import threading
import time
import uuid

import yaml

from dynamic_scene import package_dir, simulator_launch, verify_fixture, world


CONFIG = package_dir() / 'config/dynamic_trials.yaml'
FOUR = ('cross', 'fork', 'hold', 'blind')


def manifest(suite='matrix', config=CONFIG):
    specs = yaml.safe_load(config.read_text())
    fixtures, groups = specs.pop('scenes'), specs.pop('groups')
    enclosure = specs.pop('enclosure')
    lo, hi = specs.pop('seeds')
    runs = []
    for scene in FOUR if suite == 'four' else fixtures:
        fixture = fixtures[scene]
        for seed in [1] if suite == 'four' else range(lo, hi+1):
            rng = random.Random(seed)
            case = copy.deepcopy(specs)
            case.update(scene=scene, seed=seed, adversarial=fixture.get('adversarial', False),
                        disturbance=fixture.get('disturbance', ''), actors=[],
                        walls=copy.deepcopy(enclosure + fixture.get('walls', [])))
            if seed != 1:
                case['walls'][3][0] += rng.uniform(-.25, .25)
            for track in fixture.get('tracks', []):
                lag = 0 if seed == 1 else rng.uniform(0, .5)
                knots = [[t + lag, x, y] for t, x, y in track]
                case['actors'].append(dict(radius=specs['bounds']['radius'], knots=knots))
            case['protocol'] = hashlib.sha256(json.dumps(case, sort_keys=True).encode()).hexdigest()
            for group in ['C3_P3'] if suite == 'four' else groups:
                runs.append(dict(case, group=group, mode=groups[group], budget_enforced=group!='original',
                                 id=f'{scene}-{seed:02d}-{group}'))
    return runs


def launch_args(spec):
    original = spec['group'] == 'original'
    args = ['roslaunch', 'plan_manage', 'kino_replan.launch' if original
            else 'dynamic_research.launch', 'headless:=true']
    keys = dict(zip(('init_x', 'init_y', 'init_phi'), spec['start']))
    keys.update(spec['map'])
    if original:
        keys.update(sim_pose=True, B_Spline_LocalPlanner=True)
    else:
        keys.update(spec['vehicle'], budget_ms=spec['budget_ms'], **spec['mode'])
    if spec['disturbance']:
        keys.update(cloud_topic='/trial/cloud')
    for key, value in keys.items():
        args.append(key + ':=' + (str(value).lower() if isinstance(value, bool) else str(value)))
    return args


def reserve_port(pool, leases):
    # The kernel can assign an ephemeral port to a ROS node's XML-RPC server
    # between probing and gzserver startup. Stay outside that pool, and hold
    # a Linux abstract socket for each chosen port across sibling launchers.
    for port in random.SystemRandom().sample(pool, min(len(pool), 128)):
        lease = socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM)
        try:
            lease.bind('\0tgh-trial-' + str(port))
            with socket.socket() as probe:
                probe.bind(('0.0.0.0', port))
        except OSError:
            lease.close()
            continue
        if leases is None:
            lease.close()
        else:
            leases.append(lease)
        return port
    raise RuntimeError('NO_PRIVATE_PORT')


def isolated_env(home, leases=None):
    env = os.environ.copy()
    for key in ('ROS_HOSTNAME', 'ROS_NAMESPACE', 'ROS_LOG_DIR', 'ROS_LAUNCH_SSH_UNKNOWN'):
        env.pop(key, None)
    low, high = map(int, Path('/proc/sys/net/ipv4/ip_local_port_range').read_text().split())
    begin, end = (12000, low) if low >= 12256 else (high+1, 65536)
    mid = (begin+end) // 2
    ros = reserve_port(range(begin, mid), leases)
    gz = reserve_port(range(mid, end), leases)
    env.update(ROS_MASTER_URI='http://127.0.0.1:' + str(ros),
               GAZEBO_MASTER_URI='http://127.0.0.1:' + str(gz),
               ROS_IP='127.0.0.1', GAZEBO_IP='127.0.0.1', ROS_HOME=str(home),
               GAZEBO_MODEL_DATABASE_URI='', PYTHONDONTWRITEBYTECODE='1')
    return env


def check_cancelled(cancel):
    if cancel is not None and cancel.is_set():
        raise KeyboardInterrupt


def start_master(folder, env, log, cancel=None):
    import xmlrpc.client
    uri = env['ROS_MASTER_URI']
    process = subprocess.Popen(['rosmaster', '--core', '-p', uri.rsplit(':', 1)[1]],
                               env=env, cwd=folder, start_new_session=True,
                               stdout=log, stderr=subprocess.STDOUT)
    try:
        master = xmlrpc.client.ServerProxy(uri)
        for _ in range(100):
            check_cancelled(cancel)
            if process.poll() is not None:
                break
            try:
                if master.getPid('/trial')[2] != process.pid:
                    raise RuntimeError('FOREIGN_MASTER')
                master.setParam('/trial', '/run_id', str(uuid.uuid4()))
                master.setParam('/trial', '/use_sim_time', True)
                env['TGH_PRIVATE_MASTER'] = uri
                return process
            except ConnectionRefusedError:
                time.sleep(.05)
        raise RuntimeError('MASTER_FAILED')
    except BaseException:
        stop(process)
        raise


def shutdown_request(signum, frame):
    # Treat SIGTERM from a batch supervisor like Ctrl-C so the isolated
    # subprocess groups follow the same cleanup and failure bookkeeping.
    raise KeyboardInterrupt


def stop(process):
    if process is None or process.poll() is not None:
        return
    for sig, wait in ((signal.SIGINT, 20), (signal.SIGTERM, 4), (signal.SIGKILL, 2)):
        try:
            os.killpg(process.pid, sig)
            process.wait(wait)
            return
        except ProcessLookupError:
            return
        except subprocess.TimeoutExpired:
            continue


def stop_orphans(folder, token):
    # roslaunch nodes can start new process groups. If the launcher died
    # before its normal shutdown, reap only processes in this trial's
    # private ROS_HOME that also inherited its unguessable session marker.
    marker = ('TGH_TRIAL_TOKEN=' + token).encode()
    for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGKILL):
        found = False
        for proc in Path('/proc').iterdir():
            if not proc.name.isdigit():
                continue
            try:
                if not (proc / 'cwd').samefile(folder):
                    continue
                if marker not in (proc / 'environ').read_bytes().split(b'\0'):
                    continue
                os.kill(int(proc.name), sig)
                found = True
            except (FileNotFoundError, PermissionError, ProcessLookupError):
                continue
        if not found:
            break
        time.sleep(.2)


def session(folder, spec, timeout, replay=None, mode=None, save_inputs=False, cancel=None):
    from record_trial import write
    from score_trial import score
    check_cancelled(cancel)
    folder.mkdir(parents=True)
    leases = []
    env = isolated_env(folder, leases)
    env['TGH_TRIAL_TOKEN'] = uuid.uuid4().hex
    for key in ('OMP_NUM_THREADS', 'OPENBLAS_NUM_THREADS', 'MKL_NUM_THREADS'):
        env[key] = str(spec['threads'])
    args = launch_args(spec)
    args.insert(1, '--wait')
    recorder = [sys.executable, str(Path(__file__).with_name('record_trial.py').resolve()), str(folder)]
    if replay:
        args.append('read_only:=true')
        recorder.extend(['--replay', str(replay), '--truth', mode])
    else:
        (folder / 'scene.world').write_text(world(spec))
        (folder / 'simulator.launch').write_text(simulator_launch(spec))
        args.append('gazebo_launch:=' + str(folder / 'simulator.launch'))
        args.append('world_name:=' + str(folder / 'scene.world'))
        if save_inputs:
            recorder.append('--save-inputs')
    write(folder, 'spec.json', spec)
    write(folder, 'launch.json', dict(command=args, ros=env['ROS_MASTER_URI'],
                                     gazebo=env['GAZEBO_MASTER_URI']))
    master = launch = capture = None
    failure = ''
    with (folder / 'launch.log').open('w') as log, (folder / 'recorder.log').open('w') as output:
        try:
            check_cancelled(cancel)
            master = start_master(folder, env, log, cancel)
            check_cancelled(cancel)
            launch = subprocess.Popen(args, cwd=folder, env=env, start_new_session=True,
                                      stdout=log, stderr=subprocess.STDOUT)
            check_cancelled(cancel)
            capture = subprocess.Popen(recorder, cwd=folder, env=env, start_new_session=True,
                                       stdout=output, stderr=subprocess.STDOUT)
            deadline = time.monotonic() + timeout
            while capture.poll() is None:
                check_cancelled(cancel)
                if (folder / 'control_lost.json').exists():
                    # Let the guard finish its bounded pause check before teardown.
                    time.sleep(.25)
                    failure = 'CONTROL_LOST'
                    break
                if launch.poll() is not None or master.poll() is not None:
                    failure = 'LAUNCH_EXIT'
                    break
                if time.monotonic() > deadline:
                    failure = 'WALL_TIMEOUT'
                    break
                time.sleep(.02)
            if not failure and capture.returncode:
                failure = 'RECORDER_EXIT'
        except KeyboardInterrupt:
            (folder / 'failure.txt').write_text('INTERRUPTED')
            raise
        except (RuntimeError, OSError) as exc:
            failure = str(exc)
        finally:
            stop(capture)
            stop(launch)
            stop(master)
            stop_orphans(folder, env['TGH_TRIAL_TOKEN'])
            for lease in leases:
                lease.close()
    if (folder / 'control_lost.json').exists():
        failure = 'CONTROL_LOST'
    if failure:
        (folder / 'failure.txt').write_text(failure)
    if replay:
        if failure:
            raise RuntimeError(f'{folder}: {failure}')
        return json.loads((folder / 'isolation.json').read_text())
    try:
        rec = json.loads((folder / 'record.json').read_text())
        if not rec.get('t0') or not rec.get('odom'):
            raise ValueError(failure or rec.get('failure') or 'NO_EVIDENCE')
        if failure:
            rec['failure'] = failure
        rec['control_lost'] = failure == 'CONTROL_LOST'
        result = score(spec, rec)
    except (ValueError, KeyError, TypeError, IndexError, OSError) as exc:
        result = dict(arrived=False, time_s=spec['cutoff'], collision=None, complete=False,
                      reason=failure or str(exc))
    write(folder, 'score.json', result)
    return result


def run_bounded(items, jobs, work):
    # Only the main thread receives terminal signals. Each worker keeps
    # ownership of its Popen handles through startup, polling and teardown.
    # At most jobs calls are outstanding, including jobs still starting.
    cancel = threading.Event()
    pending = iter(enumerate(items))
    active, results = {}, {}
    with ThreadPoolExecutor(max_workers=jobs) as pool:
        try:
            while True:
                while len(active) < jobs:
                    entry = next(pending, None)
                    if entry is None:
                        break
                    index, item = entry
                    active[pool.submit(work, item, cancel)] = index
                if not active:
                    break
                for future in wait(active, return_when=FIRST_COMPLETED).done:
                    results[active.pop(future)] = future.result()
        finally:
            # Wake active workers BEFORE the executor waits for them.
            cancel.set()
    return [results[i] for i in range(len(results))]


def execute_runs(output, runs, suite, timeout, jobs):
    def execute(spec, cancel):
        check_cancelled(cancel)
        print('Starting', spec['id'], flush=True)
        result = session(output / spec['id'], spec, timeout,
                         save_inputs=suite == 'four' and spec['scene'] == 'cross', cancel=cancel)
        print(spec['id'], result['reason'] or 'ARRIVED', result['time_s'], flush=True)
        # Retain no per-frame metrics once the session is on disk.
    run_bounded(runs, jobs, execute)


def run_replay(output, bag, timeout, jobs=1):
    spec = manifest('four')[0]
    def replay(mode, cancel):
        return session(output / mode, spec, timeout, replay=bag, mode=mode, cancel=cancel)
    return run_bounded(('on', 'off', 'opposite'), jobs, replay)


def version():
    package = package_dir().resolve()
    # Installed packages live in <prefix>/share. Never walk the entire prefix.
    if package.parts[-3:] != ('src', 'tools', 'traj_analysis'):
        return {'git': None}
    source = package.parents[1]
    root = source.parent
    commit = None
    git = root / '.git'
    if git.is_file() or (git / 'HEAD').is_file():
        try:
            commit = subprocess.check_output(['git', 'rev-parse', '--verify', 'HEAD'],
                                             cwd=root, text=True, stderr=subprocess.DEVNULL).strip()
        except (OSError, subprocess.CalledProcessError):
            pass  # The source fingerprint also works without a usable Git checkout.

    extensions = {'.h', '.hpp', '.hxx', '.c', '.cc', '.cpp', '.cxx', '.cmake',
                  '.xml', '.launch', '.test', '.yaml', '.yml', '.msg', '.srv',
                  '.py', '.sh', '.world', '.xacro', '.urdf', '.sdf', '.gazebo'}
    checksum = hashlib.sha256()
    for path in sorted(source.rglob('*')):
        if path.suffix not in extensions and path.name != 'CMakeLists.txt':
            continue
        if path.is_file() and not path.is_symlink():
            checksum.update(path.relative_to(root).as_posix().encode() + b'\0')
            checksum.update(hashlib.sha256(path.read_bytes()).digest())
    return {'git': commit, 'sources_sha256': checksum.hexdigest()}


def prepare_runs(output, registration, resume):
    from record_trial import write
    config = output / 'dynamic_trials.yaml'
    if resume:
        saved = json.loads((output / 'manifest.json').read_text())
        if saved != registration or config.read_bytes() != CONFIG.read_bytes():
            raise ValueError('registration, sources, settings or resources changed')
        # Preserve every completed, failed and interrupted attempt, even if its
        # output is incomplete. Only never-started sessions are eligible.
        return [r for r in saved['runs'] if not (output / r['id']).exists()]
    if any(output.iterdir()):
        raise ValueError('output must be new or empty to preserve previous measurements')
    config.write_bytes(CONFIG.read_bytes())
    write(output, 'manifest.json', registration)
    return registration['runs']


def main():
    from record_trial import verify_replays, write
    from summarize_trials import summarize
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--out', type=Path, required=True, help='new trial directory')
    parser.add_argument('--suite', choices=['four', 'matrix'], default='four')
    parser.add_argument('--scene', help='select one scene for an incomplete diagnostic run')
    parser.add_argument('--group')
    parser.add_argument('--seed', type=int)
    parser.add_argument('--execute', action='store_true', help='actually start ROS and Gazebo')
    parser.add_argument('--resume', action='store_true', help='execute only previously unstarted sessions')
    parser.add_argument('--replay', type=Path, help='run truth isolation on the given inputs.bag')
    parser.add_argument('--timeout', type=float, default=240, help='wall seconds per session')
    parser.add_argument('--jobs', type=int, default=1, choices=range(1, 5),
                        help='maximum number of isolated sessions running at once')
    args = parser.parse_args()
    if not math.isfinite(args.timeout) or args.timeout <= 0:
        parser.error('--timeout must be a finite positive number of wall seconds')
    output = args.out.resolve()
    if args.resume and (not args.execute or args.replay or not (output / 'manifest.json').is_file()):
        parser.error('--resume requires --execute and a previous registration')
    if not args.resume and output.exists() and any(output.iterdir()):
        parser.error('output must be new or empty to preserve previous measurements')
    output.mkdir(parents=True, exist_ok=True)
    if args.replay:
        if not args.execute or not args.replay.is_file():
            parser.error('--replay requires --execute and a recorded bag')
        records = run_replay(output, args.replay.resolve(), args.timeout, args.jobs)
        passed = verify_replays(records)
        write(output, 'report.json', dict(truth_isolation=passed))
        return 0 if passed else 1
    runs = manifest(args.suite)
    summary = dict(suite=args.suite, groups=sorted({r['group'] for r in runs}),
                   scenes=sorted({r['scene'] for r in runs}), seeds=sorted({r['seed'] for r in runs}),
                   hypotheses=runs[0]['hypotheses'], version=version(),
                   resources=dict(host=platform.node(), cpu=platform.processor(),
                                  available_cores=sorted(os.sched_getaffinity(0)),
                                  ros=os.environ.get('ROS_DISTRO'), threads=runs[0]['threads'],
                                  jobs=args.jobs, wall_timeout_s=args.timeout))
    selected = [r for r in runs if all(value is None or r[key] == value for key, value in
                                       [('scene', args.scene), ('seed', args.seed), ('group', args.group)])]
    if not selected:
        parser.error('unknown scene, group or seed for the selected suite')
    summary['partial'] = len(selected) != len(runs)
    for spec in selected:
        for key in ('resources', 'version'):
            spec[key] = hashlib.sha256(json.dumps(summary[key], sort_keys=True).encode()).hexdigest()
    summary['runs'] = selected
    summary['witnesses'] = {r['scene']: verify_fixture(r) for r in manifest('four')}
    lock = os.open(output, os.O_RDONLY | os.O_DIRECTORY)
    try:
        try:
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
            pending = prepare_runs(output, summary, args.resume)
        except (OSError, ValueError) as exc:
            parser.error(str(exc))
        print(f'{len(pending)} unstarted sessions at {output}', flush=True)
        if not args.execute:
            return 0
        execute_runs(output, pending, args.suite, args.timeout, args.jobs)
        report = summarize(output)
    finally:
        os.close(lock)
    passed = report['complete'] and all(r.get('functional_pass', True)
                                       for r in report['scenes'].values())
    return 0 if passed else 1


if __name__ == '__main__':
    signal.signal(signal.SIGTERM, shutdown_request)
    try:
        raise SystemExit(main())
    except KeyboardInterrupt:
        raise SystemExit(130)
