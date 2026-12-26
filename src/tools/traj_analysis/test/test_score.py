import json
import sys
import unittest
from pathlib import Path
from math import pi

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'scripts'))


class ActualVehicle(unittest.TestCase):
    def setUp(self):
        self.run_spec = dict(body=[.6, .4], offset=[20, 0], goal=[0, 0],
                             walls=[], actors=[dict(radius=.3)], cutoff=60, budget_ms=100)
        self.record = dict(t0=10, odom=[[10, 0, 0, 0, 0], [10.01, 0, 0, 0, 0],
                                        [10.02, 0, 0, 0, 0]],
                           truth=[[10, 19, 0], [10.02, 21, 0]],
                           commands=[[10, 0, 0], [10.01, 0, 0], [10.02, 0, 0]],
                           reference=[[10, 9, 9], [10.02, 9, 9]])

    def test_measured_contact(self):
        from score_trial import score
        result = score(self.run_spec, self.record)
        self.assertEqual(1, result['contacts'])
        self.assertLessEqual(result['clearance_m'], 0)
        self.assertAlmostEqual(result['first_contact_s'], .004, places=5)
        self.assertFalse(result['arrived'])
        self.assertEqual(60, result['time_s'])

    def test_truth_isolation(self):
        from score_trial import score
        for data in ([], [[10, 21, 0]], [[10, 21, 0], [10.01, 20, 0]]):
            result = score(self.run_spec, dict(self.record, truth=data))
            self.assertIsNone(result['collision'])
            self.assertIsNone(result['clearance_m'])
            self.assertFalse(result['arrived'])

    def test_body_yaw_wall_and_corner(self):
        from score_trial import score
        outside = dict(self.record, truth=[[t, 20.55, .45] for t in (10, 10.02)])
        self.assertAlmostEqual(score(self.run_spec, outside)['clearance_m'],
                               2 ** .5 * .25 - .3)
        sideways = dict(self.record, truth=[[t, 20, .55] for t in (10, 10.02)])
        self.assertTrue(score(self.run_spec, sideways)['arrived'])
        for row in sideways['odom']:
            row[3] = pi / 2
        self.assertTrue(score(self.run_spec, sideways)['collision'])
        wall = dict(self.run_spec, walls=[[0, .4, 1, .25]])
        self.assertEqual(score(wall, outside)['contacts'], 1)

    def test_arrival_requires_three_fresh_control_cycles(self):
        from score_trial import score
        self.record['truth'] = [[t, 21, 0] for t in (10, 10.02)]
        self.assertAlmostEqual(score(self.run_spec, self.record)['time_s'], .02)
        self.record['odom'][0][-1] = -.021
        self.assertFalse(score(self.run_spec, self.record)['arrived'])

    def test_over_budget_and_real_activation(self):
        from score_trial import score
        self.record.update(truth=[[t, 21, 0] for t in (10, 10.02)],
                           active=[[10.01, 2]], decisions=[dict(stamp=10, observation_stamp=9.98,
                           trajectory_id=2, committed=True, action='TRACK', plan_ms=101, timeout=True)])
        result = score(self.run_spec, self.record)
        self.assertEqual(result['late_adoptions'], 1)
        self.assertAlmostEqual(result['latency_ms'][0], 30)
        self.assertFalse(result['arrived'])

    def test_latency_stages_use_ids_and_keep_signed_clock_skew(self):
        from score_trial import score
        # A newer observation arrived during the solve. The recorder saw
        # the first acknowledgement 2 ms before the scheduled start.
        first = dict(stamp=10.005, observation_stamp=10.003, trajectory_id=1,
                     input_stamp=9.987, launch_stamp=10.001, committed=True, plan_ms=65)
        legacy = dict(stamp=10.009, observation_stamp=9.999, trajectory_id=2, committed=True)
        self.record.update(decisions=[first, legacy, dict(first, trajectory_id=3)],
                           active=[[10.011, 1], [10.019, 2]],
                           publications=[dict(id=2, stamp=10.010, start=10.015),
                                         dict(id=3, stamp=10.006, start=10.013),
                                         dict(id=1, stamp=10.007, start=10.013)])
        result = score(self.run_spec, self.record)
        for field, expected in dict(latency_ms=[8, 20], observation_to_decision_ms=[2, 10],
                                    decision_to_start_ms=[8, 6], start_to_active_ms=[-2, 4],
                                    input_to_launch_ms=[14], launch_to_decision_ms=[4],
                                    input_to_active_ms=[24]).items():
            with self.subTest(field=field):
                self.assertEqual([round(t, 6) for t in result[field]], expected)

    def test_latency_stages_skip_incomplete_or_ambiguous_evidence(self):
        from score_trial import score
        event = dict(stamp=10., observation_stamp=9.99, trajectory_id=4, committed=True,
                     input_stamp=9.98, launch_stamp=9.995)
        sent = dict(id=4, stamp=10.001, start=10.008)
        self.record.update(active=[[10.01, 4]], decisions=[event], publications=[sent])
        for updates in (dict(publications=[]), dict(publications=[sent, sent]),
                        dict(publications=[dict(sent, id=5)]), dict(publications=[dict(id=4)]),
                        dict(publications=[dict(sent, start=float('nan'))]),
                        dict(publications=[dict(sent, start=9.999)]),
                        dict(publications=[dict(sent, start=10.04)]),
                        dict(active=[[10.01, 4], [10.012, 4]])):
            with self.subTest(updates=updates):
                out = score(self.run_spec, dict(self.record, **updates))
                self.assertEqual(len(out['latency_ms']), 1)
                for field in ('observation_to_decision_ms', 'decision_to_start_ms',
                              'start_to_active_ms', 'input_to_launch_ms',
                              'launch_to_decision_ms', 'input_to_active_ms'):
                    self.assertEqual(out[field], [])
        for updates in (dict(launch_stamp=None), dict(input_stamp=9.999),
                        dict(launch_stamp=10.001), dict(input_stamp=float('-inf'))):
            with self.subTest(updates=updates):
                out = score(self.run_spec, dict(self.record, decisions=[dict(event, **updates)]))
                self.assertAlmostEqual(out['decision_to_start_ms'][0], 8)
                self.assertEqual(out['input_to_launch_ms'], [])
                self.assertEqual(out['launch_to_decision_ms'], [])
                self.assertEqual(out['input_to_active_ms'], [])

    def test_reused_ids(self):
        from score_trial import score
        self.record.update(truth=[[t, 21, 0] for t in (10, 10.02)], active=[[10.01, 2]],
                           decisions=[dict(stamp=10, observation_stamp=9.98, trajectory_id=2,
                                           committed=True, action='TRACK', plan_ms=40),
                                      dict(stamp=11, observation_stamp=10.9, trajectory_id=2,
                                           committed=False, action='TRACK', plan_ms=102, timeout=True)])
        result = score(self.run_spec, self.record)
        self.assertEqual(result['late_adoptions'], 0)
        self.assertEqual(len(result['latency_ms']), 1)
        self.assertAlmostEqual(result['latency_ms'][0], 30)
        self.record['decisions'][1].update(committed=True, stamp=10.005, observation_stamp=9.99)
        self.assertFalse(score(self.run_spec, self.record)['arrived'])

    def test_stale_fault_is_unverified_even_if_vehicle_later_arrives(self):
        from score_trial import score
        self.record.update(truth=[[t, 21, 0] for t in (10, 10.02)])
        for source in ('stale-scene', 'stale-odometry'):
            # The original recorder stored FAULT with just the input reason.
            for reason in (source, 'UNVERIFIED_STOP ' + source):
                fault = dict(stamp=10.01, action='FAULT', reason=reason, committed=False)
                self.record['decisions'] = [fault, dict(stamp=10.02, action='HOLD')]
                result = score(self.run_spec, self.record)
                self.assertEqual(result['reason'], 'UNVERIFIED_STOP')
                self.assertFalse(result['arrived'])
                self.assertEqual(result['time_s'], self.run_spec['cutoff'])
                fault['stamp'] = 10.03
                self.assertTrue(score(self.run_spec, self.record)['arrived'])

    def test_research_arrival_requires_publication_and_activation_trace(self):
        from score_trial import score
        spec = dict(self.run_spec, group='C3_P3')
        graph = [['/jackal/velodyne/velodyne_points', ['/fast_planner_node']]]
        event = dict(stamp=10., action='TRACK', committed=True, trajectory_id=1,
                     observation_stamp=10., plan_ms=20.)
        self.record.update(graph=graph, end_graph=graph, goals=[[10., [[0, 0]]]],
                           truth=[[t, 21, 0] for t in (10, 10.02)], clouds=[[10., 200]],
                           decisions=[event], active=[[10.01, 1]],
                           control=[[9.9, 'HOLD'], [10.01, 'TRACK']],
                           publications=[dict(id=1, stamp=10., start=10.01)])
        self.assertTrue(score(spec, self.record)['complete'])
        for missing in (dict(publications=[]), dict(active=[]), dict(active=[], publications=[]),
                        dict(control=[]), dict(control=[[9.9, 'HOLD']]),
                        dict(publications=2*self.record['publications']),
                        dict(publications=[dict(id=2, stamp=10., start=10.01)])):
            out = score(spec, dict(self.record, **missing))
            self.assertFalse(out['complete'])
            self.assertFalse(out['arrived'])
            self.assertEqual(out['time_s'], 60)
        # A withdrawn proposal has no obligation to activate.
        following = dict(event, stamp=10.015, trajectory_id=2)
        withdrawn = dict(self.record, decisions=[event, following], invalid=[[10.019, 2]],
                         publications=self.record['publications'] +
                         [dict(stamp=10.016, start=10.018, id=2)])
        self.assertTrue(score(spec, withdrawn)['complete'])
        withdrawn['invalid'] = []
        self.assertFalse(score(spec, withdrawn)['complete'])

    def test_truncated_commands_cannot_be_paired(self):
        from score_trial import score
        from summarize_trials import compare
        spec = dict(self.run_spec, group='C3_P3', seed=1, cutoff=.4)
        graph = [['/trial/cloud', ['/fast_planner_node']]]
        times = [10. + i * .01 for i in range(41)]
        commands = [[t, float(i == 18), .6 if i == 18 else 0.] for i, t in enumerate(times)]
        rec = dict(t0=10., graph=graph, end_graph=graph, goals=[[10., [[0, 0]]]],
                   clouds=[[10., 200]], control=[[9.9, 'HOLD'], [10.01, 'TRACK']],
                   odom=[[t, 0, 0, 0, .1 if i < 38 else 0.] for i, t in enumerate(times)],
                   truth=[[t, 21, 0] for t in times], commands=commands, active=[[10.01, 1]],
                   decisions=[dict(stamp=10., action='TRACK', committed=True, trajectory_id=1,
                                   observation_stamp=10., plan_ms=20.)],
                   publications=[dict(id=1, stamp=10., start=10.01)])
        good = dict(spec, **score(spec, rec))
        self.assertTrue(good['complete'] and good['arrived'])
        self.assertEqual(good['peak_steer_rad'], .6)
        self.assertGreater(good['jerk_sq_integral'], 0.)
        base = dict(good, group='C3_P2')
        self.assertTrue(compare([good, base], 'C3_P3', 'C3_P2', [1])['valid'])
        for part, kept in [('head', commands[-3:]), ('middle', commands[:10] + commands[28:]),
                           ('tail', commands[:20]), ('empty', [])]:
            with self.subTest(part=part):
                out = dict(spec, **score(spec, dict(rec, commands=kept)))
                self.assertFalse(out['complete'])
                self.assertFalse(out['arrived'])
                self.assertEqual(out['time_s'], spec['cutoff'])
                self.assertIsNone(out['peak_steer_rad'])
                self.assertIsNone(out['jerk_sq_integral'])
                self.assertFalse(compare([out, base], 'C3_P3', 'C3_P2', [1])['valid'])
        contact = score(spec, dict(rec, commands=commands[-3:], truth=[[t, 20, 0] for t in times]))
        self.assertTrue(contact['collision'])
        self.assertEqual(contact['reason'], 'COLLISION')
        self.assertFalse(contact['complete'])

    def test_late_revoke_through_cannot_replace_a_missing_activation(self):
        from score_trial import execution_evidence
        rec = dict(t0=1., params={'timing_error': .01},
                   decisions=[dict(committed=True, trajectory_id=i, stamp=.5*i+.5) for i in (1, 2)],
                   publications=[dict(id=1, stamp=1.01, start=1.1),
                                 dict(id=2, stamp=1.5, start=1.6)],
                   active=[[1.61, 2]], invalid=[[1.9, 2]])
        self.assertFalse(execution_evidence(rec, 2., True))
        rec['invalid'].append([1.11, 1])
        self.assertTrue(execution_evidence(rec, 2., True))
        rec['invalid'][-1] = [1.13, 1]
        self.assertFalse(execution_evidence(rec, 2., True))
        rec['invalid'][-1] = [1.02, 1]
        self.assertTrue(execution_evidence(rec, 2., True))
        rec['active'] = [[1.55, 2]]
        self.assertFalse(execution_evidence(rec, 2., True))
        rec['active'] = [[1.59, 2]]
        self.assertTrue(execution_evidence(rec, 2., True))
        rec['publications'][1]['start'] = 1.4
        self.assertFalse(execution_evidence(rec, 2., True))

    def test_motion_without_activation_cannot_be_paired_even_on_timeout(self):
        from score_trial import score
        graph = [['/jackal/velodyne/velodyne_points', ['/fast_planner_node']]]
        spec = dict(self.run_spec, group='C3_P3', cutoff=.02, goal=[8, 0])
        self.record.update(graph=graph, end_graph=graph, goals=[[10., [[8, 0]]]],
                           truth=[[t, 21, 0] for t in (10, 10.02)], clouds=[[10., 200]],
                           control=[[9.9, 'HOLD']], decisions=[dict(stamp=10., action='HOLD', committed=False)])
        stopped = score(spec, self.record)
        self.assertEqual(stopped['reason'], 'TIMEOUT')
        self.assertTrue(stopped['complete'])
        self.record['odom'][1][4] = .3
        self.assertFalse(score(spec, self.record)['complete'])

    def test_control_unverified(self):
        from score_trial import score
        self.record.update(truth=[[t, 21, 0] for t in (10, 10.02)],
                           control=[[9.5, 'UNVERIFIED_STOP'], [9.6, 'HOLD']])
        self.assertTrue(score(self.run_spec, self.record)['arrived'])
        self.record['control'].append([10.01, 'UNVERIFIED_STOP'])
        self.assertEqual(score(self.run_spec, self.record)['reason'], 'UNVERIFIED_STOP')


    def test_postroll_is_raw_evidence_only(self):
        from score_trial import score
        self.record.update(truth=[[10,21,0], [10.04,21,0]], active=[[10.03, 2]],
                           invalid=[[9.9, 0], [10.01, 1], [10.03, 2]],
                           decisions=[dict(stamp=9.9, reason='UNVERIFIED_STOP'),
                                      dict(stamp=10.02, plan_ms=20),
                                      dict(stamp=10.03, observation_stamp=10.01, trajectory_id=2,
                                           committed=True, action='TRACK', plan_ms=102, timeout=True,
                                           reason='UNVERIFIED_STOP')])
        out = score(self.run_spec, self.record)
        self.assertTrue(out['arrived'], out['reason'])
        self.assertEqual(out['plan_ms'], [20])
        self.assertEqual(out['invalidations'], 1)
        self.assertEqual(out['late_adoptions'], 0)
        self.assertEqual(len(self.record['decisions']), 3)
        expired = score(dict(self.run_spec, cutoff=.02, goal=[8,0]), self.record)
        self.assertEqual(expired['reason'], 'TIMEOUT')
        self.assertEqual(expired['plan_ms'], [20])

    def test_postroll_truth_cannot_label_future_candidates(self):
        from score_trial import score
        self.record.update(truth=[[10,21,0],[10.12,21,0]], decisions=[dict(
            stamp=10.01, tracks=[dict(stamp=9.6, x=1, y=0, vx=0, vy=0)],
            candidates=[dict(accepted=True, path=[[10.01,0,0,0],[10.02,0,0,0]]),
                        dict(accepted=True, path=[[10.01,0,0,0],[10.11,0,0,0]])])])
        out = score(self.run_spec, self.record)
        self.assertEqual(out['safe'], 1)
        self.assertEqual(out['prediction_m'], [])

    def test_fixed_candidate_is_labelled_before_optimization(self):
        from score_trial import score
        safe = [[10,0,0,0,0,0],[10.02,0,0,0,0,0]]
        unsafe = [[10,1,0,0,0,0],[10.02,1,0,0,0,0]]
        self.record.update(truth=[[10,21,0],[10.02,21,0]], decisions=[dict(
            stamp=10., candidates=[dict(accepted=False, seed_profile=safe, path=[]),
                                   dict(accepted=True, seed_profile=unsafe, path=safe)])])
        out = score(self.run_spec, self.record)
        self.assertEqual(out['safe'], 1)
        self.assertEqual(out['unsafe'], 1)
        self.assertEqual(out['false_rejections'], 1)
        self.assertEqual(out['missed'], 1)
        self.assertEqual(len(out['fixed']), 2)
        self.assertFalse(out['collision'])

    def test_postroll_or_missing_seed_cannot_prove_a_corridor_pair(self):
        from score_trial import score
        path = [[10,0,0,0],[10.02,0,0,0]]
        self.record.update(truth=[[10,21,0],[10.12,21,0]], decisions=[dict(
            stamp=10., candidates=[dict(accepted=True, path=path),
                                   dict(accepted=True, path=path, seed_profile=[]),
                                   dict(accepted=True, path=path,
                                        seed_profile=[[10,0,0,0],[10.11,0,0,0]])])])
        out = score(self.run_spec, self.record)
        self.assertEqual(out['safe'], 1)
        self.assertEqual(out['fixed'], {})

    def test_interrupted_is_incomplete(self):
        from score_trial import score
        graph = [['/jackal/velodyne/velodyne_points', ['/fast_planner_node']]]
        self.record.update(graph=graph, end_graph=graph, truth=[[10,21,0],[10.02,21,0]],
                           goals=[[10,[[8,0]]]], clouds=[[10,1200]], decisions=[dict(stamp=10)])
        out = score(dict(self.run_spec, goal=[8,0]), self.record)
        self.assertEqual(out['reason'], 'INTERRUPTED')
        self.assertFalse(out['complete'])

    def test_partial_odometry_scores_are_json_serializable(self):
        from score_trial import score
        spec = dict(self.run_spec, goal=[8, 0])
        self.record['truth'] = [[10, 21, 0], [10.02, 21, 0]]
        for lost, reason in ((False, 'INTERRUPTED'), (True, 'CONTROL_LOST')):
            with self.subTest(control_lost=lost):
                out = score(spec, dict(self.record, control_lost=lost))
                saved = json.loads(json.dumps(out, allow_nan=False))
                self.assertIs(saved['complete'], False)
                self.assertIs(saved['arrived'], False)
                self.assertEqual(saved['reason'], reason)
                self.assertEqual(saved['time_s'], 60)

    def test_sweep_uses_measured_boundary_brackets(self):
        from score_trial import score
        spec = dict(self.run_spec, goal=[.9, 0])
        self.record['truth'] = [[10,20,0], [10.03,20,0]]
        self.record['odom'] = [[9.995,-.9,0,0,0], [10.005,.9,0,0,0],
                               [10.015,.9,0,0,0], [10.025,.9,0,0,0]]
        self.record['commands'] = [[10.005,0,0], [10.015,0,0], [10.025,0,0]]
        first = score(spec, self.record)
        self.assertTrue(first['collision'])
        self.assertAlmostEqual(first['first_contact_s'], 0., places=5)
        self.record['odom'] = [[10,.9,0,0,0], [10.01,.9,0,0,0],
                               [10.015,.9,0,0,0], [10.025,-.9,0,0,0]]
        self.record['commands'] = [[10,0,0], [10.01,0,0], [10.02,0,0]]
        last = score(spec, self.record)
        self.assertTrue(last['collision'])
        self.assertAlmostEqual(last['first_contact_s'], .015 + .3/180, places=5)


class Behavior(unittest.TestCase):
    def test_closed_loop_four(self):
        from score_trial import behavior
        from run_trials import manifest
        spec = manifest('four')[1]
        rec = dict(t0=10, goals=[[10, [[8, 0]]]], clouds=[[10.1, 1200]],
                   truth=[[10,25,0],[10.1,25,0],[25,24,0]],
                   odom=[[10,0,0,0,0], [18,4,2.7,0,.5], [25,8,0,0,0]],
                   decisions=[dict(stamp=10.2, observation_stamp=10.1, action='DETOUR',
                                   committed=True, trajectory_id=1,
                                   tracks=[dict(id=8, x=5, y=0, stamp=10.1, vx=-.5, vy=0)])],
                   commands=[[10.3,.1,0]], active=[[10.3,1]])
        self.assertTrue(behavior(spec, rec))
        rec['odom'][1][2] = .15
        self.assertFalse(behavior(spec, rec))
        rec['odom'][1][2] = 2.7
        rec['decisions'][0]['tracks'] = []
        self.assertFalse(behavior(spec, rec))

    def test_hold_requires_continuous_stop_and_release(self):
        from score_trial import behavior
        from run_trials import manifest
        spec = manifest('four')[2]
        track = dict(id=1, x=4, y=0, stamp=14, vx=0., vy=0.)
        rec = dict(t0=10, goals=[[10, [[8, 0]]]], clouds=[[14, 1200]],
                   truth=[[14,24,0],[14.1,24,0]],
                   odom=[[10,0,0,0,0], [13,2,0,0,.5],
                         *[[14+.01*i,2.3,0,0,0] for i in range(120)],
                         [22.4,2.5,0,0,.4], [25,4,0,0,.5], [30,8,0,0,0]],
                   decisions=[dict(stamp=14.05, observation_stamp=14, action='HOLD',
                                   tracks=[track]), dict(stamp=22, action='TRACK', committed=True,
                                                         trajectory_id=2)],
                   control=[[14, 'HOLD'], [22.2, 'TRACK']], active=[[22.2,2]])
        self.assertTrue(behavior(spec, rec))
        rec['active'][0][0] = 24  # Moving again at 22.4, well before this activation.
        self.assertFalse(behavior(spec, rec))
        rec['active'][0][0] = 22.2
        rec['odom'][50][-1] = .5
        self.assertFalse(behavior(spec, rec))
        rec['odom'][50][-1] = 0
        track['x'] = 99
        for scene in ('hold', 'cross', 'blind'):
            self.assertFalse(behavior(dict(spec, scene=scene), rec))

    def test_blind_waits_for_real_observation_and_replan(self):
        from score_trial import behavior
        from run_trials import manifest
        spec = manifest('four')[3]
        rec = dict(t0=10, goals=[[10, [[8, 0]]]], clouds=[[10, 1200],[12,1200]],
                   truth=[[10,24,-1.5],[12,24,-.7],[16,24,1.5]],
                   odom=[[10,0,0,0,0],[12,1,0,0,.5],[16,4,0,0,.5]],
                   decisions=[dict(stamp=12.05, observation_stamp=12, action='YIELD',
                                   trajectory_id=2, committed=True, postcheck=1,
                                   tracks=[dict(id=1,x=4,y=-.7,stamp=12,vx=0.,vy=.3)])],
                   active=[[12.2,2]])
        self.assertTrue(behavior(spec, rec))
        rec['active'][0][1] = 1
        self.assertFalse(behavior(spec, rec))

    def test_control_lost_overrides_early_arrival(self):
        from score_trial import score
        s = ActualVehicle()
        s.setUp()
        s.record.update(truth=[[t, 21, 0] for t in (10, 10.02)], control_lost=True)
        out = score(s.run_spec, s.record)
        self.assertEqual(out['reason'], 'CONTROL_LOST')
        self.assertFalse(out['arrived'])
        self.assertEqual(out['time_s'], 60)
