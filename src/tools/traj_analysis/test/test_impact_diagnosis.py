from itertools import product
import json
import math
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest

SCRIPTS = Path(__file__).resolve().parents[1] / 'scripts'
sys.path.insert(0, str(SCRIPTS))
from impact_diagnosis import _distance_upper, diagnose


def trial(actor_x=.511869624061152, actor_y=0., elapsed=.975):
    # A sample from the delayed approach, with times rebased to 10 s.
    vehicle = dict(wheel_base=.5, max_steering_angel=45., max_acc=1.5, max_vel=2.)
    spec = dict(body=[.458, .41559], start=[0., 0., 0.], offset=[20., 0.],
                actors=[dict(radius=.35)], cutoff=60., vehicle=vehicle)
    params = dict(enabled=True, sim_pose=True, diff_model=False, read_only=False,
                  steering_deg=45., wheel_base=.5, max_acc=1.5, max_vel=2.)
    record = dict(t0=10., params=params, control_params=params.copy(),
                  odom=[[t, 0., 0., 0., 0.] for t in (9.997, 10.002, 12.)],
                  truth=[[9.98, 21., 0.], [10.+elapsed, 20.+actor_x, actor_y]])
    return spec, record


class ImpactDiagnosis(unittest.TestCase):
    def test_scoring_preserves_collision_and_attaches_only_offline_evidence(self):
        from score_trial import score
        spec, rec = trial(.21, 0., .5)
        spec.update(walls=[], goal=[8, 0], group='C3_P3', cutoff=.5, budget_ms=100)
        rec.update(odom=[[10+i*.01, 0., 0., 0., 0.] for i in range(51)],
                   truth=[[10+i*.1, 21.-.16*i, 0.] for i in range(6)],
                   commands=[[10+i*.01, 0., 0.] for i in range(51)])
        result = score(spec, rec)
        self.assertTrue(result['collision'])
        self.assertEqual('COLLISION', result['reason'])
        self.assertFalse(result['arrived'])
        self.assertEqual('proven', result['impact_diagnosis']['status'])
        for row in rec['truth']:
            row[1] = 21.
        self.assertNotIn('impact_diagnosis', score(spec, rec))

    def test_bound_contains_turns_and_partial_arcs(self):
        # Integrate three constant-curvature legs exactly. Include shorter
        # journeys and reversals of steering, with the vehicle always forward.
        for k, arc in product((0., .4, 2., 6.), (.2, .7, 1.8)):
            for controls in product((-k, 0., k), repeat=3):
                x = y = yaw = 0.
                for turn in controls:
                    ds = arc/3
                    angle = yaw + turn*ds
                    if turn:
                        x += (math.sin(angle) - math.sin(yaw))/turn
                        y += (math.cos(yaw) - math.cos(angle))/turn
                    else:
                        x += ds*math.cos(yaw)
                        y += ds*math.sin(yaw)
                    yaw = angle
                    for a, b in ((-.1, .2), (.5, 0.), (.32, -.23), (.01, .6)):
                        upper = _distance_upper(a, b, arc, k)
                        self.assertLessEqual(math.hypot(x-a, y-b), upper + 1e-12)

    def test_full_forward_reach_from_last_rest_measurement(self):
        result = diagnose(*trial())
        self.assertEqual('proven', result['status'])
        self.assertEqual('forward_bicycle_from_rest', result['model'])
        self.assertAlmostEqual(.975, result['witness_s'])
        self.assertAlmostEqual(.75*.978**2, result['arc_upper_m'])
        self.assertAlmostEqual(2., result['curvature_max_inv_m'])
        self.assertAlmostEqual(.557795, result['contact_radius_m'])
        self.assertGreater(result['margin_m'], 0.)
        self.assertAlmostEqual(result['margin_m'] + result['distance_upper_m'], .557795)

    def test_rotation_offset_and_multiple_actors(self):
        spec, rec = trial()
        spec.update(start=[3., -7., 90.], offset=[-5., 11.],
                    actors=[dict(radius=.1), dict(radius=.35)])
        rec['odom'] = [[row[0], 3., -7., math.pi/2, 0.] for row in rec['odom']]
        rec['truth'] = [[9.98, -2., 5., -2., 5.], [10.50, -2., 4.5, -2.02, 4.5]]
        result = diagnose(spec, rec)
        self.assertEqual(1, result['actor_index'])
        self.assertGreaterEqual(result['distance_upper_m'], math.hypot(.5, .02))
        rec['truth'][1][3] = -2.4
        self.assertEqual('inconclusive', diagnose(spec, rec)['status'])

    def test_standstill_collision_is_insufficient(self):
        # In each case the actor touches the recorded stationary vehicle.
        # A forward escape may still fit, or the inscribed disc is too small.
        for case in (trial(-.4, 0., .8), trial(.2, 0., 1.5),
                     trial(.557795, 0., .2), trial(.57, 0., .2)):
            with self.subTest(case=case):
                self.assertEqual('inconclusive', diagnose(*case)['status'])

    def test_steering_and_speed_limits_are_taken_from_this_vehicle(self):
        spec, rec = trial()
        spec['vehicle']['max_steering_angel'] = 70.
        for p in (rec['params'], rec['control_params']):
            p['steering_deg'] = 70.
        self.assertEqual('inconclusive', diagnose(spec, rec)['status'])
        spec['vehicle']['max_vel'] = .1
        for p in (rec['params'], rec['control_params']):
            p['max_vel'] = .1
        result = diagnose(spec, rec)
        self.assertEqual('proven', result['status'])
        self.assertAlmostEqual(.1*.978 - .1**2/(2*1.5), result['arc_upper_m'])
        self.assertAlmostEqual(math.tan(math.radians(70))/.5, result['curvature_max_inv_m'])

    def test_missing_or_conflicting_evidence_cannot_prove_an_impact(self):
        spec, rec = trial()
        for change in (dict(truth=[]), dict(truth=rec['truth'][::-1]),
                       dict(truth=[[9.98, 21., 0.], [10.2, 20.]]),
                       dict(truth=[[9.98, 21., 0.], [10.2, 20., math.nan]]),
                       dict(t0=9.5), dict(params=dict(rec['params'], diff_model=True)),
                       dict(control_params=dict(rec['control_params'], wheel_base=.3))):
            with self.subTest(change=change):
                self.assertEqual('invalid', diagnose(spec, dict(rec, **change))['status'])
        for change in (dict(body=[0, .5]), dict(actors=[dict(radius=-.35)]),
                       dict(vehicle=dict(spec['vehicle'], max_steering_angel=90.))):
            with self.subTest(change=change):
                self.assertEqual('invalid', diagnose(dict(spec, **change), rec)['status'])

    def test_stale_moving_or_misaligned_initial_odometry(self):
        for row, column, value in ((0, 0, 9.), (0, 4, .001), (1, 4, -.001),
                                   (0, 3, math.pi), (0, 1, .05)):
            with self.subTest(row=row, column=column, value=value):
                spec, rec = trial()
                rec['odom'][row][column] = value
                self.assertEqual('invalid', diagnose(spec, rec)['status'])

    def test_pre_goal_and_post_cutoff_positions_cannot_be_witnesses(self):
        spec, rec = trial()
        spec['cutoff'] = .5
        rec['truth'][0][1] = 20.
        self.assertEqual('inconclusive', diagnose(spec, rec)['status'])

    def test_cli_reads_trial_without_changing_scores(self):
        spec, rec = trial(.205997824, 0., .727)
        with tempfile.TemporaryDirectory() as path:
            folder = Path(path)
            for name, data in [('spec', spec), ('record', rec)]:
                (folder / (name+'.json')).write_text(json.dumps(data))
            cli = [sys.executable, '-B', str(SCRIPTS / 'impact_diagnosis.py'), path]
            stdout = subprocess.check_output(cli)
            result = json.loads(stdout)
            self.assertEqual('proven', result['status'])
            self.assertEqual(diagnose(spec, rec), result)
            output = folder / 'impact.json'
            subprocess.check_call(cli + ['--out', str(output)])
            self.assertEqual(result, json.loads(output.read_text()))
            self.assertFalse((folder / 'score.json').exists())
