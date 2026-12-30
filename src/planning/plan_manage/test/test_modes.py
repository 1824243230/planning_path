#!/usr/bin/env python3
"""Resolve actual ROS launch graphs and parameters without starting nodes."""
import math
import os
from pathlib import Path
import shlex
import subprocess
import unittest
import xml.etree.ElementTree as ET

import yaml


PACKAGE = Path(__file__).resolve().parents[1]
ROOT = PACKAGE.parents[1]
PLANNER = '/fast_planner_node/'
MPC = '/car_mpc/'
SIM = '/car_simulator/simulator/'


class LaunchModes(unittest.TestCase):
    def launch(self, option, entry, *args):
        # The build workspace can contain just the compiled planning packages.
        env = os.environ.copy()
        if 'read_only:=true' not in args:
            env['ROS_PACKAGE_PATH'] = os.pathsep.join(
                [str(ROOT / subdir) for subdir in ('simulation', 'cmu')]
                + [env.get('ROS_PACKAGE_PATH', '')])
        return subprocess.run(['roslaunch', option, str(PACKAGE / 'launch' / entry), *args],
                              env=env, capture_output=True, text=True, timeout=30)

    def resolve(self, entry, *args):
        nodes = self.launch('--nodes', entry, *args)
        self.assertEqual(nodes.returncode, 0, nodes.stderr)
        params = self.launch('--dump-params', entry, *args)
        self.assertEqual(params.returncode, 0, params.stderr)
        return set(nodes.stdout.splitlines()), yaml.safe_load(params.stdout)

    def test_legacy_cmu(self):
        nodes, p = self.resolve('kino_replan.launch')
        self.assertTrue({'/localPlanner', '/slam_sim_output_node', '/rvizvisualisation'} <= nodes)
        self.assertFalse({'/car_mpc', '/research_guard', '/car_simulator'} & nodes)
        self.assertFalse(p[PLANNER + 'fsm/B_Spline_LocalPlanner'])
        self.assertTrue(Path(p[PLANNER + 'topo_prm/sample_points_file']).is_file())
        self.assertTrue((Path(p['/localPlanner/pathFolder']) / 'correspondences.txt').is_file())
        self.assertTrue(p['/use_sim_time'])
        self.assertFalse(p[PLANNER + 'research/enabled'])

    def test_legacy_tgh(self):
        for extra in ((), ('headless:=true', 'world_name:=/tmp/reference.world')):
            nodes, p = self.resolve('kino_replan.launch', 'B_Spline_LocalPlanner:=true',
                                    'sim_pose:=true', *extra)
            self.assertTrue({'/car_mpc', '/car_simulator', '/gazebo'} <= nodes)
            self.assertFalse({'/localPlanner', '/research_guard'} & nodes)
            self.assertEqual('/rvizvisualisation' in nodes, not extra)
            self.assertTrue(p[PLANNER + 'fsm/B_Spline_LocalPlanner'])
            self.assertEqual(0, p[PLANNER + 'manager/dynamic_environment'])
            self.assertTrue(p['/use_sim_time'])
            self.assertEqual(p[SIM + 'wheel_base'], 0.5)
            self.assertEqual(p[MPC + 'car_mpc/delta_max'], 45.0)
            for ns in (PLANNER, MPC, '/traj_server/'):
                self.assertFalse(p[ns + 'research/enabled'])

    def test_legacy_prediction_parameters(self):
        _, p = self.resolve('kino_replan.launch', 'B_Spline_LocalPlanner:=true',
                            'sim_pose:=true', 'dynamic_environment:=1', 'prediction_obj_num:=2')
        self.assertEqual(1, p[PLANNER + 'manager/dynamic_environment'])
        self.assertEqual(2, p[PLANNER + 'prediction/obj_num'])
        self.assertFalse(p[PLANNER + 'research/enabled'])
        bad = self.launch('--nodes', 'kino_replan.launch', 'B_Spline_LocalPlanner:=true',
                          'dynamic_environment:=1', 'prediction_obj_num:=0')
        self.assertNotEqual(0, bad.returncode)
        self.assertIn('invalid_legacy_prediction', bad.stderr)

    def test_mode_guard_real(self):
        for entry in ('kino_replan_real.launch', 'kino_replan_real_reuse.launch'):
            nodes, p = self.resolve(entry, 'research_enabled:=true')
            self.assertFalse({'/car_mpc', '/research_guard', '/car_simulator', '/gazebo'} & nodes)
            self.assertFalse(p['/use_sim_time'])
            self.assertFalse(p[PLANNER + 'research/enabled'])
            self.assertFalse(p['/traj_server/research/enabled'])
            self.assertNotIn(PLANNER + 'research/corridor', p)

    def test_default_world_starts_at_zero(self):
        # The spawn service may accept a request before the first /clock.
        # Restoring an old simulation time can exhaust its timeout in one tick.
        cmd = self.launch('--args=/gazebo', 'dynamic_research.launch', 'headless:=false')
        self.assertEqual(cmd.returncode, 0, cmd.stderr)
        world, = [arg for arg in shlex.split(cmd.stdout) if arg.endswith('.world')]
        scene = ET.parse(world)
        self.assertNotIn('librotors_gazebo_ros_interface_plugin.so',
                         {plugin.get('filename') for plugin in scene.iter('plugin')})
        for stamp in scene.findall('./world/state/sim_time'):
            self.assertEqual([int(v) for v in stamp.text.split()], [0, 0], world)

    def test_pose_mode_loads_only_required_vehicle_plugins(self):
        optional = {'librotors_gazebo_odometry_no_tf_plugin.so',
                    'librealsense_gazebo_plugin.so', 'libgazebo_ros_control.so'}
        for pose in (True, False):
            entry = 'dynamic_research.launch' if pose else 'kino_replan.launch'
            _, params = self.resolve(entry)
            model = ET.fromstring(params['/robot_description'])
            plugins = {plugin.get('filename') for plugin in model.iter('plugin')}
            laser = 'libtgh_velodyne_gpu.so' if pose else 'libgazebo_ros_velodyne_gpu_laser.so'
            self.assertIn(laser, plugins)
            self.assertEqual(plugins & optional, set() if pose else optional)

    def test_vehicle_spawn_matches_simulated_odometry(self):
        for args in ((), ('init_x:=-15', 'init_y:=1.2', 'init_phi:=45')):
            _, params = self.resolve('dynamic_research.launch', *args)
            spawn = self.launch('--args=/spawn_model', 'dynamic_research.launch', *args)
            self.assertEqual(spawn.returncode, 0, spawn.stderr)
            cmd = shlex.split(spawn.stdout)
            for axis in 'xyz':
                flag = '-' + axis
                self.assertEqual(cmd.count(flag), 1, cmd)
                self.assertAlmostEqual(float(cmd[cmd.index(flag)+1]),
                                       params[SIM+'init_state_'+axis] + params[SIM+'offset_gazebo_world_'+axis])
            self.assertAlmostEqual(float(cmd[cmd.index('-Y')+1]), math.radians(params[SIM+'phi']))

    def test_mode_guard(self):
        nodes, p = self.resolve('dynamic_research.launch')
        self.assertTrue({'/fast_planner_node', '/car_mpc', '/car_simulator', '/gazebo'} <= nodes)
        self.assertFalse({'/localPlanner', '/rvizvisualisation', '/slam_sim_output_node'} & nodes)
        self.assertTrue(p['/use_sim_time'])
        self.assertTrue(p['/traj_server/research/enabled'])
        self.assertIn('/research_guard', nodes)
        self.assertEqual(p['/research_guard/startup_cloud'], '/jackal/velodyne/velodyne_points')
        self.assertTrue(p[PLANNER + 'fsm/B_Spline_LocalPlanner'])
        self.assertTrue(p[PLANNER + 'manager/only2D'])
        self.assertTrue(p[PLANNER + 'sdf_map/need_map_2D'])
        self.assertEqual(p[PLANNER + 'sdf_map/perception_data_type'], 2)
        self.assertEqual(p[PLANNER + 'manager/dynamic_environment'], 0)
        self.assertFalse(p[SIM + 'Diff_Model'])
        self.assertFalse(p[MPC + 'car_mpc/Diff_Model'])
        for ns in (PLANNER, MPC):
            for key, value in dict(enabled=True, read_only=False, corridor='C3', strategy='P3',
                                   time_optimization=True, budget_ms=100, wheel_base=0.5,
                                   steering_deg=45.0, max_vel=2.0, max_acc=1.5).items():
                self.assertEqual(p[ns + 'research/' + key], value, key)

    def test_mode_guard_overrides(self):
        _, p = self.resolve('dynamic_research.launch', 'wheel_base:=0.7', 'max_steering_angel:=35.5',
                            'max_vel:=1.8', 'max_acc:=1.4', 'ddelta_max:=2.0', 'corridor:=C1',
                            'strategy:=P2', 'budget_ms:=90', 'time_optimization:=false',
                            'margin_weight:=0', 'init_x:=-15', 'init_phi:=45.0')
        self.assertEqual(p[SIM + 'init_state_x'], -15)
        self.assertEqual(p[SIM + 'phi'], 45.0)
        self.assertEqual(p[SIM + 'wheel_base'], 0.7)
        for ns in (PLANNER, MPC):
            for key, value in dict(wheel_base=0.7, steering_deg=35.5, max_vel=1.8, max_acc=1.4,
                                   ddelta_max=2.0, corridor='C1', strategy='P2', budget_ms=90,
                                   time_optimization=False, margin_weight=0).items():
                self.assertEqual(p[ns + 'research/' + key], value, key)
        for prefix, angle in ((PLANNER + 'search_2D/', 'steering_angle'), (MPC + 'car_mpc/', 'delta_max')):
            radius = p[prefix + 'wheel_base'] / math.tan(math.radians(p[prefix + angle]))
            self.assertAlmostEqual(radius, 0.9813638061334352, places=7)
        self.assertEqual(p[MPC + 'car_mpc/ddelta_max'], 2.0)
        self.assertEqual(p[MPC + 'car_mpc/a_max'], 1.4)
        self.assertEqual(p[PLANNER + 'optimization/max_vel'], 1.8)

    def test_mode_guard_read_only(self):
        nodes, p = self.resolve('dynamic_research.launch', 'read_only:=true')
        self.assertEqual(nodes, {'/fast_planner_node'})
        self.assertTrue(p['/use_sim_time'])
        self.assertTrue(p[PLANNER + 'research/read_only'])
        self.assertNotIn(MPC + 'research/enabled', p)

    def test_mode_guard_reject(self):
        for arg in ('Diff_Model:=true', 'B_Spline_LocalPlanner:=false', 'sim_pose:=false',
                    'perception_data_type:=1', 'wheel_base:=0', 'max_steering_angel:=90',
                    'max_vel:=-1', 'max_acc:=0', 'ddelta_max:=0', 'corridor:=C4',
                    'strategy:=P0', 'budget_ms:=0', 'margin_weight:=-1'):
            with self.subTest(arg=arg):
                result = self.launch('--nodes', 'dynamic_research.launch', arg)
                self.assertNotEqual(result.returncode, 0)
                self.assertNotIn('/car_mpc', result.stdout)
                self.assertIn('invalid_research', result.stderr)


if __name__ == '__main__':
    unittest.main()
