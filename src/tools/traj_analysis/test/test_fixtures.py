import sys
import unittest
import xml.etree.ElementTree as ET
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'scripts'))


class Fixtures(unittest.TestCase):
    def test_closed_loop_four(self):
        from run_trials import manifest
        from dynamic_scene import verify_fixture, positions, world
        cases = manifest('four')
        self.assertEqual([r['scene'] for r in cases], ['cross', 'fork', 'hold', 'blind'])
        for r in cases:
            self.assertEqual((r['group'], r['seed']), ('C3_P3', 1))
            witness = verify_fixture(r)
            self.assertGreater(witness['clearance_m'], 0)
            self.assertLess(witness['duration_s'], 60)
            self.assertTrue(witness['unimpeded_collision'])
            if r['scene'] == 'blind':
                self.assertGreater(witness['first_visible_clearance_m'], 1.74)
            xml = ET.fromstring(world(r))
            self.assertEqual(len(xml.findall('./world/model[@name="actor0"]')), 1)
            self.assertEqual(positions(r, -1), positions(r, 0))
            self.assertEqual(positions(r, 61), positions(r, 60))

    def test_measured_contact(self):
        from run_trials import manifest
        from dynamic_scene import positions
        r = manifest('four')[0]
        self.assertEqual(positions(r, 3), [24, 0])
        self.assertNotEqual(positions(r, 3), positions(r, 2))

    def test_spawn_at_the_odometry_pose(self):
        from dynamic_scene import simulator_launch
        from run_trials import manifest
        # The common vehicle starts shifted in Gazebo. A wheel joint can
        # diverge if it is spawned in the ground and teleported at startup.
        for spec in manifest('matrix')[:11]:
            xml = ET.fromstring(simulator_launch(spec))
            node = xml.find("./node[@name='spawn_model']")
            args = node.get('args').split()
            for flag, value in (('-x',20.),('-y',0.),('-z',.1),('-Y',0.)):
                self.assertEqual(args.count(flag), 1)
                self.assertEqual(float(args[args.index(flag)+1]), value)
            self.assertIsNotNone(xml.find("./include/arg[@name='world_name']"))
