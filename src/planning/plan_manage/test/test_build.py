#!/usr/bin/env python3
"""Exercise the declared build graph and the exported, generated ROS types."""
import io
import unittest

import rospkg


class Build(unittest.TestCase):
    def test_build_order(self):
        ros = rospkg.RosPack()
        from catkin_pkg.package import parse_package
        manifest = parse_package(ros.get_path("car_mpc"))
        deps = {dep.name for dep in manifest.build_depends}
        self.assertFalse({'plan_manage', 'bspline'} - deps)

    def test_generated_message(self):
        from plan_manage.msg import Bspline
        msg = Bspline(order=3, traj_id=7, knots=[0.1, 0.2])
        buffer = io.BytesIO()
        msg.serialize(buffer)
        self.assertEqual(Bspline().deserialize(buffer.getvalue()), msg)

if __name__ == '__main__':
    unittest.main()
