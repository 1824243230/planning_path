import os
import subprocess
import unittest
from pathlib import Path


class Legacy(unittest.TestCase):
    def test_legacy_usage(self):
        default = Path.cwd()
        if not (default / 'calPathInfo').is_file():
            default = Path(__file__).resolve().parents[4] / '.catkin_ws/devel/lib/traj_analysis'
        folder = Path(os.getenv('TRAJ_ANALYSIS_LIB', default))
        for name, param in [('calPathInfo', 'path_file'), ('calTrajInfo', 'trajectory_file')]:
            process = subprocess.run([str(folder / name)], capture_output=True, text=True)
            self.assertEqual(process.returncode, 1)
            self.assertIn('<' + param + '.txt>', process.stderr)
