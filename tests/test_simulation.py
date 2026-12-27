import shutil
import subprocess
import unittest
from pathlib import Path
from tempfile import TemporaryDirectory
from simulation.check_exit import check_exit


class SimulationExit(unittest.TestCase):
    def test_all_children_must_exit(self):
        start = 'process started with pid [123]\nprocess started with pid [456]\n'
        clean = 'process has finished cleanly [pid 456]\nprocess has finished cleanly [pid 123]'
        self.assertEqual(check_exit(start + clean), 2)
        for broken in ('', start, start + clean.splitlines()[0], start + clean + ' SIGSEGV'):
            with self.assertRaises(ValueError):
                check_exit(broken)


@unittest.skipUnless(shutil.which("bash"), "Bash required for Gazebo launchers")
class SimulationLauncher(unittest.TestCase):
    root = Path(__file__).resolve().parents[1]

    def run_script(self, script, *args):
        with TemporaryDirectory() as cwd:
            return subprocess.run(
                ["bash", self.root / script, *args],
                cwd=cwd, text=True, capture_output=True, timeout=5,
            )

    def test_new_and_legacy_entry_points(self):
        for script in ("simulation/run.sh", "examples/gazebo.sh"):
            with self.subTest(script=script):
                result = self.run_script(script, "--help")
                self.assertEqual(result.returncode, 0, result.stderr)
                self.assertIn("airport", result.stdout)
                self.assertIn("ackermann drive", result.stdout)

    def test_bad_profiles_fail_before_ros_startup(self):
        for args in (("unknown",), ("stock", "turn"), ("ackermann", "drive", "bend"),
                     ("bicycle", "navigation", "extra")):
            with self.subTest(args=args):
                result = self.run_script("simulation/run.sh", *args)
                self.assertEqual(result.returncode, 2, result.stderr)
                self.assertIn("Usage:", result.stderr)

    def test_shell_syntax(self):
        for script in ("simulation/run.sh", "simulation/process_group.sh",
                       "simulation/ackermann/drive.sh", "examples/gazebo.sh"):
            with self.subTest(script=script):
                subprocess.run(["bash", "-n", self.root / script], check=True)
