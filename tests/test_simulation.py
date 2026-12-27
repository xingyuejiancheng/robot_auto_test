import unittest
from simulation.check_exit import check_exit


class SimulationExit(unittest.TestCase):
    def test_all_children_must_exit(self):
        start = 'process started with pid [123]\nprocess started with pid [456]\n'
        clean = 'process has finished cleanly [pid 456]\nprocess has finished cleanly [pid 123]'
        self.assertEqual(check_exit(start + clean), 2)
        for broken in ('', start, start + clean.splitlines()[0], start + clean + ' SIGSEGV'):
            with self.assertRaises(ValueError):
                check_exit(broken)
