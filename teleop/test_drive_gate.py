import unittest
from unittest.mock import patch
from drive_gate import DriveGate
from teleop_web import TeleopState


class DriveTests(unittest.TestCase):
    def setUp(self):
        self.gate = DriveGate(TeleopState())
        self.cmd = dict(seq=1, vx=1, vy=0, wz=1, max_linear=.5, max_angular=2)

    def test_no_activation_until_ready(self):
        with self.assertRaises(ValueError):
            self.gate.arm()
        with self.assertRaises(ValueError):
            self.gate.command(self.cmd)

    def test_owner_limits_and_stop(self):
        self.gate.problem = ''
        self.cmd['owner'] = self.gate.arm()
        with self.assertRaises(ValueError):
            self.gate.arm()
        self.gate.command(self.cmd)
        self.assertEqual(self.gate.state.snapshot()[3:], (.2, .5))
        with self.assertRaises(ValueError):
            self.gate.command(self.cmd)
        self.gate.stop()
        self.cmd['seq'] += 1
        with self.assertRaises(ValueError):
            self.gate.command(self.cmd)
        self.assertEqual(self.gate.state.snapshot()[:3],(0,0,0))

    def test_timeout_and_conflict(self):
        self.gate.problem = ''
        self.cmd['owner'] = self.gate.arm()
        with patch('drive_gate.time.monotonic',return_value=self.gate.deadline+.001):
            with self.assertRaises(ValueError):
                self.gate.command(self.cmd)
        self.gate.arm()
        self.gate.problem = 'conflict'
        self.assertFalse(self.gate.check())
