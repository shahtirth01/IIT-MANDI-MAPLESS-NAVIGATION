import unittest
from unittest.mock import patch
from start_gate import StartGate


class GateTest(unittest.TestCase):
    @patch('start_gate.read_line',return_value='START')
    def test_early_revoked_expired_and_consumed(self,read):
        g = StartGate()
        g.poll(0)
        self.assertFalse(g.confirm(.01))
        g.poll(.03)
        g.clear()
        self.assertFalse(g.confirm(.04))
        g.poll(.05)
        self.assertFalse(g.confirm(.30))
        g.poll(.31)
        self.assertTrue(g.confirm(.36))
        self.assertFalse(g.confirm(.37))
