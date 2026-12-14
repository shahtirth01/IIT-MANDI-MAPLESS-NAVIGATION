import unittest
from readiness import Monitor


class Confirmation(unittest.TestCase):
    def test_interruptions(self):
        m = Monitor()
        for failure in ['scan quality','hold_unknown','proximity','stale_or_skew','frames']:
            for expected in ['confirming','confirming','ready_preview']:
                self.assertEqual(m.record('straight'),expected)
            self.assertEqual(m.record(failure),failure)
            self.assertEqual(m.streak,0)
