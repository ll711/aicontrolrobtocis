"""Regression checks for false settling and sign/corner oscillation counting."""
import sys
from pathlib import Path
import unittest
import numpy as np
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/"tools"))
from tree2_dynamics_metrics import settling,crossing_counts

class MetricChecks(unittest.TestCase):
    def test_first_entry_is_not_settling(self):
        t=np.arange(0,3.01,.05);e=np.full(len(t),4.);e[(t>=.2)&(t<=.9)]=1.
        m=settling(t,e)
        self.assertAlmostEqual(m["first_entry_s"],.2)
        self.assertAlmostEqual(m["dwell_start_s"],.2)
        self.assertIsNone(m["sustained_to_window_end_s"])
        self.assertEqual(m["status"],"not_settled")
    def test_last_sustained_entry(self):
        t=np.arange(0,3.01,.05);e=np.where(t<1,4.,1.)
        m=settling(t,e)
        self.assertAlmostEqual(m["sustained_to_window_end_s"],1.)
        self.assertAlmostEqual(m["dwell_confirmed_s"],1.5)
    def test_truncated_window_is_censored(self):
        m=settling(np.arange(0,1,.05),np.zeros(20))
        self.assertEqual(m["status"],"insufficient_observation")
        self.assertFalse(m["entire_window_stable"])
    def test_s_turn_is_not_path_crossing(self):
        self.assertEqual(crossing_counts([2,1,-1,-2],[0,0,1,1],["FORWARD"]*4),0)
    def test_hysteresis_and_zero(self):
        self.assertEqual(crossing_counts([2,.1,-.1,-2,0,2],[0]*6,["FORWARD"]*6),2)

if __name__=="__main__":unittest.main()
