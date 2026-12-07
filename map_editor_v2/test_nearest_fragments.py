import math
import unittest
from unittest.mock import patch
from types import SimpleNamespace
import numpy as np
from fixed_y_sweep import plan, directed_run, ranked_entries, SPACING

class Floor:
    floor=np.ones((4,4),bool);resolution=.05;margin=.1
    def safe(self,p):return True
    def segment(self,a,b):return True

class Tests(unittest.TestCase):
    def run_plan(self, lattice, start, connect=None):
        with patch('fixed_y_sweep.lanes',return_value=lattice):
            return plan(SimpleNamespace(checked=lambda *args:True),Floor(),start,[.35,.8,-.12,.12],
                connect=connect or (lambda fr,f,a,b:([b],0)),visible=lambda *a:np.array([],int),
                metric=lambda *a:{},progress=lambda _:None,visit_policy="nearest")
    def test_near_endpoint_other_lane_before_same_lane_gap(self):
        p=[0,-.2,math.pi/2]
        pending={(0,1):[directed_run(0,.2,1,True)],(1,0):[directed_run(SPACING,-1,-.21,False)],(2,0):[directed_run(2*SPACING,-1,-.22,False)]}
        self.assertEqual(ranked_entries(p,pending,0)[0][1],(1,0))
    def test_circle_fragments_no_straight_across_gap_when_other_lane_available(self):
        lattice=[(i*SPACING,[(-1,-math.sqrt(.4**2-(i*SPACING)**2)),(math.sqrt(.4**2-(i*SPACING)**2),1)] if abs(i*SPACING)<.4 else [(-1,1)]) for i in range(-3,4)]
        r=self.run_plan(lattice,[-3*SPACING,-1,math.pi/2])
        self.assertEqual(len(r['scans']),sum(len(runs) for _,runs in lattice))
        self.assertEqual(r['stats']['same_lane_joins'],0)
        for a,b in r['scans']:
            self.assertEqual(a[0],b[0]);self.assertAlmostEqual(a[0]/SPACING,round(a[0]/SPACING))
        self.assertEqual(len({(a[0],min(a[1],b[1]),max(a[1],b[1])) for a,b in r['scans']}),len(r['scans']))
    def test_select_both_directions(self):
        r=self.run_plan([(0,[(-1,1)]),(SPACING,[(-1,1)])],[0,-1,math.pi/2])
        self.assertEqual(r['scans'][0][0][2],math.pi/2);self.assertEqual(r['scans'][1][0][2],-math.pi/2)
    def test_failed_nearest_tries_next_and_retries(self):
        lattice=[(0,[(-1,1)]),(SPACING,[(-1,1)]),(2*SPACING,[(-1,1)])]
        def connect(fr,f,a,b):
            if a[0]==0 and b[0]==SPACING:return None,1
            return [b],0
        r=self.run_plan(lattice,[0,-1,math.pi/2],connect)
        self.assertEqual(r['order'],[0,2,1]);self.assertGreater(r['stats']['failed_connector_attempts'],0)
    def test_same_lane_only_fallback(self):
        r=self.run_plan([(0,[(-1,-.3),(.3,1)])],[0,-1,math.pi/2]);self.assertEqual(len(r['scans']),2);self.assertEqual(r['stats']['same_lane_joins'],1)
    def test_unreachable_fragments_not_executed(self):
        r=self.run_plan([(0,[(-1,1)]),(SPACING,[(-1,1)])],[0,-1,math.pi/2],lambda *a:(None,1));self.assertFalse(r['scans']);self.assertEqual(len(r['skipped']),2)

if __name__=='__main__':unittest.main()
