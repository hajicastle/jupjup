import unittest
import numpy as np
from offline_cover import Candidate,greedy_cover,tsp_order,plan,order_cost
from test_online_sweep import Floor,fr
from test_bcd_sweep import checked

quiet=lambda _:None
class Tests(unittest.TestCase):
    def test_greedy_cover_union(self):
        c=[Candidate((0,0,0),np.array([0,1,2])),Candidate((0,1,0),np.array([1,3])),Candidate((1,0,0),np.array([2,3]))]
        sel,g,union,covered=greedy_cover(c,np.ones((1,5),bool),progress=quiet)
        self.assertEqual(sum(g),4);self.assertEqual(len(sel),2);np.testing.assert_equal(covered,union);self.assertFalse(covered[0,4])
    def test_2opt_does_not_increase_directed_cost(self):
        rng=np.random.default_rng(4);c=[Candidate(tuple(p),np.array([i])) for i,p in enumerate(rng.random((20,3))*4)]
        nn,order,before,after=tsp_order(c,[0,0,0],list(range(20)),.09,.15,quiet)
        self.assertEqual(set(nn),set(order));self.assertLessEqual(after,before+1e-8);self.assertAlmostEqual(after,order_cost(c,[0,0,0],order,.09,.15))
    def test_plan_checked_and_reports_residual(self):
        m=np.ones((12,18),bool);m[4:8,7:11]=False;f=Floor(m)
        t=plan(fr,f,[0,0,0],[.05,.25,-.10,.10],step=.15,progress=quiet)
        self.assertTrue(checked(f,[0,0,0],t['route']));self.assertEqual(t['stats']['remaining_cells'],int((m&~t['observed']).sum()));self.assertGreater(len(t['selected']),0)
        self.assertEqual(set(t['order']),set(t['visited'])|set(t['failed']))
    def test_disconnected_safe_component(self):
        m=np.ones((8,16),bool);m[:,7:9]=False;f=Floor(m)
        t=plan(fr,f,[0,0,0],[0,.10,-.05,.05],step=.15,progress=quiet)
        self.assertFalse(t['safe_mask'][:,9:].any());self.assertEqual(t['stats']['outcome'],'partial')
    def test_no_candidate_false_complete(self):
        f=Floor(np.ones((4,4),bool));t=plan(fr,f,[0,0,0],[5,6,-.05,.05],progress=quiet)
        self.assertEqual(t['stats']['coverage_pct'],0);self.assertEqual(t['stats']['outcome'],'partial')
if __name__=='__main__':unittest.main()
