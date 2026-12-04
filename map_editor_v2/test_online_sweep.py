import math
import unittest
from types import SimpleNamespace
import numpy as np
from test_axis_sweep import fr as base_fr
from test_bcd_sweep import Floor as BaseFloor, checked, grid_path
from online_sweep import OnlineSweep, visible_cells

# Same API used by the imported legacy planner, with lightweight test geometry.
fr=SimpleNamespace(**vars(base_fr));fr.grid_path=lambda mask,a,b,deadline=None:grid_path(mask,a,b)
class Floor(BaseFloor):
    def __init__(self,mask):
        super().__init__(mask);self.floor=mask.copy();self.origin=np.array([-.025,-.025]);self.obstacles=[]
    def safe(self,p):return self.segment(p,p)

class Tests(unittest.TestCase):
    def make(self,axis='x',limit=10,mask=None):
        if mask is None:mask=np.ones((15,22),bool)
        return OnlineSweep(fr,Floor(mask),[0,0,0],[.05,.25,-.10,.10],.15,axis=axis,repair_limit=limit,repair_candidates=30)
    def test_not_preplanned(self):
        s=self.make();self.assertEqual(s.route,[]);self.assertEqual(s.astar_calls,0)
        before=s.observed.copy();s.step();np.testing.assert_equal(s.observed,before);self.assertEqual(s.axes,{0:0})
    def test_observe_only_on_motion(self):
        s=self.make();s.step();before=s.observed.copy();s.step();np.testing.assert_equal(s.observed,before)
        while s.queue:s.step()
        self.assertGreaterEqual(s.observed.sum(),before.sum());self.assertTrue(s.route)
    def test_axis_lock_and_safe(self):
        for axis in ('x','y'):
            s=self.make(axis);n=0
            while not s.done and n<1000:s.step();n+=1
            self.assertTrue(s.done);self.assertEqual(s.axes,{0:int(axis=='y')});self.assertTrue(checked(s.floor,s.start,s.route))
            for a,b,kind in s.segments:
                if kind=='scan':self.assertAlmostEqual(a[1-int(axis=='y')],b[1-int(axis=='y')])
            self.assertEqual(s.summary()['remaining_cells'],int((s.target & ~s.observed).sum()))
    def test_occlusion(self):
        f=Floor(np.ones((11,21),bool));f.obstacles=[np.array([[.30,.10],[.40,.10],[.40,.40],[.30,.40]])]
        ids=visible_cells(f,[0,1,-.1,.1],[0,.25,0],f.floor)
        self.assertNotIn(np.ravel_multi_index((5,16),f.floor.shape),ids)
        self.assertIn(np.ravel_multi_index((5,3),f.floor.shape),ids)
    def test_partial_not_unreachable(self):
        mask=np.ones((10,20),bool);mask[:,7:13]=False
        s=self.make(limit=0,mask=mask);n=0
        while not s.done and n<1000:s.step();n+=1
        self.assertTrue(s.done);self.assertEqual(s.outcome,'partial');self.assertGreater(s.summary()['remaining_cells'],0)
    def test_direct_connector_no_astar(self):
        s=self.make();self.assertIsNotNone(s._connect([.25,0,0]));self.assertEqual(s.astar_calls,0)
    def test_detour_astar_only_when_needed(self):
        mask=np.ones((15,22),bool);mask[3:12,8:13]=False
        s=self.make(mask=mask);s.pose=[.15,.35,0];p=s._connect([.85,.35,0]);self.assertIsNotNone(p);self.assertGreater(s.astar_calls,0);self.assertTrue(checked(s.floor,s.pose,p))
if __name__=='__main__':unittest.main()
