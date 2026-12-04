import math
import unittest
from types import SimpleNamespace
import numpy as np
from fixed_y_sweep import lanes, plan, SPACING

class Floor:
    def __init__(self,res):
        self.resolution=res;self.origin=np.array([-1.,-1.]);self.boundary=np.array([[-1,-1],[1,-1],[1,1],[-1,1]])
        y,x=np.indices((math.ceil(2/res),)*2);self.xy=self.origin+np.stack([x+.5,y+.5],axis=-1)*res
        self.floor=np.ones(x.shape,bool);self.local_turn_free=np.ones_like(self.floor);self.free=self.local_turn_free
        self.local_turn_free[:2]=False;self.local_turn_free[-2:]=False
        self.local_turn_free[:, :2]=False;self.local_turn_free[:, -2:]=False
        self.local_turn_free[(abs(self.xy[...,0])<.2)&(abs(self.xy[...,1])<.3)]=False
    def poses_safe(self,xy,yaw):return np.ones(len(xy),bool)
    def safe(self,p):return True
    def segment(self,a,b):return True

class Tests(unittest.TestCase):
    def test_exact_pitch_independent_of_pixel_resolution(self):
        for res in (.02,.05,.07):
            xs=[x for x,_ in lanes(Floor(res))]
            np.testing.assert_allclose(np.diff(xs), SPACING,atol=1e-12,rtol=0)
            self.assertIn(0.,xs)
    def test_obstacle_splits_same_line_without_extra_x(self):
        lines=lanes(Floor(.05));centre=next(r for x,r in lines if x==0.)
        self.assertEqual(len(centre),2)
        self.assertLess(centre[0][1],centre[1][0])
    def test_plan_no_repair_even_with_unobserved(self):
        f=Floor(.05);start=[-.7,-.7,0.]
        r=plan(SimpleNamespace(checked=lambda f,a,p:True),f,start,[.35,.8,-.12,.12],progress=lambda _:None,connect=lambda fr,f,a,b:([b],0),visible=lambda *a:np.array([],int),metric=lambda *a:{'distance_m':0.,'rotation_rad':0.,'estimated_s':0.})
        self.assertGreater(len(r['scans']),0);self.assertEqual(r['stats']['coverage_pct'],0.)
        for a,b in r['scans']:
            self.assertEqual(a[0],b[0]);self.assertAlmostEqual(a[0]/SPACING,round(a[0]/SPACING));self.assertAlmostEqual(abs(a[2]),math.pi/2)
    def test_rejected_scan_not_repaired(self):
        f=Floor(.05);f.segment=lambda a,b:False
        r=plan(SimpleNamespace(checked=lambda f,a,p:True),f,[0,0,0],[.35,.8,-.12,.12],progress=lambda _:None,connect=lambda *a: self.fail('unsafe scan connected'),visible=lambda *a:np.array([],int),metric=lambda *a:{})
        self.assertEqual(r['scans'],[]);self.assertGreater(len(r['skipped']),0)

if __name__=='__main__':unittest.main()
