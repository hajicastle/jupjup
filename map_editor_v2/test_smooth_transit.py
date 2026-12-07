import math
import unittest
from types import SimpleNamespace
import numpy as np
from smooth_transit import connect_smooth, fillet, semicircle, shortcut, round_corners

class Floor:
    resolution=.05; envelope=.04
    def __init__(self,block=False):self.block=block
    def poses_safe(self,xy,yaw,extra=0.):
        xy=np.asarray(xy)
        return (np.linalg.norm(xy,axis=-1)>=.4+extra) if self.block else np.ones(xy.shape[:-1],bool)
    def segment(self,a,b):return bool(self.poses_safe(np.linspace(a[:2],b[:2],101),0).all())
fr=SimpleNamespace(checked=lambda f,a,pts:all(f.segment(p,q) for p,q in zip([a,*pts],pts)))
class Tests(unittest.TestCase):
    def test_semicircle_exact_spacing(self):
        a=[0,0,math.pi/2];b=[.168,0,-math.pi/2];p=semicircle(fr,Floor(),a,b,.01)
        self.assertEqual(p[-1],b);np.testing.assert_allclose(np.linalg.norm(np.asarray(p)[:,:2]-[.084,0],axis=1),.084,atol=1e-12)
        self.assertGreater(max(q[1] for q in p),.08)
    def test_fillet_tangent(self):
        p,r=fillet([0,0,0],[1,0,0],[1,1,math.pi/2],.2,.01)
        self.assertAlmostEqual(r,.2);np.testing.assert_allclose(p[0],[.8,0,0],atol=1e-12);np.testing.assert_allclose(p[-1],[1,.2,math.pi/2],atol=1e-12)
        np.testing.assert_allclose(np.linalg.norm(np.asarray(p)[:,:2]-[.8,.2],axis=1),.2,atol=1e-12)
    def test_blocked_u_turn_falls_back(self):
        a=[-.084,-.42,math.pi/2];b=[.084,-.42,-math.pi/2]
        self.assertIsNone(semicircle(fr,Floor(True),a,b,.01))
        raw=[[-.084,-.6,-math.pi/2],[.084,-.6,0],b]
        p,_,_,kind,_=connect_smooth(fr,Floor(True),a,b,raw_connect=lambda *args:(raw,1))
        self.assertNotEqual(kind,'u-turn');self.assertTrue(fr.checked(Floor(True),a,p))
    def test_round_detour(self):
        a=[-1,0,0];b=[1,0,0];raw=[[-1,.7,math.pi/2],[0,.7,0],[1,.7,0],b]
        p,_,_,kind,n=connect_smooth(fr,Floor(True),a,b,raw_connect=lambda *args:(raw,1))
        self.assertTrue(fr.checked(Floor(True),a,p));self.assertEqual(p[-1],b);self.assertEqual(kind,'fillet');self.assertGreater(n,0)
    def test_failed_route(self):
        p,*_=connect_smooth(fr,Floor(True),[-1,0,0],[1,0,0],raw_connect=lambda *args:(None,2));self.assertIsNone(p)
if __name__=='__main__':unittest.main()
