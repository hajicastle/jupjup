import unittest
from types import SimpleNamespace
import numpy as np
from transit_clearance import transit_floor_for, connect_heading_first

class Floor:
    def __init__(self,boundary=None,obstacles=None,resolution=.05,footprint=None,margin=.15,axle_offset=(0,0)):
        self.boundary=boundary;self.obstacles=obstacles;self.resolution=resolution
        self.footprint=footprint;self.margin=margin;self.axle_offset=axle_offset;self.prepared=False
    def prepare_local_search(self):self.prepared=True

class Point(list):
    def __init__(self,p):super().__init__(p[:2]);self.yaw=p[2]

class Tests(unittest.TestCase):
    def test_margin_only_transit(self):
        f=Floor();d={'editor_snapshot':{'margin_m':.05,'navigation_margin_m':.10}}
        t=transit_floor_for(f,d)
        self.assertIsNot(t,f);self.assertAlmostEqual(t.margin,.05);self.assertAlmostEqual(f.margin,.15);self.assertTrue(t.prepared)
        self.assertIs(transit_floor_for(f,d,True),f)
    def test_missing_or_mismatched_margin_kept(self):
        f=Floor()
        for d in ({},{'editor_snapshot':{'margin_m':.0,'navigation_margin_m':.1}},{'editor_snapshot':{'margin_m':-.1,'navigation_margin_m':.25}}):
            self.assertIs(transit_floor_for(f,d),f)
    def test_heading_route_before_conservative_fallback(self):
        a=[0,0,0];b=[1,1,0];p=[.5,1,0]
        f=SimpleNamespace(segment=lambda *a:False,route=lambda *a,**k:[Point(a0),Point(p),Point(b)])
        a0=a
        fr=SimpleNamespace(checked=lambda *args:True)
        q,n=connect_heading_first(fr,f,a,b,fallback=lambda *args:self.fail('unexpected fallback'))
        self.assertEqual(q,[p,b]);self.assertEqual(n,1)
    def test_unchecked_path_never_accepted(self):
        a=[0,0,0];b=[1,1,0]
        f=SimpleNamespace(segment=lambda *a:False,route=lambda *a,**k:[Point([0,0,0]),Point(b)])
        fr=SimpleNamespace(checked=lambda *args:False)
        q,n=connect_heading_first(fr,f,a,b,fallback=lambda *args:([b],1))
        self.assertIsNone(q);self.assertEqual(n,2)
    def test_direct_skips_astar(self):
        f=SimpleNamespace(segment=lambda *a:True)
        q,n=connect_heading_first(None,f,[0,0,0],[1,0,0],fallback=lambda *args:self.fail('unexpected fallback'))
        self.assertEqual(q,[[1,0,0]]);self.assertEqual(n,0)

if __name__=='__main__':unittest.main()
