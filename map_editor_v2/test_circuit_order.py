import math
import unittest
from unittest.mock import patch
from types import SimpleNamespace
import numpy as np
from fixed_y_sweep import plan,SPACING
from test_nearest_fragments import Floor
from circuit_order import entry_candidates,make_runs
from smooth_transit import connect_smooth


def circle_lattice():
    return [(i*SPACING,[(-1.25,-math.sqrt(.9**2-(i*SPACING)**2)),
                        (math.sqrt(.9**2-(i*SPACING)**2),1.25)] if abs(i*SPACING)<.9
             else [(-1.25,1.25)]) for i in range(-7,8)]


class Tests(unittest.TestCase):
    def run_plan(self,lattice=None,start=None,connect=None):
        lattice=circle_lattice() if lattice is None else lattice
        start=[-.67,-.67,0] if start is None else start
        with patch('fixed_y_sweep.lanes',return_value=lattice):
            return plan(SimpleNamespace(checked=lambda *a:True),Floor(),start,[.35,.8,-.12,.12],
                        connect=connect or (lambda fr,f,a,b:([b],0)),visible=lambda *a:np.array([],int),
                        metric=lambda *a:{},progress=lambda _:None)
    def test_entry_projection_and_return(self):
        start=[-.67,-.67,0];r=self.run_plan(start=start)
        self.assertAlmostEqual(r['scans'][0][0][0],-4*SPACING)
        self.assertEqual(r['scans'][0][0][1],start[1])
        self.assertEqual(r['scans'][-1][1][1],start[1]);self.assertEqual(r['route'][-1],start)
        self.assertTrue(r['stats']['returned_to_start'])
    def test_phases_and_extreme_headings(self):
        r=self.run_plan();ph=r['phases'];scans=r['scans']
        self.assertEqual(list(dict.fromkeys(ph)),['entry-right','right-turn','opposite-left','left-turn','return-right'])
        for phase,sign in [('entry-right',1),('opposite-left',-1),('return-right',1)]:
            xs=[a[0] for p,(a,b) in zip(ph,scans) if p==phase]
            self.assertTrue(all(sign*d>=-1e-10 for d in np.diff(xs)))
        right=scans[ph.index('right-turn')];left=scans[ph.index('left-turn')]
        self.assertEqual(right[0][0],7*SPACING);self.assertGreater(right[1][1],right[0][1]);self.assertEqual(left[0][0],-7*SPACING);self.assertLess(left[1][1],left[0][1])
        outbound=[a[2] for p,(a,b) in zip(ph,scans) if p in ('entry-right','right-turn')]
        self.assertTrue(all(a*b<0 for a,b in zip(outbound,outbound[1:])))
    def test_partition_no_duplicate_no_loss(self):
        lattice=circle_lattice();r=self.run_plan(lattice)
        for x,rs in lattice:
            pieces=sorted((min(a[1],b[1]),max(a[1],b[1])) for a,b in r['scans'] if a[0]==x)
            self.assertAlmostEqual(sum(b-a for a,b in pieces),sum(b-a for a,b in rs))
            self.assertTrue(all(b<=c+1e-9 for (a,b),(c,d) in zip(pieces,pieces[1:])))
            self.assertTrue(all(any(lo-1e-9<=a<=b<=hi+1e-9 for lo,hi in rs) for a,b in pieces))
    def test_mid_lane_entry_and_complement(self):
        r=self.run_plan();i=next(i for i,(p,(a,b)) in enumerate(zip(r['phases'],r['scans'])) if p=='entry-right' and a[0]==6*SPACING)
        a,b=r['scans'][i];self.assertAlmostEqual(a[1],r['scans'][i-1][1][1]);self.assertAlmostEqual(b[1],-1.25)
        upper=next((c,d) for p,(c,d) in zip(r['phases'],r['scans']) if p=='opposite-left' and c[0]==a[0])
        self.assertAlmostEqual(min(upper[0][1],upper[1][1]),a[1]);self.assertAlmostEqual(max(upper[0][1],upper[1][1]),1.25)
    def test_upper_start_reflects(self):
        r=self.run_plan(start=[-.67,.67,0]);a,b=r['scans'][r['phases'].index('right-turn')]
        self.assertLess(b[1],a[1]);self.assertTrue(r['stats']['returned_to_start'])
    def test_unsafe_return_not_claimed(self):
        start=[-.67,-.67,0]
        def conn(fr,f,a,b):return (None,1) if b==start else ([b],0)
        r=self.run_plan(start=start,connect=conn);self.assertFalse(r['stats']['returned_to_start']);self.assertIsNone(r['return_join'])
    def test_long_uturn_disabled(self):
        class F:
            resolution=.05;envelope=.04
            def segment(self,a,b):return True
            def poses_safe(self,xy,yaw,extra=0):return np.ones(len(xy),bool)
        fr=SimpleNamespace(checked=lambda *a:True)
        a=[0,0,math.pi/2];b=[1,0,-math.pi/2]
        pts,_,_,kind,_=connect_smooth(fr,F(),a,b,raw_connect=lambda *a:([b],0),max_uturn_span=2*SPACING)
        self.assertNotEqual(kind,'u-turn');self.assertEqual(pts[-1],b)
    def test_no_safe_entry(self):
        r=self.run_plan(connect=lambda *a:(None,1));self.assertFalse(r['scans']);self.assertEqual(len(r['skipped']),26)

if __name__=='__main__':unittest.main()
