"""Synthetic-grid unit tests; no imported private planner or robot hardware."""
import math
import unittest
from collections import deque
from types import SimpleNamespace
import numpy as np
import bcd_sweep as bcd


def grid_path(mask,start,goal):
    if not (mask[start] and mask[goal]):return None
    queue=deque([start]);parent={start:None}
    while queue:
        p=queue.popleft()
        if p==goal:
            path=[]
            while p is not None:path.append(p);p=parent[p]
            return path[::-1]
        for dy,dx in ((0,1),(1,0),(0,-1),(-1,0)):
            q=(p[0]+dy,p[1]+dx)
            if 0<=q[0]<mask.shape[0] and 0<=q[1]<mask.shape[1] and mask[q] and q not in parent:
                parent[q]=p;queue.append(q)
    return None


def corners(cells):
    if len(cells)<3:return cells
    return [cells[0],*[b for a,b,c in zip(cells,cells[1:],cells[2:]) if (b[0]-a[0],b[1]-a[1])!=(c[0]-b[0],c[1]-b[1])],cells[-1]]


def poses_for_points(points,start):
    result=[];p=np.array(start[:2])
    for xy in points:
        delta=xy-p
        if np.linalg.norm(delta)>1e-9:result.append([*xy,math.atan2(delta[1],delta[0])]);p=xy
    return result


def checked(floor,start,points):
    return all(floor.segment(a,b) for a,b in zip([start,*points],points))


FR=SimpleNamespace(grid_path=grid_path,corners=corners,poses_for_points=poses_for_points,checked=checked)


class Floor:
    def __init__(self,mask):
        self.local_turn_free=mask;self.free=mask;self.resolution=.05
        y,x=np.indices(mask.shape);self.xy=np.stack([x,y],axis=-1)*self.resolution
    def cell(self,p):return tuple(np.rint(np.asarray(p[:2])[::-1]/self.resolution).astype(int))
    def segment(self,a,b):
        for p in np.linspace(a[:2],b[:2],max(2,math.ceil(math.dist(a[:2],b[:2])/self.resolution*4)+1)):
            y,x=self.cell(p)
            if not(0<=y<self.free.shape[0] and 0<=x<self.free.shape[1] and self.free[y,x]):return False
        return True
    def route(self,a,b,budget_s=1.):
        cells=grid_path(self.free,self.cell(a),self.cell(b))
        if cells is None:return None
        class Point(list):
            def __init__(self,p):super().__init__(p[:2]);self.yaw=p[2]
        return [Point(a),*[Point(p) for p in poses_for_points([self.xy[c] for c in corners(cells)[1:]],a)],Point(b)]


class Tests(unittest.TestCase):
    def setUp(self):
        self.mask=np.ones((15,21),bool);self.mask[5:10,8:13]=False
    def test_rectangle(self):self.assertEqual(len(bcd.decompose(np.ones((10,10),bool))),1)
    def test_split_merge(self):
        masks=bcd.decompose(self.mask);self.assertEqual(len(masks),4);np.testing.assert_array_equal(np.sum(masks,axis=0),self.mask)
    def test_random_partition_connected(self):
        rng=np.random.default_rng(87)
        for _ in range(10):
            mask=rng.random((12,18))>.3;masks=bcd.decompose(mask);np.testing.assert_array_equal(np.sum(masks,axis=0),mask)
            for m in masks:
                cells=list(map(tuple,np.argwhere(m)))
                for p in cells:self.assertIsNotNone(grid_path(m,cells[0],p))
    def test_variants_axis_and_band(self):
        for m in bcd.decompose(self.mask):
            for axis in (0,1):
                for reverse in (False,True):
                    for sign in (-1,1):
                        strips=bcd.variant_strips(m,4,axis,reverse,sign)
                        for strip in strips:
                            a,b=strip[0],strip[-1];self.assertEqual(a[axis],b[axis]);self.assertTrue(m[a]);self.assertTrue(m[b])
                        _,coverage=bcd.strip_band_stats(m,strips,4,.05,axis);self.assertEqual(coverage,1.)
    def test_route_obstacle_and_axis_lock(self):
        floor=Floor(self.mask);start=[0.,0.,0.];t=bcd.plan(FR,floor,start,.2)
        self.assertEqual(t['result'].connected_components,4);self.assertEqual(t['result'].omitted_cells,0);self.assertTrue(t['result'].closed_loop);self.assertTrue(checked(floor,start,t['result']))
        for item,o in t['selected']:
            self.assertLessEqual(len(item['options']),8)
            for a,b in o['scans']:
                self.assertAlmostEqual(a[1-o['axis']],b[1-o['axis']]);self.assertAlmostEqual(math.sin(b[2]-o['axis']*math.pi/2),0.)
            self.assertEqual(o['band_coverage'],1.)
    def test_unreachable_is_reported(self):
        m=np.ones((8,12),bool);m[:,5:7]=False;floor=Floor(m);t=bcd.plan(FR,floor,[0.,0.,0.],.15)
        self.assertEqual(t['result'].connected_components,1);self.assertEqual(t['result'].omitted_cells,40)
    def test_rotation_including_travel_heading(self):
        m=bcd.metrics([0,0,0],[[0,1,0]],1,1);self.assertAlmostEqual(m['rotation_rad'],math.pi);self.assertAlmostEqual(m['estimated_s'],1+math.pi)
    def test_invalid_parameters(self):
        with self.assertRaises(ValueError):bcd.plan(FR,Floor(self.mask),[0,0,0],.2,v=0)

if __name__=='__main__':unittest.main()
