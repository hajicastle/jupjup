import unittest
import numpy as np
from types import SimpleNamespace
import axis_sweep
from test_bcd_sweep import Floor, FR, checked, grid_path

def components4(mask):
    seen=set(); groups=[]
    for p in map(tuple,np.argwhere(mask)):
        if p in seen:continue
        queue=[p]; seen.add(p)
        for y,x in queue:
            for q in ((y+1,x),(y-1,x),(y,x+1),(y,x-1)):
                if 0<=q[0]<mask.shape[0] and 0<=q[1]<mask.shape[1] and mask[q] and q not in seen:
                    seen.add(q);queue.append(q)
        groups.append(queue)
    return groups

fr=SimpleNamespace(**vars(FR),components4=components4)

class AxisTests(unittest.TestCase):
    def setUp(self):
        self.mask=np.ones((15,21),bool);self.mask[5:10,8:13]=False
    def test_no_bcd_split(self):
        masks=axis_sweep.component_masks(fr,self.mask)
        self.assertEqual(len(masks),1)
        np.testing.assert_array_equal(masks[0],self.mask)
    def test_forced_axes(self):
        for axis in ('x','y'):
            floor=Floor(self.mask);start=[0.,0.,0.]
            t=axis_sweep.plan(fr,floor,start,.2,axis=axis)
            self.assertEqual(t['result'].connected_components,1)
            self.assertEqual(t['result'].omitted_cells,0)
            self.assertTrue(checked(floor,start,t['result']))
            item,option=t['selected'][0]
            a=int(axis=='y')
            self.assertEqual(option['axis'],a)
            for strip in option['strips']:
                self.assertEqual(strip[0][a],strip[-1][a])
            self.assertLessEqual(item['attempted'],4)
    def test_auto_stops_after_first_feasible(self):
        t=axis_sweep.plan(fr,Floor(np.ones((10,15),bool)),[0.,0.,0.],.2)
        item,option=t['selected'][0]
        self.assertEqual(item['ranked_candidates'],8)
        self.assertEqual(item['attempted'],1)
    def test_disconnected(self):
        mask=np.ones((8,12),bool);mask[:,5:7]=False
        t=axis_sweep.plan(fr,Floor(mask),[0.,0.,0.],.15)
        self.assertEqual(t['result'].components,2)
        self.assertEqual(t['result'].connected_components,1)
        self.assertEqual(t['result'].omitted_cells,40)

if __name__=='__main__':unittest.main()
