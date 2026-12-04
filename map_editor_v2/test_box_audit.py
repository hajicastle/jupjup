import unittest
from remote_map import box_audit

class BoxAuditTests(unittest.TestCase):
    def config(self):
        return {'obstacles':[[[-.0925,-.1],[.0925,-.1],[.0925,.1],[-.0925,.1]]],
                'obstacle_heights_m':[.2], 'aruco':{'placement':'faces','box_size_xy_m':[.185,.2], 'marker_size_m':.15,'marker_left_border_m':.02,'marker_bottom_m':.01}}
    def test_match(self):
        result=box_audit(self.config());self.assertTrue(result['ok']);self.assertEqual(result['box_size'],[.185,.2]);self.assertAlmostEqual(result['markers'][0]['x'],.0925);self.assertAlmostEqual(result['markers'][0]['y'],-.005);self.assertAlmostEqual(result['markers'][1]['x'],.0025);self.assertAlmostEqual(result['markers'][1]['y'],-.1);self.assertAlmostEqual(result['markers'][0]['z'],.085)
    def test_wrong_box(self):
        cfg=self.config();cfg['aruco']['box_size_xy_m']=[.2,.2];self.assertFalse(box_audit(cfg)['ok'])
    def test_wrong_height(self):
        cfg=self.config();cfg['obstacle_heights_m']=[.14];self.assertFalse(box_audit(cfg)['ok'])
    def test_wrong_tag(self):
        cfg=self.config();cfg['aruco']['marker_size_m']=.14;self.assertFalse(box_audit(cfg)['ok'])
    def test_legacy(self):
        cfg=self.config();del cfg['aruco']['box_size_xy_m'];self.assertIsNone(box_audit(cfg)['ok'])
    def test_other_obstacle_first(self):
        cfg=self.config();cfg['obstacles'].insert(0,[[1,1],[1.1,1],[1.1,1.1],[1,1.1]]);cfg['obstacle_heights_m'].insert(0,.1);self.assertEqual(box_audit(cfg)['obstacle_index'],1)
if __name__=='__main__':unittest.main()
