import json
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch
from local_map import bundle, boundary, checked, resized, read_saved, write_saved
import remote_map
from test_remote_map import CONFIG


def geometry(source,path,cfg,req):
    w,h=req['width'],req['height']
    return dict(boundary=boundary(w,h),obstacles=cfg['obstacles'],resolution_m=cfg['resolution_m'],
                margin_m=.15,footprint_base_xy_m=[[-.2,-.2],[.2,-.2],[.2,.2],[-.2,.2]],
                axle_offset=[.03,0],view=[.35,.8,-.12,.12],overlap=.3)


class LocalTests(unittest.TestCase):
    def setUp(self):
        self.temp=tempfile.TemporaryDirectory();self.root=Path(self.temp.name);self.source=self.root/'source';(self.source/'config').mkdir(parents=True);self.runtime=self.root/'runtime';self.runtime.mkdir();self.path=self.source/'config/pi_patrol.local.yaml';self.path.write_text(CONFIG);self.local=self.root/'map.json';self.req=dict(source=str(self.source),runtime=str(self.runtime));self.snap=remote_map.run(dict(self.req,action='read'))
    def tearDown(self):self.temp.cleanup()
    def request(self,action,w=3,h=2.5,**kw):
        return remote_map.run(dict(self.req,action=action,width=w,height=h,sha256=self.snap['sha256'],**kw))
    def test_local_only_preserves_pi(self):
        with patch('remote_map.resolved_preview',side_effect=geometry):data=self.request('preview')
        s=data['editor_snapshot'];write_saved(bundle(data,s,host='test',pi_saved=False),self.local)
        self.assertEqual(self.path.read_text(),CONFIG);self.assertEqual(read_saved(self.local)['boundary'],boundary(3,2.5));self.assertFalse(read_saved(self.local)['pi_saved'])
    def test_both_match(self):
        with patch('remote_map.resolved_preview',side_effect=geometry):data=self.request('save',include_preview=True)
        preview=data.pop('preview');data.pop('backup');write_saved(bundle(preview,data,host='test',pi_saved=True),self.local)
        snap=remote_map.run(dict(self.req,action='read'));local=read_saved(self.local)
        self.assertEqual(local['editor_snapshot'],snap);self.assertEqual(local['boundary'],boundary(snap['map_width_m'],snap['map_height_m']));self.assertTrue(local['pi_saved'])
    def test_pi_only_no_geometry_dependency(self):
        with patch('remote_map.resolved_preview',side_effect=RuntimeError('not required')):data=self.request('save')
        self.assertIsNone(data['preview']);self.assertFalse(self.local.exists())
    def test_geometry_failure_before_pi_write(self):
        with patch('remote_map.resolved_preview',side_effect=RuntimeError('missing footprint')):
            with self.assertRaisesRegex(RuntimeError,'missing footprint'):self.request('save',include_preview=True)
        self.assertEqual(self.path.read_text(),CONFIG);self.assertEqual(len(list(self.path.parent.glob('*.map-backup-*'))),0)
    def test_noop_both_has_preview(self):
        with patch('remote_map.resolved_preview',side_effect=geometry):data=self.request('save',4.,2.,include_preview=True)
        self.assertIsNone(data['backup']);self.assertEqual(data['preview']['boundary'],boundary(4,2))
    def test_offline_resize(self):
        with patch('remote_map.resolved_preview',side_effect=geometry):data=self.request('preview',4,2)
        original=bundle(data,data['editor_snapshot'],host='test',pi_saved=True);draft=resized(original,5,3)
        self.assertFalse(draft['pi_saved']);self.assertEqual(draft['boundary'],boundary(5,3));self.assertEqual(draft['footprint_base_xy_m'],original['footprint_base_xy_m']);self.assertTrue(original['pi_saved']);self.assertEqual(self.path.read_text(),CONFIG)
    def test_invalid_local_map(self):
        self.local.write_text('[]');self.assertRaises(ValueError,read_saved,self.local)
        with patch('remote_map.resolved_preview',side_effect=geometry):data=self.request('preview')
        local=bundle(data,data['editor_snapshot'],host='test',pi_saved=False);local['boundary']=boundary(2,2)
        self.assertRaises(ValueError,write_saved,local,self.local)
    def test_offline_outside_obstacle(self):
        with patch('remote_map.resolved_preview',side_effect=geometry):data=self.request('preview')
        original=bundle(data,data['editor_snapshot'],host='test',pi_saved=False)
        original['obstacles'][0][0]=[-.4,-.4];original['editor_snapshot']['obstacles'][0][0]=[-.4,-.4]
        with self.assertRaisesRegex(ValueError,'Obstacle'):resized(original,.5,.5)

if __name__=='__main__':unittest.main()
