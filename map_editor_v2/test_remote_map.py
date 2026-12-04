import hashlib
import tempfile
import unittest
from pathlib import Path
import fcntl
import yaml
from remote_map import run

CONFIG='''# real config\nmode: real\nmap_width_m: 4.0 # keep X comment\nmap_height_m: 2.0 # keep Y comment\nresolution_m: 0.02\nlocalization_initialization: aruco\naruco: {placement: faces, marker_size_m: 0.15}\nobstacles: [[[-0.1,-0.1],[0.1,-0.1],[0.1,0.1],[-0.1,0.1]]]\ncustom: {keep: true}\n'''
class Tests(unittest.TestCase):
    def setUp(self):
        self.tmp=tempfile.TemporaryDirectory();root=Path(self.tmp.name);self.source=root/'source';(self.source/'config').mkdir(parents=True);self.runtime=root/'runtime';self.runtime.mkdir();self.path=self.source/'config/pi_patrol.local.yaml';self.path.write_text(CONFIG);self.req={'source':str(self.source),'runtime':str(self.runtime)}
    def tearDown(self):self.tmp.cleanup()
    def save(self,w,h,sha=None):
        return run(dict(self.req,action='save',width=w,height=h,sha256=sha or hashlib.sha256(CONFIG.encode()).hexdigest()))
    def test_read(self):self.assertEqual(run(dict(self.req,action='read'))['map_width_m'],4)
    def test_write_preserves_comments_and_backup(self):
        result=self.save(3.5,2.5);self.assertEqual(Path(result['backup']).read_text(),CONFIG);self.assertEqual(self.path.read_text(),CONFIG.replace('4.0 #','3.5 #').replace('2.0 #','2.5 #'));self.assertEqual(yaml.safe_load(self.path.read_text())['custom'],{'keep':True})
    def test_lock(self):
        with (self.runtime/'patrol.lock').open('a') as f:
            fcntl.flock(f,fcntl.LOCK_EX|fcntl.LOCK_NB)
            with self.assertRaisesRegex(ValueError,'running'):self.save(3,2)
        self.assertEqual(self.path.read_text(),CONFIG)
    def test_stale(self):
        self.path.write_text(CONFIG+'# changed\n')
        with self.assertRaisesRegex(ValueError,'changed'):self.save(3,2)
    def test_obstacle(self):
        self.path.write_text(CONFIG.replace('[-0.1,-0.1]','[-1.1,-0.1]'));sha=hashlib.sha256(self.path.read_bytes()).hexdigest()
        with self.assertRaisesRegex(ValueError,'Obstacle'):self.save(2,2,sha)
    def test_invalid(self):
        with self.assertRaises(ValueError):self.save(float('nan'),2)
    def test_configured_pose(self):
        self.path.write_text(CONFIG.replace('localization_initialization: aruco','localization_initialization: configured_pose\ninitial_pose_map: [1.5,0,0]'));sha=hashlib.sha256(self.path.read_bytes()).hexdigest()
        with self.assertRaisesRegex(ValueError,'initial pose'):self.save(2,2,sha)
if __name__=='__main__':unittest.main()
