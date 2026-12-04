import io
import json
import struct
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch
from urllib.error import URLError, HTTPError
import camera_relay as relay
from camera_panel import read_frame, ssh_command

JPEG = b'\xff\xd8example\xff\xd9'

class CameraPreviewTests(unittest.TestCase):
    def test_round_trip(self):
        buf=io.BytesIO(); meta={'name':'rgb2','rotate_180':True,'sequence':7}
        relay.send_frame(buf,JPEG,meta); buf.seek(0)
        self.assertEqual(read_frame(buf),(meta,JPEG))
    def test_two_frames(self):
        buf=io.BytesIO()
        for seq in (1,2):relay.send_frame(buf,JPEG,{'sequence':seq})
        buf.seek(0)
        self.assertEqual(read_frame(buf)[0]['sequence'],1)
        self.assertEqual(read_frame(buf)[0]['sequence'],2)
        with self.assertRaises(EOFError):read_frame(buf)
    def test_invalid_length(self):
        buf=io.BytesIO(relay.HEADER.pack(relay.MAGIC,1,relay.MAX_JPEG+1))
        with self.assertRaises(ValueError):read_frame(buf)
    def test_truncated(self):
        buf=io.BytesIO(relay.HEADER.pack(relay.MAGIC,2,10)+b'{}xx')
        with self.assertRaises(EOFError):read_frame(buf)
    def test_host_and_camera_validation(self):
        self.assertIn('pi5@192.168.50.186',ssh_command('pi5@192.168.50.186','~/capstone2/source','rgb2'))
        for host in ('-evil','x y',''):
            with self.assertRaises(ValueError):ssh_command(host,'~','rgb2')
        with self.assertRaises(ValueError):ssh_command('pi','~','rgb3')
    def test_only_connection_refused_opens_direct(self):
        with patch.object(relay,'load_spec',return_value={}), patch.object(relay,'direct_stream') as direct, patch.object(relay,'fetch_server',side_effect=URLError(ConnectionRefusedError())):
            relay.run(None,'~','rgb2',None);direct.assert_called_once()
        with patch.object(relay,'load_spec',return_value={}), patch.object(relay,'direct_stream') as direct, patch.object(relay,'fetch_server',side_effect=HTTPError('url',503,'busy',{},None)):
            with self.assertRaises(RuntimeError):relay.run(None,'~','rgb2',None)
            direct.assert_not_called()
    def test_running_server_reused(self):
        with patch.object(relay,'load_spec',return_value={}), patch.object(relay,'direct_stream') as direct, patch.object(relay,'server_stream') as existing, patch.object(relay,'fetch_server',return_value=(JPEG,{})):
            relay.run(None,'~','rgb2',None);existing.assert_called_once();direct.assert_not_called()
    def test_config_prefers_patrol_mapping(self):
        import yaml
        with tempfile.TemporaryDirectory() as d:
            p=Path(d)/'config';p.mkdir()
            spec=dict(device_id='test',width=1280,height=720,fps=8,rotate_180=True)
            (p/'pi_patrol.local.yaml').write_text('camera_config: custom.yaml\n')
            (p/'custom.yaml').write_text(yaml.safe_dump({'cameras':{'rgb2':spec}}))
            self.assertEqual(relay.load_spec(d,'rgb2'),spec)

if __name__=='__main__':unittest.main()
