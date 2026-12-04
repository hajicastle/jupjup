import unittest, math, tempfile
import numpy as np, cv2
from camera import config,intrinsics,marker_points,transform,invert,WORLD_FROM_MARKER,estimate
from geometry import plans, integrate, relative, wrap, mean_pose
from robot import wheels
from pathlib import Path
import json
ROOT=Path(__file__).resolve().parent
class Tests(unittest.TestCase):
    def test_pnp_with_axle_offset(self):
        c=config(ROOT/'camera_config.json')
        with tempfile.TemporaryDirectory() as tmp:K,D,*_=intrinsics(c,Path(tmp)/'missing.json',True)
        for yaw in (math.pi/2,math.pi/2+.15,math.pi/2-.25):
            R=np.array([[math.cos(yaw),-math.sin(yaw),0],[math.sin(yaw),math.cos(yaw),0],[0,0,1.]])
            W_A=transform(R,[.04,-.65,-.0111]);W_M=transform(WORLD_FROM_MARKER,[0,0,0]);A_C=transform(np.asarray(c['axle_from_camera_rotation']),c['camera_position_axle_m']);C_M=invert(W_A@A_C)@W_M
            pix=cv2.projectPoints(marker_points(.15),cv2.Rodrigues(C_M[:3,:3])[0],C_M[:3,3],K,D)[0]
            result,reason=estimate(pix,K,D,c);self.assertIsNotNone(result,reason);np.testing.assert_allclose(result[1],[.04,-.65,yaw],atol=1e-6)
    def test_relative(self):np.testing.assert_allclose(relative([1,1,math.pi/2],[1,1.25,math.pi/2]),[.25,0,0],atol=1e-10)
    def test_square(self):
        for name in ('square_left','square_right','out_back'):
            p=np.zeros(3)
            for v,w,t in plans(.25,.04,.15)[name]:p=integrate(p,v,w,t)
            self.assertAlmostEqual(np.linalg.norm(p[:2]),0);self.assertAlmostEqual(wrap(p[2]),0)
    def test_full_turn_ambiguity(self):self.assertAlmostEqual(wrap(math.tau),0)
    def test_circular_mean(self):self.assertAlmostEqual(abs(mean_pose([[0,0,math.pi-.01],[0,0,-math.pi+.01]])[2]),math.pi)
    def test_signs(self):
        c=json.loads((ROOT/'robot_config.json').read_text());l,r=wheels(.04,0,c);self.assertLess(l,0);self.assertGreater(r,0);l,r=wheels(0,.15,c);self.assertGreater(l,0);self.assertGreater(r,0)
if __name__=='__main__':unittest.main()
