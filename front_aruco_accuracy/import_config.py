#!/usr/bin/env python3
"""Optional one-time import of local Pi deployment settings, without importing ROS."""
import argparse,json,math
from pathlib import Path
import numpy as np,yaml
ROOT=Path(__file__).resolve().parent

def rot(q):
    w,x,y,z=np.asarray(q,float)/np.linalg.norm(q)
    return np.array([[1-2*(y*y+z*z),2*(x*y-z*w),2*(x*z+y*w)],[2*(x*y+z*w),1-2*(x*x+z*z),2*(y*z-x*w)],[2*(x*z-y*w),2*(y*z+x*w),1-2*(x*x+y*y)]])
def read(path):return yaml.safe_load(path.read_text())
def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--repo',type=Path,default=Path.home()/'capstone2/source');p.add_argument('--port');p.add_argument('--write',action='store_true');a=p.parse_args()
    root=a.repo/'config';pat=read(root/'pi_patrol.local.yaml');profile=read(root/pat['robot_profile']);cam=read(root/pat['camera_config'])['cameras']['rgb2'];d=profile['drive'];r=json.loads((ROOT/'robot_config.json').read_text());c=json.loads((ROOT/'camera_config.json').read_text())
    r.update(wheel_radius_m=d['radius_m'],wheel_separation_m=d['separation_m'],left_forward_sign=d['left_sign'],right_forward_sign=d['right_sign'],counts_per_wheel_rev=pat.get('counts_per_wheel_rev',r['counts_per_wheel_rev']),max_v_mps=min(.09,pat['max_linear_mps']),max_w_rps=min(.15,pat['max_angular_rps']))
    if a.port:r['port']=a.port
    c.update({k:cam[k] for k in ('device_id','width','height','fps')});c['rotate_180']=cam.get('rotate_180',False);c['horizontal_fov_deg']={'standard':66.,'wide':102.}[cam.get('variant','standard')]
    # Match embedded MJCFFrames: base->base_cad->RGB2 mount->optical.
    poses=profile['kinematics']['body_poses'];base=poses['base_cad'];mount=poses['sensor_position_point_2'];rgb=profile['cameras']['rgb2'];Rb=rot(base['quat_wxyz']);Rm=rot(rgb.get('mount_quat_wxyz',mount['quat_wxyz']));theta=math.pi-math.radians(rgb.get('pitch_down_deg',0.));Rx=np.array([[1,0,0],[0,math.cos(theta),-math.sin(theta)],[0,math.sin(theta),math.cos(theta)]])
    # Axle midpoint at base-link height: z origin arbitrary for planar displacement.
    centres=[np.asarray(base['position_m'])+Rb@np.asarray(poses[n]['position_m']) for n in ('cut_extrude5','cut_extrude5_2')];axle=np.mean(centres,axis=0);axle[2]=0
    c['axle_from_camera_rotation']=(Rb@Rm@Rx).tolist();c['camera_position_axle_m']=(np.asarray(base['position_m'])+Rb@np.asarray(rgb.get('mount_position_m',mount['position_m']))-axle).tolist()
    # User's physical marker is 150 mm; retain size, ID editable. Dictionary from actual deployment.
    c['dictionary']=pat.get('aruco',{}).get('dictionary',c['dictionary'])
    for name,value in [('robot_config.json',r),('camera_config.json',c)]:
        print(name,json.dumps(value,indent=2))
        if a.write:
            dest=ROOT/name;bak=ROOT/(name+'.before_import')
            if not bak.exists():bak.write_bytes(dest.read_bytes())
            dest.write_text(json.dumps(value,indent=2)+'\n')
    if not a.write:print('Preview only. Add --write after verifying values.')
if __name__=='__main__':main()
