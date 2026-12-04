"""One RGB2 camera on Pi OS. No ROS. Marker frame: right/up/outward."""
import json, math, time
from pathlib import Path
import numpy as np
import cv2
from geometry import wrap

# Map: X=marker right, Y=into wall, Z=up. Right handed.
WORLD_FROM_MARKER=np.array([[1.,0.,0.],[0.,0.,-1.],[0.,1.,0.]])
def transform(R,t):
    T=np.eye(4);T[:3,:3]=R;T[:3,3]=t;return T

def invert(T):
    R=T[:3,:3];return transform(R.T,-R.T@T[:3,3])

def marker_points(size):
    h=size/2
    return np.array([[-h,h,0],[h,h,0],[h,-h,0],[-h,-h,0]],np.float64)

def axle_pose(rvec,tvec,c):
    C_M=transform(cv2.Rodrigues(rvec)[0],np.asarray(tvec).reshape(3))
    A_C=transform(np.array(c['axle_from_camera_rotation']),c['camera_position_axle_m'])
    W_A=transform(WORLD_FROM_MARKER,[0,0,0])@invert(C_M)@invert(A_C)
    return W_A

def estimate(corners,K,D,c):
    pix=np.asarray(corners,np.float64).reshape(4,2)
    if min(np.linalg.norm(np.roll(pix,-1,axis=0)-pix,axis=1))<c['min_marker_side_px']:return None,'marker too small'
    obj=marker_points(c['marker_size_m']); options=[]
    for method in (cv2.SOLVEPNP_IPPE_SQUARE,cv2.SOLVEPNP_ITERATIVE):
        try:r=cv2.solvePnPGeneric(obj,pix,K,D,flags=method)
        except cv2.error:continue
        if not r[0]:continue
        for rv,tv in zip(r[1],r[2]):
            R=cv2.Rodrigues(rv)[0]; t=tv.reshape(3)
            if not np.isfinite([*R.ravel(),*t]).all() or np.any((obj@R.T+t)[:,2]<=0) or (-R.T@t)[2]<=0:continue
            projected=cv2.projectPoints(obj,rv,tv,K,D)[0].reshape(4,2)
            err=float(np.sqrt(np.mean(np.sum((projected-pix)**2,axis=1))))
            T=axle_pose(rv,tv,c); tilt=math.degrees(math.acos(np.clip(T[2,2],-1,1)))
            z=T[2,3]; zref=c.get('expected_axle_z_relative_marker_m')
            if err>c['max_reprojection_px'] or tilt>c['max_tilt_deg'] or (zref is not None and abs(z-zref)>.03):continue
            pose=np.array([T[0,3],T[1,3],math.atan2(T[1,0],T[0,0])]); item=(err,pose,float(z),tilt)
            if not any(np.linalg.norm(pose[:2]-q[1][:2])<.001 and abs(wrap(pose[2]-q[1][2]))<math.radians(.2) for q in options):options.append(item)
    options.sort(key=lambda x:x[0])
    if not options:return None,'PnP rejected (tilt / reprojection / marker face)'
    a=options[0]
    if len(options)>1:
        b=options[1]
        if b[0]-a[0]<.2 and (np.linalg.norm(a[1][:2]-b[1][:2])>.025 or abs(wrap(a[1][2]-b[1][2]))>math.radians(3)):return None,'ambiguous planar pose'
    return a,'OK'

def config(path):
    c=json.loads(Path(path).read_text());R=np.asarray(c['axle_from_camera_rotation'],float); t=np.asarray(c['camera_position_axle_m'],float)
    if R.shape!=(3,3) or not np.allclose(R.T@R,np.eye(3),atol=1e-5) or not np.isclose(np.linalg.det(R),1) or t.shape!=(3,) or not np.isfinite(t).all():raise ValueError('Invalid camera extrinsics')
    if not 0<c['marker_size_m']<=1 or min(c['width'],c['height'],c['fps'])<=0:raise ValueError('Invalid camera config')
    return c

def intrinsics(c,path,allow_nominal=False):
    if Path(path).exists():
        d=json.loads(Path(path).read_text()); keys=('width','height','rotate_180','lens_position','device_id')
        if any(d.get(k)!=c.get(k) for k in keys):raise ValueError('Calibration does not match camera settings: '+str(keys))
        K=np.asarray(d['K'],float);D=np.asarray(d['D'],float)
        if K.shape!=(3,3) or not np.isfinite(K).all() or not np.isfinite(D).all() or min(K[0,0],K[1,1])<=0:raise ValueError('Invalid K/D')
        return K,D,'calibrated',d
    if not allow_nominal:raise RuntimeError('No measured intrinsics. Run calibrate.py or explicitly use --allow-nominal for preliminary testing.')
    f=c['width']/(2*math.tan(math.radians(c['horizontal_fov_deg'])/2));cx,cy=c['width']/2,c['height']/2
    if c['rotate_180']:cx,cy=c['width']-1-cx,c['height']-1-cy
    K=np.array([[f,0,cx],[0,f,cy],[0,0,1.]])
    return K,np.zeros(5),'nominal_unvalidated',{'K':K.tolist(),'D':[0]*5}

class Camera:
    def __init__(self,c):
        from picamera2 import Picamera2
        from libcamera import controls
        devices=Picamera2.global_camera_info(); matches=[d for d in devices if d['Id']==c['device_id']]
        if len(matches)!=1:raise RuntimeError(f'RGB2 device not found. Detected: {devices}. Set camera_config.json device_id.')
        self.c=c; self.cam=Picamera2(matches[0]['Num'])
        try:
            self.cam.configure(self.cam.create_video_configuration(main={'size':(c['width'],c['height']),'format':'RGB888'},controls={'FrameRate':c['fps']},buffer_count=4))
            if 'AfMode' not in self.cam.camera_controls:raise RuntimeError('Expected focus controls for Camera Module 3')
            self.cam.set_controls({'AfMode':controls.AfModeEnum.Manual,'LensPosition':c['lens_position']});self.cam.start();time.sleep(1.5)
        except BaseException:self.cam.close();raise
    def read(self):
        # flush=True requests an exposure after this call rather than a queued frame.
        r=self.cam.capture_request(flush=True)
        try:im=r.make_array('main').copy(); meta=r.get_metadata()
        finally:r.release()
        if self.c['rotate_180']:im=cv2.rotate(im,cv2.ROTATE_180)
        if im.shape[:2]!=(self.c['height'],self.c['width']):raise RuntimeError('unexpected image resolution')
        return im,meta
    def close(self):
        try:self.cam.stop()
        finally:self.cam.close()

class Tracker:
    def __init__(self,c,K,D):
        self.c,self.K,self.D=c,K,D
        if not hasattr(cv2,'aruco'):raise RuntimeError('OpenCV ArUco module missing (install OpenCV contrib)')
        ar=cv2.aruco; self.dictionary=ar.getPredefinedDictionary(getattr(ar,c['dictionary']))
        self.params=ar.DetectorParameters() if hasattr(ar,'DetectorParameters') else ar.DetectorParameters_create()
        self.params.cornerRefinementMethod=ar.CORNER_REFINE_SUBPIX
        self.detector=ar.ArucoDetector(self.dictionary,self.params) if hasattr(ar,'ArucoDetector') else None
    def track(self,im):
        g=cv2.cvtColor(im,cv2.COLOR_BGR2GRAY); ar=cv2.aruco
        corners,ids,_=self.detector.detectMarkers(g) if self.detector else ar.detectMarkers(g,self.dictionary,parameters=self.params)
        if ids is None:return None,im,'no marker',[]
        found=ids.ravel().tolist(); out=im.copy();ar.drawDetectedMarkers(out,corners,ids)
        if found.count(self.c['marker_id'])!=1:return None,out,'expected exactly one target ID',found
        pts=corners[found.index(self.c['marker_id'])].reshape(4,2)
        if np.any(pts<4) or np.any(pts[:,0]>im.shape[1]-5) or np.any(pts[:,1]>im.shape[0]-5):return None,out,'marker near image edge',found
        estimate_,reason=estimate(pts,self.K,self.D,self.c)
        if estimate_ is not None:
            e,p,z,tilt=estimate_;cv2.putText(out,f'x={p[0]:.3f} y={p[1]:.3f} yaw={math.degrees(p[2]):.1f} err={e:.2f}px',(10,30),cv2.FONT_HERSHEY_SIMPLEX,.6,(0,255,0),2)
        return estimate_,out,reason,found
