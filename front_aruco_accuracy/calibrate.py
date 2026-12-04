#!/usr/bin/env python3
"""Pi: capture chessboard images with the same RGB2 mode/fixed focus, fit K/D."""
import argparse,json
from pathlib import Path
import cv2,numpy as np
from camera import config,Camera
ROOT=Path(__file__).resolve().parent

def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--camera-config',default=str(ROOT/'camera_config.json'));p.add_argument('--cols',type=int,default=9);p.add_argument('--rows',type=int,default=6);p.add_argument('--square-mm',type=float,default=25.);p.add_argument('--views',type=int,default=18);p.add_argument('--output',default=str(ROOT/'intrinsics.json'));p.add_argument('--images',default=str(ROOT/'calibration_images'));a=p.parse_args()
    if min(a.cols,a.rows)<3 or a.views<12 or a.square_mm<=0:p.error('Use >=12 diverse views; cols/rows are INTERNAL corners')
    c=config(a.camera_config);shape=(a.cols,a.rows);folder=Path(a.images);folder.mkdir(parents=True,exist_ok=True)
    obj=np.zeros((a.cols*a.rows,3),np.float32);obj[:,:2]=np.mgrid[0:a.cols,0:a.rows].T.reshape(-1,2)*a.square_mm/1000
    objects=[];images=[];cam=Camera(c)
    try:
        while len(images)<a.views:
            ans=input(f'{len(images)}/{a.views}: reposition/tilt checkerboard across image; Enter=capture, q=quit: ').strip().lower()
            if ans=='q':return
            im,_=cam.read();g=cv2.cvtColor(im,cv2.COLOR_BGR2GRAY)
            ok,pts=cv2.findChessboardCornersSB(g,shape) if hasattr(cv2,'findChessboardCornersSB') else cv2.findChessboardCorners(g,shape)
            if not ok:print('Board not found');cv2.imwrite(str(folder/'last_failed.jpg'),im);continue
            pts=pts.astype(np.float32);pts=cv2.cornerSubPix(g,pts,(5,5),(-1,-1),(cv2.TERM_CRITERIA_EPS|cv2.TERM_CRITERIA_MAX_ITER,30,.01))
            if any(np.sqrt(np.mean((pts-q)**2))<12 for q in images):print('Too similar to earlier view; move/tilt board');continue
            images.append(pts);objects.append(obj.copy());cv2.imwrite(str(folder/f'view_{len(images):02}.jpg'),im);print('Accepted')
        rms,K,D,_,_=cv2.calibrateCamera(objects,images,(c['width'],c['height']),None,None)
        if not np.isfinite(rms) or rms>1.0:raise RuntimeError(f'Calibration RMS {rms:.3f}px too high; collect better views')
        d={k:c[k] for k in ('width','height','rotate_180','lens_position','device_id')};d.update(K=K.tolist(),D=D.ravel().tolist(),rms_px=float(rms),views=len(images),board_inner_corners=list(shape),square_mm=a.square_mm)
        Path(a.output).write_text(json.dumps(d,indent=2));print('Saved',a.output,'RMS',rms,'px')
    finally:cam.close()
if __name__=='__main__':main()
