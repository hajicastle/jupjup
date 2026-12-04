#!/usr/bin/env python3
"""Run on Pi OS (directly or via SSH). Capture fixed-marker start/end poses."""
import argparse, csv, json, math, queue, signal, subprocess, sys, threading, time
from datetime import datetime
from pathlib import Path
import cv2, numpy as np
from camera import Camera, Tracker, config, intrinsics
from geometry import integrate, mean_pose, relative, plans, wrap
ROOT=Path(__file__).resolve().parent

class Driver:
    def __init__(self,a,folder):
        self.p=subprocess.Popen([sys.executable,str(ROOT/'robot.py'),'--config',str(Path(a.robot_config).resolve())]+(['--allow-motion'] if a.enable_motion else []),stdin=subprocess.PIPE,stdout=subprocess.PIPE,text=True,bufsize=1)
        self.log=(folder/'robot_events.jsonl').open('w',buffering=1);self.events=queue.Queue();self.tele=None;self.config=None;self.error=None
        self.thread=threading.Thread(target=self.read,daemon=True);self.thread.start()
    def read(self):
        try:
            for line in self.p.stdout:
                m=json.loads(line);m['receive_monotonic']=time.monotonic();self.log.write(json.dumps(m)+'\n')
                if m['kind']=='telemetry':self.tele=m
                else:
                    if m['kind']=='ready':self.config=m['config']
                    if m['kind']=='error':self.error=m['message']
                    self.events.put(m)
        except Exception as e:self.error=str(e)
    def check(self):
        if self.error:raise RuntimeError(self.error)
        if self.p.poll() is not None:raise RuntimeError('Pico controller stopped')
    def send(self,op,**kw):
        self.check();self.p.stdin.write(json.dumps(dict(op=op,**kw))+'\n');self.p.stdin.flush()
    def ready(self):
        end=time.monotonic()+7
        while self.config is None:
            self.check()
            if time.monotonic()>end:raise RuntimeError('No healthy Pico telemetry')
            time.sleep(.03)
    def settle(self,duration):
        end=time.monotonic()+7;stable=None
        while time.monotonic()<end:
            self.check();t=self.tele;now=time.monotonic()
            if t and now-t['receive_monotonic']<.3 and t['mode']=='STOP' and max(map(abs,t['velocity']))<.08:
                if stable is None:stable=now
                if now-stable>=duration:return t
            else:stable=None
            time.sleep(.03)
        raise RuntimeError('Wheels did not settle')
    def move(self,ident,v,w,duration):
        # Camera capture never blocks the motion watchdog. Blind turns are intentional.
        self.send('ping');self.send('run',id=ident,v=v,w=w,duration=duration)
        deadline=time.monotonic()+duration+3;next_ping=0
        while time.monotonic()<deadline:
            self.check();now=time.monotonic()
            if now>=next_ping:self.send('ping');next_ping=now+.08
            try:m=self.events.get(timeout=.02)
            except queue.Empty:continue
            if m['kind']=='done' and m.get('id')==ident:return m['elapsed_s']
        raise RuntimeError('Motion segment timeout')
    def close(self):
        try:
            if self.p.poll() is None:
                try:self.send('stop');self.send('quit')
                except Exception:pass
                if self.p.stdin:self.p.stdin.close()
                try:self.p.wait(timeout=1.5)
                except subprocess.TimeoutExpired:
                    self.p.terminate()
                    try:self.p.wait(timeout=1)
                    except subprocess.TimeoutExpired:self.p.kill();self.p.wait()
        finally:self.thread.join(timeout=1);self.log.close()

FIELDS='test repeat status reason calibration start_x_m start_y_m start_yaw_deg end_x_m end_y_m end_yaw_deg cmd_x_m cmd_y_m cmd_yaw_deg timed_cmd_x_m timed_cmd_y_m timed_cmd_yaw_deg actual_x_m actual_y_m aruco_yaw_delta_wrapped_deg error_x_m error_y_m position_error_m heading_error_wrapped_deg encoder_left_m encoder_right_m encoder_yaw_deg start_spread_m end_spread_m start_spread_deg end_spread_deg start_reproj_px end_reproj_px start_height_m end_height_m'.split()

def snapshot(cam,tracker,a,folder,label,log):
    end=time.monotonic()+a.timeout; samples=[];last_reason=''; last_print=0
    while time.monotonic()<end:
        im,meta=cam.read();est,out,reason,ids=tracker.track(im);now=time.monotonic()
        if now-last_print>1:
            print(f'{label}: {reason}; IDs={ids}; samples={len(samples)}',flush=True);last_print=now
        if est is None:samples.clear();continue
        err,p,z,tilt=est
        log.write(json.dumps(dict(label=label,monotonic=now,pose=p.tolist(),height_m=z,tilt_deg=tilt,reprojection_px=err,lens_position=meta.get('LensPosition')))+'\n')
        samples.append((now,p,z,err)); samples=samples[-a.samples:]
        if len(samples)<a.samples or samples[-1][0]-samples[0][0]<.45:continue
        mean=mean_pose([s[1] for s in samples]);spread=max(np.linalg.norm(s[1][:2]-mean[:2]) for s in samples);ang=max(abs(wrap(s[1][2]-mean[2])) for s in samples)
        if spread>a.max_spread or ang>math.radians(a.max_angle_spread):last_reason='unstable pose';continue
        cv2.imwrite(str(folder/(label+'.jpg')),out)
        return mean,float(spread),math.degrees(ang),float(np.mean([s[3] for s in samples])),float(np.mean([s[2] for s in samples]))
    cv2.imwrite(str(folder/(label+'_failed.jpg')),out) if 'out' in locals() else None
    raise RuntimeError(f'{label}: no stable same-marker pose ({last_reason or reason}); no odom substitution')

def summarize(folder,rows):
    with (folder/'summary.csv').open('w',newline='') as f:
        w=csv.writer(f);w.writerow(['test','valid_n','failed_or_skipped_n','mean_x_error_cm','mean_y_error_cm','position_rmse_cm','heading_rmse_deg','position_error_sd_cm'])
        for name in sorted({r['test'] for r in rows}):
            group=[r for r in rows if r['test']==name];valid=[r for r in group if r['status']=='OK'];n=len(valid)
            if not n:w.writerow([name,0,len(group),'','','','','']);continue
            get=lambda k:np.asarray([r[k] for r in valid]);p=get('position_error_m');h=get('heading_error_wrapped_deg')
            w.writerow([name,n,len(group)-n,100*get('error_x_m').mean(),100*get('error_y_m').mean(),100*np.sqrt(np.mean(p*p)),np.sqrt(np.mean(h*h)),100*p.std(ddof=1) if n>1 else ''])

def run_test(a,cam,tr,driver,folder,log,name,rep,segments,kind):
    label=f'{name}_{rep}';driver.settle(a.settle)
    start,ss,sa,sr,sz=snapshot(cam,tr,a,folder,label+'_start',log)
    counts0=driver.settle(.3)['counts'];cmd=np.zeros(3);timed=np.zeros(3)
    print('Start pose:',start[:2],math.degrees(start[2]),flush=True)
    for i,(v,w,t) in enumerate(segments):
        print(f'  segment {i+1}: v={v:+.3f} m/s, w={w:+.3f} rad/s, t={t:.2f}s',flush=True)
        elapsed=driver.move(f'{label}:{i}',v,w,t);cmd=integrate(cmd,v,w,t);timed=integrate(timed,v,w,elapsed);driver.settle(a.settle)
    end,es,ea,er,ez=snapshot(cam,tr,a,folder,label+'_end',log);counts1=driver.settle(.3)['counts']
    actual=relative(start,end);err=actual[:2]-cmd[:2];c=driver.config;scale=2*math.pi*c['wheel_radius_m']/c['counts_per_wheel_rev'];dl=(counts1[0]-counts0[0])*c['left_forward_sign']*scale;dr=(counts1[1]-counts0[1])*c['right_forward_sign']*scale
    return dict(test=name,repeat=rep,status='OK',reason='',calibration=kind,start_x_m=start[0],start_y_m=start[1],start_yaw_deg=math.degrees(start[2]),end_x_m=end[0],end_y_m=end[1],end_yaw_deg=math.degrees(end[2]),cmd_x_m=cmd[0],cmd_y_m=cmd[1],cmd_yaw_deg=math.degrees(cmd[2]),timed_cmd_x_m=timed[0],timed_cmd_y_m=timed[1],timed_cmd_yaw_deg=math.degrees(timed[2]),actual_x_m=actual[0],actual_y_m=actual[1],aruco_yaw_delta_wrapped_deg=math.degrees(actual[2]),error_x_m=err[0],error_y_m=err[1],position_error_m=float(np.linalg.norm(err)),heading_error_wrapped_deg=math.degrees(wrap(actual[2]-cmd[2])),encoder_left_m=dl,encoder_right_m=dr,encoder_yaw_deg=math.degrees((dr-dl)/c['wheel_separation_m']),start_spread_m=ss,end_spread_m=es,start_spread_deg=sa,end_spread_deg=ea,start_reproj_px=sr,end_reproj_px=er,start_height_m=sz,end_height_m=ez)

def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--camera-config',default=str(ROOT/'camera_config.json'));p.add_argument('--robot-config',default=str(ROOT/'robot_config.json'));p.add_argument('--calibration',default=str(ROOT/'intrinsics.json'));p.add_argument('--allow-nominal',action='store_true');p.add_argument('--marker-id',type=int);p.add_argument('--dictionary');p.add_argument('--preview',action='store_true');p.add_argument('--enable-motion',action='store_true');p.add_argument('--tests',default='stationary');p.add_argument('--distance',type=float,default=.25);p.add_argument('--speed',type=float,default=.04);p.add_argument('--omega',type=float,default=.15);p.add_argument('--repeats',type=int,default=1);p.add_argument('--samples',type=int,default=10);p.add_argument('--settle',type=float,default=1.);p.add_argument('--timeout',type=float,default=20.);p.add_argument('--max-spread',type=float,default=.015);p.add_argument('--max-angle-spread',type=float,default=3.);p.add_argument('--output',default=str(ROOT/'results'));a=p.parse_args()
    nums=[a.distance,a.speed,a.omega,a.settle,a.timeout,a.max_spread,a.max_angle_spread]
    if not all(map(math.isfinite,nums)) or not (0<a.distance<=.5 and 0<a.speed<=.09 and 0<a.omega<=.15 and 1<=a.repeats<=100 and 5<=a.samples<=60 and .5<=a.settle<=5 and 1<=a.timeout<=60 and a.max_spread>0 and a.max_angle_spread>0):p.error('Invalid parameter or conservative speed limit')
    allplans=plans(a.distance,a.speed,a.omega);names=['stationary','forward','reverse','left360','right360','out_back','square_left','square_right'] if a.tests=='all' else a.tests.split(',')
    if any(n not in allplans for n in names):p.error('Tests: '+','.join(allplans))
    if not a.preview and any(n!='stationary' for n in names) and not a.enable_motion:p.error('Use --enable-motion only after confirming clear area and physical stop')
    if any(t>60 for n in names for _,_,t in allplans[n]):p.error('Segment longer than 60 s')
    c=config(a.camera_config)
    if a.marker_id is not None:c['marker_id']=a.marker_id
    if a.dictionary:c['dictionary']=a.dictionary
    K,D,kind,cal=intrinsics(c,a.calibration,a.allow_nominal);tr=Tracker(c,K,D)
    def stop(*_):raise KeyboardInterrupt
    signal.signal(signal.SIGHUP,stop);signal.signal(signal.SIGTERM,stop)
    folder=Path(a.output)/datetime.now().strftime('%Y%m%d_%H%M%S_%f');folder.mkdir(parents=True);print('Output:',folder, 'Calibration:',kind,flush=True)
    (folder/'settings.json').write_text(json.dumps(dict(args=vars(a),camera=c,calibration=cal,calibration_kind=kind),indent=2))
    cam=None;driver=None;rows=[]
    try:
        cam=Camera(c)
        if a.preview:
            with (folder/'aruco_samples.jsonl').open('w',buffering=1) as log:
                pose,*rest=snapshot(cam,tr,a,folder,'preview',log);print('Pose x,y (m), yaw (deg):',pose[:2],math.degrees(pose[2]),flush=True)
            return
        driver=Driver(a,folder);driver.ready();(folder/'robot_config_used.json').write_text(json.dumps(driver.config,indent=2));print('Pico ready (STOP).',flush=True)
        with (folder/'results.csv').open('w',newline='',buffering=1) as f,(folder/'aruco_samples.jsonl').open('w',buffering=1) as log:
            writer=csv.DictWriter(f,fieldnames=FIELDS);writer.writeheader()
            for name in names:
                for rep in range(1,a.repeats+1):
                    choice=input(f'\n{name} #{rep}: clear area + same fixed marker visible at start AND end. Enter=start, s=skip, q=quit: ').strip().lower()
                    if choice=='q':return
                    if choice=='s':row=dict(test=name,repeat=rep,status='SKIPPED',reason='operator skipped')
                    else:
                        try:row=run_test(a,cam,tr,driver,folder,log,name,rep,allplans[name],kind)
                        except BaseException as e:
                            row=dict(test=name,repeat=rep,status='ABORTED',reason=str(e) or 'operator stop',calibration=kind);writer.writerow(row);rows.append(row);raise
                    writer.writerow(row);rows.append(row)
                    if row['status']=='OK':print(f"Actual x/y: {100*row['actual_x_m']:+.2f}/{100*row['actual_y_m']:+.2f} cm | Position error {100*row['position_error_m']:.2f} cm | Heading error {row['heading_error_wrapped_deg']:+.2f} deg | encoder yaw {row['encoder_yaw_deg']:+.2f} deg",flush=True)
    except (KeyboardInterrupt,EOFError):print('Stopped by operator / terminal closed',flush=True)
    finally:
        try:
            if driver:driver.close()
        finally:
            if cam:cam.close()
            if not a.preview:summarize(folder,rows)
            print('Saved:',folder,flush=True)
if __name__=='__main__':main()
