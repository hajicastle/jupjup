"""Read, audit, preview or safely update the real map. Invoked via SSH."""
import hashlib
import json
import math
import os
from pathlib import Path
import shutil
import stat
import sys
import tempfile
import time
import fcntl
import yaml

KEYS = ('map_width_m', 'map_height_m')

def read_config(path):
    raw = path.read_bytes()
    text = raw.decode('utf-8')
    cfg = yaml.safe_load(text)
    if not isinstance(cfg, dict) or cfg.get('mode', cfg.get('runtime_mode')) != 'real':
        raise ValueError('Expected a real patrol configuration.')
    for k in KEYS:
        if type(cfg.get(k)) not in (int, float) or not math.isfinite(cfg[k]) or cfg[k] <= 0:
            raise ValueError(f'{k} must already be a positive finite scalar in this YAML.')
    return raw, text, cfg

def box_audit(cfg):
    """Match the axis-aligned, origin-centred box to the actual obstacle polygon.
    Do not infer physical dimensions or silently move a marker.
    """
    a=cfg.get('aruco') or {}
    if a.get('placement','floor') != 'faces':
        return dict(ok=None, message='Not a face-mounted ArUco map.', markers=[])
    try:
        sizes=a.get('box_size_xy_m')
        if sizes is None:
            return dict(ok=None,message='Legacy cube layout: no explicit box_size_xy_m; manual verification required.',markers=[])
        x,y=map(float,sizes); tag=float(a['marker_size_m']); left=float(a.get('marker_left_border_m',.02)); bottom=float(a.get('marker_bottom_m',.01)); standoff=float(a.get('marker_face_standoff_m',0))
        if not all(math.isfinite(v) for v in (x,y,tag,left,bottom,standoff)) or min(x,y,tag)<=0 or min(left,bottom,standoff)<0:
            raise ValueError('Invalid box or marker dimensions.')
        expected=[(-x/2,-y/2),(x/2,-y/2),(x/2,y/2),(-x/2,y/2)]
        candidates=[]
        for i,poly in enumerate(cfg.get('obstacles',[])):
            points=[tuple(map(float,p)) for p in poly]
            if len(points)==5 and points[0]==points[-1]:points=points[:-1]
            if len(points)==4 and all(any(math.dist(q,r)<=1e-6 for r in points) for q in expected):candidates.append(i)
        heights=cfg.get('obstacle_heights_m') or []
        height=float(heights[candidates[0]]) if len(candidates)==1 and len(heights)>candidates[0] else None
        markers=[]
        for ident,nx,ny in ((1,1,0),(2,0,-1),(3,-1,0),(4,0,1)):
            depth=x if nx else y; width=y if nx else x; shift=left+tag/2-width/2
            markers.append(dict(id=ident,x=nx*(depth/2+standoff)-ny*shift,y=ny*(depth/2+standoff)+nx*shift,z=bottom+tag/2,nx=nx,ny=ny))
        problems=[]
        if len(candidates)!=1:problems.append('Expected exactly one matching centred rectangular obstacle; found '+str(len(candidates)))
        if left+tag>min(x,y)+1e-9:problems.append('Marker exceeds face width')
        if height is None or not math.isfinite(height) or height<=0:problems.append('Matching obstacle height missing/invalid')
        elif bottom+tag>height+1e-9:problems.append('Marker exceeds obstacle height')
        if abs(tag-.15)>1e-6:problems.append('Configured marker is not 15 cm')
        return dict(ok=not problems,message='Geometry consistent (YAML only)' if not problems else '; '.join(problems),
                    box_size=[x,y],height=height,tag=tag,left=left,bottom=bottom,standoff=standoff,markers=markers,obstacle_index=candidates[0] if len(candidates)==1 else None)
    except (ValueError,TypeError,KeyError,IndexError) as exc:
        return dict(ok=False,message=str(exc),markers=[])


def resolved_preview(source,path,cfg,req):
    # Resolve the real robot's calibrated footprint and camera view using its
    # existing ROS-independent functions. No camera/serial/ROS is opened.
    sys.path[:0]=[str(source/'ros2_ws/src/robot_autonomy'),str(source/'ros2_ws/src/robot_bringup')]
    from robot_autonomy.patrol_config import load_patrol,load_patrol_calibration,coverage_view
    w,h=req['width'],req['height'];validate(cfg,w,h)
    settings=load_patrol(path)
    settings['boundary']=[[-w/2,-h/2],[w/2,-h/2],[w/2,h/2],[-w/2,h/2]]
    settings['map_width_m']=w;settings['map_height_m']=h
    calibration=load_patrol_calibration(settings)
    footprint=calibration.get('footprint_base_xy_m')
    if footprint is None:raise ValueError('Legacy viewer requires a polygon footprint; real calibration lacks one.')
    import subprocess
    revision=subprocess.run(['git','-C',str(source),'rev-parse','HEAD'],capture_output=True,text=True,check=False).stdout.strip()
    return dict(boundary=settings['boundary'],obstacles=settings.get('obstacles',[]),resolution_m=settings.get('resolution_m',.02),
        margin_m=settings.get('margin_m',.05)+settings.get('navigation_margin_m',0.),
        footprint_base_xy_m=footprint,axle_offset=settings.get('drive_axle_offset_xy_m',[0.,0.]),
        view=list(coverage_view(settings,calibration)),overlap=settings.get('coverage_overlap',.3),
        start=None,start_source='safe_example_or_user_supplied',map_source=str(path),source_commit=revision,
        planner=settings.get('coverage_algorithm','boustrophedon_local_repair'),preview_only=True,
        margin_source='hard + configured navigation reserve; not adaptive clearance',box_audit=box_audit(cfg))


def snapshot(raw, cfg):
    return {**{k: cfg[k] for k in KEYS}, 'sha256': hashlib.sha256(raw).hexdigest(),
            'obstacles': cfg.get('obstacles', []), 'obstacle_heights_m': cfg.get('obstacle_heights_m', []), 'resolution_m': cfg.get('resolution_m', .02),
            'initial_pose_map': cfg.get('initial_pose_map'),
            'localization_initialization': cfg.get('localization_initialization'),
            'margin_m': cfg.get('margin_m', .05), 'navigation_margin_m': cfg.get('navigation_margin_m',0.), 'collection_margin_m': cfg.get('collection_margin_m',0.),
            'box_audit': box_audit(cfg), 'coverage_algorithm': cfg.get('coverage_algorithm','boustrophedon_local_repair'),
            'planning_resolution_m': cfg.get('planning_resolution_m'),
            'aruco': cfg.get('aruco') or {}}

def validate(cfg, w, h):
    if not all(type(v) in (float,int) and math.isfinite(v) and .5 <= v <= 30 for v in (w,h)):
        raise ValueError('Map dimensions must be between 0.5 and 30 m.')
    res = cfg.get('resolution_m', .02)
    if not isinstance(res,(int,float)) or not math.isfinite(res) or res <= 0:
        raise ValueError('Invalid resolution_m.')
    if math.ceil(w/res)*math.ceil(h/res) > 500000:
        raise ValueError('More than 500,000 grid cells; use a smaller map. This is an editor limit.')
    def within(p):
        return len(p)>=2 and all(math.isfinite(float(a)) for a in p[:2]) and abs(p[0]) < w/2 and abs(p[1]) < h/2
    for i, poly in enumerate(cfg.get('obstacles', []), 1):
        if len(poly)<3 or not all(within(p) for p in poly):
            raise ValueError(f'Obstacle {i} touches or exceeds the new boundary. Obstacles are not scaled.')
    if cfg.get('localization_initialization') != 'aruco' and not within(cfg.get('initial_pose_map') or []):
        raise ValueError('Configured initial pose is outside the new boundary.')
    aruco=cfg.get('aruco') or {}
    if aruco.get('placement','floor') == 'floor':
        if not all(within(p) for p in aruco.get('floor_positions_m', [[1,0],[-1,0],[0,-1],[0,1]])):
            raise ValueError('A floor ArUco marker is outside the new boundary.')

def replace_dimensions(text, cfg, w, h):
    # Use YAML node offsets rather than re-dumping: preserve all comments and other settings.
    root=yaml.compose(text, Loader=yaml.SafeLoader)
    if not isinstance(root,yaml.MappingNode): raise ValueError('Expected a YAML mapping.')
    edits=[]
    for key,val in zip(KEYS,(w,h)):
        matches=[v for k,v in root.value if isinstance(k,yaml.ScalarNode) and k.value==key]
        if len(matches)!=1 or not isinstance(matches[0],yaml.ScalarNode):
            raise ValueError(f'Expected exactly one scalar {key}.')
        n=matches[0]; a,b=n.start_mark.index,n.end_mark.index
        # Refuse aliases, tags, anchors, and block scalars rather than guessing.
        try: old=float(text[a:b])
        except ValueError: raise ValueError(f'{key} is not a plain numeric scalar.')
        if old != cfg[key] or n.start_mark.line != n.end_mark.line:
            raise ValueError(f'Unsupported YAML representation of {key}.')
        edits.append((a,b,str(float(val))))
    if edits[0][:2]==edits[1][:2]: raise ValueError('Aliased dimensions are not supported.')
    for a,b,v in sorted(edits,reverse=True): text=text[:a]+v+text[b:]
    expected=dict(cfg, map_width_m=float(w), map_height_m=float(h))
    if yaml.safe_load(text)!=expected: raise ValueError('Safety check failed: other YAML values would change.')
    return text.encode('utf-8')

def live_session(runtime):
    p=runtime/'patrol_session.json'
    if not p.exists(): return False
    r=json.loads(p.read_text())
    pid=r.get('pid'); start=r.get('start')
    if type(pid)!=int or start is None: return False
    try: current=Path(f'/proc/{pid}/stat').read_text().rsplit(')',1)[1].split()[19]
    except FileNotFoundError: return False
    return str(start)==current

def run(req):
    source=Path(req['source']).expanduser().resolve()
    path=source/'config/pi_patrol.local.yaml'
    runtime=Path(req.get('runtime') or os.environ.get('ROBOT_RUNTIME') or source.parent/'runtime').expanduser().resolve()
    if path.is_symlink(): raise ValueError('Refusing symlink configuration.')
    raw,text,cfg=read_config(path)
    if req['action']=='read': return snapshot(raw,cfg)
    if req['action']=='preview':
        if req['sha256']!=hashlib.sha256(raw).hexdigest():raise ValueError('Config changed since loading. Reload first.')
        if box_audit(cfg).get('ok') is False:raise ValueError('ArUco box geometry disagrees with obstacle.')
        data=resolved_preview(source,path,cfg,req)
        if path.read_bytes()!=raw:raise ValueError('Config changed while resolving geometry. Reload first.')
        draft=dict(cfg,map_width_m=req['width'],map_height_m=req['height'])
        data['editor_snapshot']=snapshot(raw,draft)
        return data
    if req['action']!='save': raise ValueError('Unknown action.')
    if not runtime.is_dir(): raise ValueError('Runtime directory missing: '+str(runtime))
    with (runtime/'patrol.lock').open('a') as lock:
        try: fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
        except BlockingIOError: raise ValueError('Patrol is running. Stop it before saving the map.')
        if live_session(runtime): raise ValueError('Patrol session is still running. Stop it and retry.')
        raw,text,cfg=read_config(path)
        if req['sha256']!=hashlib.sha256(raw).hexdigest():
            raise ValueError('Config changed since loading. Reload before saving.')
        w,h=req['width'],req['height']; validate(cfg,w,h)
        if box_audit(cfg).get('ok') is False:raise ValueError('ArUco box geometry disagrees with obstacle.')
        new=replace_dimensions(text,cfg,w,h)
        # Resolve before modifying Pi so a geometry failure leaves BOTH destinations unchanged.
        preview=resolved_preview(source,path,cfg,req) if req.get('include_preview') else None
        if preview is not None:json.dumps(preview,allow_nan=False)
        if path.read_bytes()!=raw:raise ValueError('Config changed while resolving geometry. Reload first.')
        if new==raw: return dict(snapshot(raw,cfg),backup=None,preview=preview)
        backup=path.with_name(path.name+'.map-backup-'+time.strftime('%Y%m%d-%H%M%S')+'-'+str(time.time_ns()))
        shutil.copy2(path,backup)
        tmp=None
        try:
            with tempfile.NamedTemporaryFile(dir=path.parent, prefix='.map-edit-',delete=False) as f:
                tmp=Path(f.name); os.fchmod(f.fileno(),stat.S_IMODE(path.stat().st_mode)); f.write(new); f.flush(); os.fsync(f.fileno())
            if path.read_bytes()!=raw: raise ValueError('Config changed while saving; reload.')
            os.replace(tmp,path)
        finally:
            if tmp is not None and tmp.exists(): tmp.unlink()
        return dict(snapshot(new,yaml.safe_load(new)),backup=str(backup),preview=preview)

if __name__=='__main__':
    try: print(json.dumps({'ok':True,'data':run(json.load(sys.stdin))},allow_nan=False))
    except Exception as e: print(json.dumps({'ok':False,'error':str(e)})); sys.exit(1)
