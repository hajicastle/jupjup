"""Local, offline map snapshot. No SSH, ROS or YAML dependency."""
import copy
import json
import math
import os
from pathlib import Path
import tempfile
import time

DEFAULT_MAP = Path(__file__).resolve().parent / 'map.json'


def boundary(w, h):
    return [[-w/2,-h/2],[w/2,-h/2],[w/2,h/2],[-w/2,h/2]]


def validate_size(snapshot, w, h):
    if not all(type(v) in (int,float) and math.isfinite(v) and .5 <= v <= 30 for v in (w,h)):
        raise ValueError('Map dimensions must be 0.5–30 m.')
    res = snapshot['resolution_m']
    if not math.isfinite(res) or res <= 0 or math.ceil(w/res)*math.ceil(h/res)>500000:
        raise ValueError('Invalid resolution or more than 500,000 grid cells.')
    def within(p):
        return len(p)>=2 and all(math.isfinite(v) for v in p[:2]) and abs(p[0])<w/2 and abs(p[1])<h/2
    for i, p in enumerate(snapshot['obstacles'],1):
        if len(p)<3 or not all(within(q) for q in p):
            raise ValueError(f'Obstacle {i} touches or exceeds the boundary.')
    if snapshot.get('localization_initialization')!='aruco' and not within(snapshot.get('initial_pose_map') or []):
        raise ValueError('Configured initial pose is outside the boundary.')
    a=snapshot.get('aruco') or {}
    if a.get('placement','floor')=='floor' and not all(within(p) for p in a.get('floor_positions_m',[[1,0],[-1,0],[0,-1],[0,1]])):
        raise ValueError('A floor ArUco marker is outside the boundary.')
    if snapshot.get('box_audit',{}).get('ok') is False:
        raise ValueError('ArUco box geometry does not match the obstacle.')


def checked(data):
    if not isinstance(data,dict) or data.get('local_schema')!=1 or not isinstance(data.get('editor_snapshot'),dict):
        raise ValueError('Not a saved local map. Save with the map editor first.')
    s=data['editor_snapshot']; w,h=s['map_width_m'],s['map_height_m']
    validate_size(s,w,h)
    if data['boundary']!=boundary(w,h) or data['obstacles']!=s['obstacles'] or data['resolution_m']!=s['resolution_m']:
        raise ValueError('Local simulation geometry disagrees with editor map.')
    for key in ('footprint_base_xy_m','axle_offset','view','margin_m','overlap'):
        if key not in data:raise ValueError('Missing resolved geometry: '+key)
    return data


def bundle(preview, snapshot, *, host, pi_saved):
    data=copy.deepcopy(preview)
    data.update(local_schema=1, editor_snapshot=copy.deepcopy(snapshot), source_host=host,
                pi_saved=bool(pi_saved), saved_at=time.strftime('%Y-%m-%d %H:%M:%S %z'))
    return checked(data)


def resized(data,w,h):
    data=copy.deepcopy(checked(data));s=data['editor_snapshot']
    validate_size(s,w,h)
    if (w,h)!=(s['map_width_m'],s['map_height_m']):data['pi_saved']=False
    s.update(map_width_m=w,map_height_m=h);data['boundary']=boundary(w,h)
    data['saved_at']=time.strftime('%Y-%m-%d %H:%M:%S %z')
    return checked(data)


def read_saved(path=DEFAULT_MAP):
    return checked(json.loads(Path(path).read_text()))


def write_saved(data,path=DEFAULT_MAP):
    data=checked(data);path=Path(path);path.parent.mkdir(parents=True,exist_ok=True)
    payload=json.dumps(data,indent=2,allow_nan=False)+'\n';tmp=None
    try:
        with tempfile.NamedTemporaryFile(mode='w',encoding='utf-8',dir=path.parent,prefix='.local-map-',delete=False) as f:
            tmp=Path(f.name);f.write(payload);f.flush();os.fsync(f.fileno())
        os.replace(tmp,path)
    finally:
        if tmp is not None and tmp.exists():tmp.unlink()
