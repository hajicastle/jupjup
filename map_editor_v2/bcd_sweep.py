"""Discrete boustrophedon decomposition and axis-locked sweep planning.

Uses the imported legacy planner's footprint/connector primitives, not its
component-selection algorithm. No robot I/O. Coverage is planned geometry.
"""
from dataclasses import dataclass
import math
import numpy as np


def runs(row):
    edges = np.flatnonzero(np.diff(np.r_[False, row, False].astype(np.int8)))
    return list(zip(edges[::2], edges[1::2]))  # half-open intervals


def decompose(mask):
    """Sweep rows; split/merge events end old cells and start new cells.

    Every true grid cell belongs to exactly one four-connected region.
    """
    mask = np.asarray(mask, dtype=bool)
    labels = np.full(mask.shape, -1, dtype=np.int32)
    previous = []
    count = 0
    for y, row in enumerate(mask):
        current = runs(row)
        parents = [[] for _ in current]
        children = [[] for _ in previous]
        # Scan sorted intervals, avoiding a quadratic all-pairs comparison.
        i = j = 0
        while i < len(previous) and j < len(current):
            a, b, _ = previous[i]; c, d = current[j]
            if max(a,c) < min(b,d):
                parents[j].append(i); children[i].append(j)
            if b <= d: i += 1
            if d <= b: j += 1
        next_row = []
        for j, (a,b) in enumerate(current):
            p = parents[j]
            if len(p) == 1 and len(children[p[0]]) == 1:
                ident = previous[p[0]][2]
            else:
                ident = count; count += 1
            labels[y,a:b] = ident
            next_row.append((a,b,ident))
        previous = next_row
    # The viewer uses one dense mask per region; explicitly bound memory.
    if count * mask.size > 30_000_000:
        raise ValueError('Too many BCD regions for this viewer. Use a coarser/smaller map.')
    return [labels == i for i in range(count)]


def variant_strips(mask, stride, axis, reverse, sign):
    """All scan strips have one axis. Add a row if a narrow run would be missed.

    Standard spacing is retained. A lateral geometric band is a sampling
    heuristic, not a proof of forward-camera visibility.
    """
    m = mask.T if axis else mask
    rows = np.flatnonzero(m.any(axis=1))
    if not len(rows): return []
    if stride < 1: raise ValueError('stride must be positive')
    chosen = set(range(int(rows[0]),int(rows[-1])+1,stride)) | {int(rows[-1])}
    chosen &= set(map(int,rows))
    # A run may exist only between standard scan rows. Cover all cells by a
    # lateral band of <= stride/2 cells at the same longitudinal coordinate.
    def mark(row, marked):
        radius = stride//2
        lo,hi=max(0,row-radius),min(len(m),row+radius+1)
        marked[lo:hi] |= m[row]
    marked=np.zeros_like(m)
    for row in chosen: mark(row,marked)
    for row in rows:
        if np.any(m[row] & ~marked[row]):
            chosen.add(int(row)); mark(int(row),marked)
    result=[]
    for i,row in enumerate(sorted(chosen,reverse=reverse)):
        direction=sign*(-1 if i%2 else 1)
        intervals=runs(m[row])
        for a,b in intervals if direction>0 else intervals[::-1]:
            ends=[int(a),int(b-1)]
            if direction<0:ends.reverse()
            strip=[(x,row) if axis else (row,x) for x in ends]
            result.append(strip if strip[0]!=strip[-1] else strip[:1])
    return result


def metrics(start, points, v=.09, w=.15):
    length=rotation=0.; p=start
    for q in points:
        distance=math.dist(p[:2],q[:2]);length+=distance
        travel=math.atan2(q[1]-p[1],q[0]-p[0]) if distance>1e-9 else p[2]
        rotation+=abs(math.remainder(travel-p[2],2*math.pi))+abs(math.remainder(q[2]-travel,2*math.pi));p=q
    return dict(distance_m=length,rotation_rad=rotation,estimated_s=length/v+rotation/w)


class Route(list):
    def __init__(self, count):
        super().__init__();self.components=count;self.connected_components=0
        self.omitted_cells=0;self.closed_loop=False;self.length_m=0.


def connector(fr,floor,pose,goal):
    """Continuous footprint check; global detour only for inter-region transit."""
    if math.dist(pose[:2],goal[:2])<1e-9 and abs(math.remainder(goal[2]-pose[2],2*math.pi))<1e-9:
        return []
    if floor.segment(pose,goal):return [list(goal)]
    route=floor.route(pose,goal,budget_s=1.)
    if route is None or len(route)==0:return None
    points=[[float(q[0]),float(q[1]),float(getattr(q,'yaw',pose[2]))] for q in route[1:]]
    if not points or math.dist(points[-1][:2],goal[:2])>1e-7 or abs(math.remainder(points[-1][2]-goal[2],2*math.pi))>1e-7:
        points.append(list(goal))
    return points if fr.checked(floor,pose,points) else None


def strip_band_stats(mask,strips,stride,resolution,axis):
    """Nominal lateral band only, clipped to region; not camera coverage."""
    visits=np.zeros(mask.shape,dtype=np.int32)
    r=stride//2
    for strip in strips:
        a,b=strip[0],strip[-1]
        if axis==0:
            visits[max(0,a[0]-r):a[0]+r+1,min(a[1],b[1]):max(a[1],b[1])+1]+=1
        else:
            visits[min(a[0],b[0]):max(a[0],b[0])+1,max(0,a[1]-r):a[1]+r+1]+=1
    overlap=float(np.count_nonzero(mask & (visits>1)))*resolution**2
    coverage=float(np.count_nonzero(mask & (visits>0)))/int(mask.sum())
    return overlap,coverage


def options_for(fr,floor,pose,mask,stride,v,w,previous_axis=None,switch_s=5.,overlap_s_m2=10.):
    """Evaluate 8 variants. Scan axis immutable once selected for a region."""
    options=[];cache={}
    for axis in (0,1):
        for reverse in (False,True):
            for sign in (1,-1):
                strips=variant_strips(mask,stride,axis,reverse,sign)
                if not strips:continue
                first=strips[0][0];yaw=(0. if axis==0 else math.pi/2)+(math.pi if sign<0 else 0.)
                entry=connector(fr,floor,pose,[*floor.xy[first],yaw])
                if entry is None:continue
                piece=list(entry);current=entry[-1] if entry else list(pose)
                previous=first;joins=[];scans=[];valid=True
                for strip in strips:
                    goal=strip[0]
                    if goal!=previous:
                        key=(previous,goal)
                        if key not in cache:
                            cells=fr.grid_path(mask,previous,goal)
                            if cells is None:cache[key]=None
                            else:
                                cache[key]=fr.corners(cells);cache[(goal,previous)]=cache[key][::-1]
                        cells=cache[key]
                        if cells is None:valid=False;break
                        points=fr.poses_for_points([floor.xy[q] for q in cells[1:]],floor.xy[previous])
                        if not fr.checked(floor,current,points):valid=False;break
                        joins.append([list(current),*points]);piece.extend(points)
                        if points:current=points[-1]
                    # Orient along the scan, even for a one-cell strip; never
                    # use a perpendicular scan to finish this region.
                    if len(strip)>1:
                        a,b=strip;delta=floor.xy[b]-floor.xy[a];heading=math.atan2(delta[1],delta[0]);end=[*floor.xy[b],heading]
                    else:
                        heading=min((0.,math.pi) if axis==0 else (math.pi/2,-math.pi/2),key=lambda h:abs(math.remainder(h-current[2],2*math.pi)));end=[*floor.xy[goal],heading]
                    if not floor.segment(current,end):valid=False;break
                    scans.append([list(current),list(end)]);piece.append(list(end));current=end;previous=strip[-1]
                if not valid or not piece or not fr.checked(floor,pose,piece):continue
                m=metrics(pose,piece,v,w);overlap,coverage=strip_band_stats(mask,strips,stride,floor.resolution,axis)
                cost=m['estimated_s']+overlap_s_m2*overlap+(switch_s if previous_axis is not None and previous_axis!=axis else 0.)
                options.append(dict(piece=piece,strips=strips,connector=entry,joins=joins,scans=scans,axis=axis,reverse=reverse,sign=sign,cost=cost,metrics=m,start_cell=first,band_overlap_m2=overlap,band_coverage=coverage))
    return options


def plan(fr,floor,start,spacing,*,v=.09,w=.15,switch_s=5.,overlap_s_m2=10.):
    if not all(math.isfinite(x) and x>0 for x in (spacing,v,w)) or not math.isfinite(switch_s) or switch_s<0 or not math.isfinite(overlap_s_m2) or overlap_s_m2<0:
        raise ValueError('Invalid spacing, speeds or axis-switch penalty.')
    masks=decompose(floor.local_turn_free)
    if not masks:raise RuntimeError('NO_FULL_TURN_SWEEP_SPACE')
    stride=max(1,round(spacing/floor.resolution));pending=list(range(len(masks)))
    result=Route(len(masks));pose=list(start);evaluations=[];selected=[];closing=[];axis=None
    coords=[floor.xy[m] for m in masks]
    # Greedy nearest reachable region; compare all 8 full routes for it.
    # Not a global TSP optimum. Failed regions remain explicitly unvisited.
    while pending:
        order=sorted(pending,key=lambda i:float(np.linalg.norm(coords[i]-pose[:2],axis=1).min()))
        chosen=None
        for i in order:
            opts=options_for(fr,floor,pose,masks[i],stride,v,w,axis,switch_s,overlap_s_m2)
            item=dict(pose=list(pose),mask=masks[i],options=opts,region=i)
            evaluations.append(item)
            if opts:
                option=min(opts,key=lambda o:(o['cost'],o['axis'],o['reverse'],o['sign']))
                chosen=i,item,option;break
        if chosen is None:break
        i,item,option=chosen;pending.remove(i);selected.append((item,option))
        result.extend(option['piece']);pose=list(result[-1]);axis=option['axis'];result.connected_components+=1
    result.omitted_cells=sum(int(masks[i].sum()) for i in pending)
    if not result:raise RuntimeError('NO_STATIC_SWEEP_ENTRY')
    closing=connector(fr,floor,pose,start)
    if closing is not None:result.extend(closing);result.closed_loop=True
    else:closing=[]
    result.length_m=metrics(start,result,v,w)['distance_m']
    return dict(result=result,evaluations=evaluations,selected=selected,closing=closing,masks=masks)
