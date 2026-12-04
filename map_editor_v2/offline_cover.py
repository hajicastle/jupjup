"""Offline camera viewpoint set cover + directed open-TSP heuristic.
All geometry is nominal; no camera, motors, ROS, or network I/O.
"""
import heapq
import math
import time
from dataclasses import dataclass
import numpy as np
from online_sweep import visible_cells
from bcd_sweep import metrics


@dataclass
class Candidate:
    pose: tuple
    cells: np.ndarray


def candidates(fr, floor, start, view, step=.12, headings=8, progress=print):
    """Sample the start's conservative connected full-turn component.
    For off-grid starts, test the nearest cells for a checked entry.
    """
    if not math.isfinite(step) or step<=0 or headings not in (4,8,16):
        raise ValueError('Invalid viewpoint spacing or heading count')
    if len(view)!=4 or not all(math.isfinite(x) for x in view) or not 0<=view[0]<view[1] or not view[2]<view[3]:
        raise ValueError('Invalid forward ground view')
    mask=floor.local_turn_free; groups=fr.components4(mask)
    if not groups:raise ValueError('No conservative full-turn component')
    cell=floor.cell(start); reachable=None
    for g in groups:
        if cell in g:reachable=g;break
    if reachable is None:
        # Entry must be certified, not inferred from Euclidean distance.
        near=sorted((math.dist(start[:2],floor.xy[p]),p,i) for i,g in enumerate(groups) for p in g)[:32]
        for _,p,i in near:
            q=[*floor.xy[p],start[2]]
            if floor.segment(start,q):reachable=groups[i];break
        if reachable is None:raise ValueError('Start outside full-turn space; select a conservative --start pose')
    m=np.zeros_like(mask); yy,xx=zip(*reachable);m[yy,xx]=True
    stride=max(1,round(step/floor.resolution)); pos=set(); xmin=min(xx)
    # Lattice plus boundary extrema of sampled rows/columns (helps wall coverage).
    for y in sorted(set(range(min(yy),max(yy)+1,stride))|{max(yy)}):
        cols=np.flatnonzero(m[y]);
        if len(cols):
            pos.update((y,int(x)) for x in cols if (x-xmin)%stride==0)
            edges=np.flatnonzero(np.diff(np.r_[False,m[y],False].astype(np.int8)))
            pos.update((y,int(x)) for x in np.r_[edges[::2],edges[1::2]-1])
    for x in sorted(set(range(min(xx),max(xx)+1,stride))|{max(xx)}):
        edges=np.flatnonzero(np.diff(np.r_[False,m[:,x],False].astype(np.int8)))
        pos.update((int(y),x) for y in np.r_[edges[::2],edges[1::2]-1])
    if cell in reachable:pos.add(cell)
    if len(pos)*headings>30000:raise ValueError('More than 30,000 viewpoint candidates; increase --viewpoint-step')
    target=np.asarray(floor.floor,bool); out=[]; total=0
    for k,p in enumerate(sorted(pos)):
        for h in range(headings):
            q=(*map(float,floor.xy[p]),h*2*math.pi/headings)
            ids=visible_cells(floor,view,q,target).astype(np.int32,copy=False)
            if len(ids):
                out.append(Candidate(q,ids));total+=len(ids)
                if total>30_000_000:raise ValueError('Visibility cache too large; increase --viewpoint-step')
        if k%100==0:progress(f'Visibility: {k+1}/{len(pos)} positions')
    return out,m,np.array([floor.xy[p] for p in sorted(pos)]),target


def greedy_cover(cands,target,initial=None,progress=print):
    """Lazy greedy maximum new cells; selected order and marginal gains.
    This is approximate set cover, not an integer-program optimum.
    """
    covered=np.zeros(target.size,bool) if initial is None else initial.ravel().copy()
    union=covered.copy(); heap=[]
    for i,c in enumerate(cands):
        union[c.cells]=True
        heapq.heappush(heap,(-len(c.cells),i))
    selected=[];gains=[]
    while heap:
        old,i=heapq.heappop(heap); ids=cands[i].cells
        gain=int(np.count_nonzero(~covered[ids]))
        if gain==0:continue
        if gain < -old:
            heapq.heappush(heap,(-gain,i));continue
        covered[ids]=True;selected.append(i);gains.append(gain)
        if len(selected)%25==0:progress(f'Set cover: {len(selected)} views, {covered.sum()}/{target.sum()} cells')
        if len(selected)>=1500 and np.any(union & ~covered):raise ValueError('Over 1500 selected views; use a smaller map or wider effective view')
    return selected,gains,union.reshape(target.shape),covered.reshape(target.shape)


def edge_cost(a,b,v,w):
    d=math.dist(a[:2],b[:2]); heading=math.atan2(b[1]-a[1],b[0]-a[0]) if d>1e-9 else a[2]
    return d/v+(abs(math.remainder(heading-a[2],2*math.pi))+abs(math.remainder(b[2]-heading,2*math.pi)))/w


def order_cost(cands,start,order,v,w):
    p=start;cost=0.
    for i in order:
        q=cands[i].pose;cost+=edge_cost(p,q,v,w);p=q
    return cost


def tsp_order(cands,start,selected,v,w,progress=print):
    """Directed nearest neighbour then bounded first-improvement 2-opt.
    Costs are free-space lower estimates; 2-opt handles reversed edge costs.
    """
    left=set(selected);order=[];p=start
    while left:
        i=min(left,key=lambda j:(edge_cost(p,cands[j].pose,v,w),j));left.remove(i);order.append(i);p=cands[i].pose
    original=order.copy();before=order_cost(cands,start,order,v,w);cost=before
    # Directed reversal cost via prefix sums, O(1) per pair.
    for _ in range(12):
        n=len(order);ps=[cands[i].pose for i in order];prefix=np.zeros(n)
        for k in range(n-1):prefix[k+1]=prefix[k]+edge_cost(ps[k+1],ps[k],v,w)-edge_cost(ps[k],ps[k+1],v,w)
        best=(0.,None,None)
        for i in range(n-1):
            a=start if i==0 else ps[i-1]
            for j in range(i+1,n):
                delta=prefix[j]-prefix[i]+edge_cost(a,ps[j],v,w)-edge_cost(a,ps[i],v,w)
                if j+1<n:delta+=edge_cost(ps[i],ps[j+1],v,w)-edge_cost(ps[j],ps[j+1],v,w)
                if delta<best[0]-1e-9:best=(delta,i,j)
        if best[1] is None:break
        _,i,j=best;order[i:j+1]=reversed(order[i:j+1]);cost=order_cost(cands,start,order,v,w)
        progress(f'2-opt: estimated {cost:.1f} s')
    return original,order,before,cost


def connect(fr,floor,a,b):
    if floor.segment(a,b):return [list(b)],0
    mask=floor.local_turn_free; p,q=floor.cell(a),floor.cell(b)
    valid=lambda c:0<=c[0]<mask.shape[0] and 0<=c[1]<mask.shape[1] and mask[c]
    if valid(p) and valid(q):
        cells=fr.grid_path(mask,p,q,deadline=time.monotonic()+2.)
        if cells is not None:
            pts=fr.poses_for_points([floor.xy[c] for c in fr.corners(cells)],a)+[list(b)]
            if fr.checked(floor,a,pts):return pts,1
    path=floor.route(a,b,budget_s=2.)
    if path is None:return None,2
    pts=[[float(q[0]),float(q[1]),float(q.yaw if getattr(q,'yaw',None) is not None else a[2])] for q in path[1:]]+[list(b)]
    return (pts if fr.checked(floor,a,pts) else None),2


def plan(fr,floor,start,view,*,step=.12,headings=8,v=.09,w=.15,progress=print):
    if not all(math.isfinite(x) and x>0 for x in (v,w)):raise ValueError('Invalid speeds')
    if not floor.safe(start):raise ValueError('Unsafe start')
    cs,mask,positions,target=candidates(fr,floor,start,view,step,headings,progress)
    initial=np.zeros_like(target);initial.flat[visible_cells(floor,view,start,target)]=True
    selected,gains,union,planned=greedy_cover(cs,target,initial,progress)
    nn,order,before,after=tsp_order(cs,start,selected,v,w,progress)
    route=[];legs=[];visited=[];failed=[];calls=0;observed=initial.copy();p=list(start)
    for k,i in enumerate(order):
        q=cs[i].pose
        # A selected view can become redundant when transit observes it.
        # Keep all selected visits here for reproducible offline ordering.
        pts,n=connect(fr,floor,p,q);calls+=n
        if pts is None:failed.append(i);continue
        legs.append((i,[p.copy(),*pts],n));visited.append(i)
        for b in pts:
            d=math.dist(p[:2],b[:2])
            if d>1e-9:
                yaw=math.atan2(b[1]-p[1],b[0]-p[0]);nsteps=max(2,math.ceil(d/min(.05,floor.resolution/2))+1)
                for xy in np.linspace(p[:2],b[:2],nsteps):observed.flat[visible_cells(floor,view,[*xy,yaw],target)]=True
            observed.flat[visible_cells(floor,view,b,target)]=True
            route.append(b);p=list(b)
        if k%10==0:progress(f'Checked route: {k+1}/{len(order)} viewpoints')
    stats=metrics(start,route,v,w);n=int(target.sum());seen=int(observed.sum())
    stats.update(target_cells=n,candidate_positions=len(positions),candidate_views=len(cs),selected_views=len(selected),visited_views=len(visited),failed_views=len(failed),candidate_cover_pct=100*int(union.sum())/max(1,n),planned_cover_pct=100*int(planned.sum())/max(1,n),coverage_pct=100*seen/max(1,n),remaining_cells=n-seen,nominal_nn_s=before,nominal_2opt_s=after,astar_calls=calls,outcome='complete' if seen==n else 'partial')
    return dict(candidates=cs,safe_mask=mask,positions=positions,target=target,initial=initial,union=union,planned=planned,selected=selected,gains=gains,nn=nn,order=order,visited=visited,failed=failed,legs=legs,route=route,observed=observed,stats=stats)
