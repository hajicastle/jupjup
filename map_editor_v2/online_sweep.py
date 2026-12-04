"""Online axis-locked coverage simulation. No hardware, ROS, or SSH.
Camera evidence is a nominal ground rectangle, with planar obstacle occlusion.
Only executed, sampled poses update coverage, never planned waypoints.
"""
from collections import deque
import math
import time
import numpy as np
from axis_sweep import component_masks, ranked_variants
from bcd_sweep import variant_strips, metrics


def visible_cells(floor, view, pose, target):
    """Return flat indices of visible floor centres; restrict work to view ROI."""
    x0,x1,y0,y1=map(float,view)
    c,s=math.cos(pose[2]),math.sin(pose[2]); origin=np.asarray(pose[:2],float)
    R=np.array([[c,-s],[s,c]])
    box=np.array([[x0,y0],[x0,y1],[x1,y0],[x1,y1]])@R.T+origin
    lo=np.floor((box.min(axis=0)-floor.origin)/floor.resolution).astype(int)
    hi=np.floor((box.max(axis=0)-floor.origin)/floor.resolution).astype(int)+1
    xlo,ylo=np.maximum(lo,0); xhi,yhi=np.minimum(hi,target.shape[::-1])
    if xlo>=xhi or ylo>=yhi:return np.empty(0,dtype=int)
    yy,xx=np.nonzero(target[ylo:yhi,xlo:xhi]); yy+=ylo;xx+=xlo
    d=floor.xy[yy,xx]-origin; local=d@R
    good=(local[:,0]>=x0-1e-9)&(local[:,0]<=x1+1e-9)&(local[:,1]>=y0-1e-9)&(local[:,1]<=y1+1e-9)
    yy,xx,d=yy[good],xx[good],d[good]
    # Conservative 2-D line of sight from the base reference, not camera optics.
    # Polygon edges intercepting the ray before the target block that cell.
    cross=lambda a,b:a[...,0]*b[...,1]-a[...,1]*b[...,0]
    clear=np.ones(len(d),bool)
    for poly in floor.obstacles:
        poly=np.asarray(poly,float)
        for a,b in zip(poly,np.roll(poly,-1,axis=0)):
            e=b-a;den=cross(d,e);valid=np.abs(den)>1e-12
            t=np.divide(cross(a-origin,e),den,out=np.zeros_like(den),where=valid)
            u=np.divide(cross(a-origin,d),den,out=np.zeros_like(den),where=valid)
            clear &= ~(valid & (t>=0)&(t<=1)&(u>=0)&(u<=1))
            # Also block collinear rays overlapping the obstacle edge.
            norm=(d*d).sum(axis=1)
            t0=np.divide(d@(a-origin),norm,out=np.zeros_like(norm),where=norm>1e-15)
            t1=np.divide(d@(b-origin),norm,out=np.zeros_like(norm),where=norm>1e-15)
            clear &= ~(~valid & (np.abs(cross(a-origin,d))<1e-10) & (np.maximum(t0,t1)>=0) & (np.minimum(t0,t1)<=1) & (norm>1e-15))
    return np.ravel_multi_index((yy[clear],xx[clear]),target.shape)


class OnlineSweep:
    def __init__(self,fr,floor,start,view,spacing,*,axis='auto',v=.09,w=.15,
                 repair_limit=120,repair_candidates=160,observe_step=None):
        self.fr,self.floor=fr,floor
        self.start=list(map(float,start));self.pose=self.start.copy()
        self.view=tuple(map(float,view));self.spacing=float(spacing)
        if (len(self.view)!=4 or not all(math.isfinite(x) for x in self.view) or
            not 0<=self.view[0]<self.view[1] or not self.view[2]<self.view[3]):
            raise ValueError('Expected finite forward view [xmin,xmax,ymin,ymax]')
        if axis not in ('auto','x','y') or not all(math.isfinite(x) and x>0 for x in (spacing,v,w)) or repair_limit<0 or repair_candidates<1:
            raise ValueError('Invalid online planner settings')
        self.v,self.w=v,w;self.forced_axis=axis
        self.repair_limit,self.repair_candidates=repair_limit,repair_candidates
        self.observe_step=observe_step or min(.05,floor.resolution/2)
        if not math.isfinite(self.observe_step) or self.observe_step<=0:raise ValueError('Invalid observation sample step')
        self.target=np.asarray(floor.floor,dtype=bool).copy()
        self.observed=np.zeros_like(self.target);self.hits=np.zeros(self.target.shape,np.uint32)
        self.masks=component_masks(fr,floor.local_turn_free)
        if not self.masks:raise RuntimeError('NO_FULL_TURN_SWEEP_SPACE')
        if not floor.safe(start):raise ValueError('Start is not footprint-safe')
        self.labels=np.full(self.target.shape,-1,dtype=np.int32)
        for i,m in enumerate(self.masks):self.labels[m]=i
        self.coords=[floor.xy[m] for m in self.masks]
        self.pending=set(range(len(self.masks)));self.axes={};self.strips=deque();self.region=None
        self.queue=deque();self.route=[];self.segments=[];self.skipped=0;self.failed=0
        self.astar_calls=0;self.repair_attempts=0;self.repair_tried=set();self.done=False
        self.outcome='running';self.message='Ready: no complete route precomputed';self.phase='sweep'
        self.stride=max(1,int(math.floor(spacing/floor.resolution+1e-9)))
        self._observe(self.pose)

    def _observe(self,pose):
        indices=visible_cells(self.floor,self.view,pose,self.target)
        self.observed.flat[indices]=True;self.hits.flat[indices]+=1

    def _sample(self,a,b):
        # Forward motion heading, then final settled heading. No coverage during turns.
        d=math.dist(a[:2],b[:2])
        if d>1e-9:
            yaw=math.atan2(b[1]-a[1],b[0]-a[0])
            for xy in np.linspace(a[:2],b[:2],max(2,math.ceil(d/self.observe_step)+1)):
                yield [*xy,yaw]
        yield b

    def _gain(self,a,b):
        missing=self.target & ~self.observed
        if not missing.any():return False
        return any(len(visible_cells(self.floor,self.view,p,missing)) for p in self._sample(a,b))

    def _move(self,b,kind):
        a=self.pose.copy();b=list(map(float,b))
        if not self.floor.segment(a,b):
            self.queue.clear();self.failed+=1;self.message='Motion recheck failed; remaining area not certified';return
        for p in self._sample(a,b):self._observe(p)
        self.pose=b;self.route.append(b);self.segments.append((a,b,kind))
        self.message=f'{kind}: ({b[0]:.2f}, {b[1]:.2f})'

    def _connect(self,goal):
        f=self.floor;fr=self.fr;p=self.pose
        if math.dist(p[:2],goal[:2])<1e-9 and abs(math.remainder(goal[2]-p[2],2*math.pi))<1e-9:return []
        if f.segment(p,goal):return [list(goal)]
        # Only invoked for the next selected goal, after straight connection fails.
        self.astar_calls+=1
        a,b=f.cell(p),f.cell(goal);mask=f.local_turn_free
        inside=lambda q:0<=q[0]<mask.shape[0] and 0<=q[1]<mask.shape[1] and mask[q]
        if inside(a) and inside(b):
            cells=fr.grid_path(mask,a,b,deadline=time.monotonic()+1.)
            if cells is not None:
                pts=fr.poses_for_points([f.xy[q] for q in fr.corners(cells)],p)
                pts.append(list(goal))
                if fr.checked(f,p,pts):return pts
        self.astar_calls+=1
        path=f.route(p,goal,budget_s=1.)
        if path is None:return None
        pts=[[float(q[0]),float(q[1]),float(getattr(q,'yaw',None) if getattr(q,'yaw',None) is not None else p[2])] for q in path[1:]]
        pts.append(list(goal))
        return pts if fr.checked(f,p,pts) else None

    def _select_region(self):
        if not self.pending:return False
        i=min(self.pending,key=lambda j:(float(np.linalg.norm(self.coords[j]-self.pose[:2],axis=1).min()),j))
        self.pending.remove(i);self.region=i
        ranks=ranked_variants(self.floor,self.pose,self.masks[i],self.stride,self.v,self.w,None,0.,0.,self.forced_axis)
        _,(axis,reverse,sign)=ranks[0]
        self.axes[i]=axis
        self.strips=deque((s,axis) for s in variant_strips(self.masks[i],self.stride,axis,reverse,sign))
        self.message=f'Region {i+1}: locked {"Y" if axis else "X"} axis; {len(self.strips)} scan strips'
        return True

    def _next_strip(self):
        if not self.strips:return False
        strip,axis=self.strips.popleft();a,b=self.floor.xy[strip[0]],self.floor.xy[strip[-1]]
        yaw=math.atan2(b[1]-a[1],b[0]-a[0]) if len(strip)>1 else axis*math.pi/2
        start=[*a,yaw];end=[*b,yaw]
        if not self._gain(start,end):
            self.skipped+=1;self.message='Skip: nominal scan would add no new cells';return True
        if not self.floor.segment(start,end):
            self.failed+=1;self.message='Scan rejected by continuous footprint check';return True
        pts=self._connect(start)
        if pts is None:self.failed+=1;self.message='Cannot connect to strip; defer to residual repair';return True
        self.queue.extend((p,'transit') for p in pts);self.queue.append((end,'scan'))
        return True

    def _repair(self):
        """Bounded residual viewpoint proposals; no claim of impossibility on exhaustion."""
        missing=self.target & ~self.observed
        targets=self.floor.xy[missing]
        if not len(targets) or self.repair_attempts>=self.repair_limit:return False
        # Deterministic bounded sample across the residual, then propose
        # same-axis poses from inverse view offsets. All scans retain region axis.
        n=min(len(targets),self.repair_candidates)
        # Vary the sample on consecutive attempts to avoid the same set forever.
        ids=np.linspace(0,len(targets)-1,n,dtype=int)
        ids=(ids+self.repair_attempts)%len(targets)
        targets=targets[ids]
        x0,x1,y0,y1=self.view;f=self.floor
        proposed={}
        for axis in sorted(set(self.axes.values())):
            for yaw in (axis*math.pi/2,axis*math.pi/2+math.pi):
                c,s=math.cos(yaw),math.sin(yaw)
                for x in (x0+(x1-x0)*.15,(x0+x1)/2,x1-(x1-x0)*.1):
                    for y in (y0+(y1-y0)*.15,(y0+y1)/2,y1-(y1-y0)*.15):
                        positions=targets-np.array([c*x-s*y,s*x+c*y])
                        for xy in positions:
                            r,col=f.cell(xy)
                            if not(0<=r<self.labels.shape[0] and 0<=col<self.labels.shape[1]):continue
                            region=int(self.labels[r,col]);key=(r,col,round(yaw,6))
                            if self.axes.get(region)!=axis or key in self.repair_tried or key in proposed:continue
                            p=[*f.xy[r,col],yaw];proposed[key]=p
        if not proposed:return False
        ranked=sorted(proposed.items(),key=lambda kv:math.dist(self.pose[:2],kv[1][:2]))[:self.repair_candidates]
        scored=[]
        for key,p in ranked:
            gain=len(visible_cells(f,self.view,p,missing))
            if gain:
                cost=metrics(self.pose,[p],self.v,self.w)['estimated_s']
                scored.append((gain/(1+cost),key,p))
            else:self.repair_tried.add(key)
        # At most one connector attempt per decision, so the event loop can update.
        self.repair_attempts+=1
        if not scored:self.message='Residual sample yielded no new view';return True
        _,key,p=max(scored,key=lambda q:q[0]);self.repair_tried.add(key)
        pts=self._connect(p)
        if pts is None:self.failed+=1;self.message='Residual viewpoint connection failed';return True
        self.queue.extend((q,'repair') for q in pts)
        if not pts:self._observe(p)
        return True

    def step(self):
        """Execute/observe one checked segment, or select the next local goal."""
        if self.done:return False
        if self.queue:
            p,kind=self.queue.popleft()
            if kind=='scan' and not self._gain(self.pose,p):
                self.skipped+=1;self.message='Skip scan: transit already observed its remaining cells';return True
            self._move(p,kind);return True
        if not (self.target & ~self.observed).any():
            self.done=True;self.outcome='complete';self.message='All target cell centres observed in nominal simulation';return False
        if self.strips:return self._next_strip()
        if self.pending:return self._select_region()
        self.phase='repair'
        if self._repair():return True
        self.done=True;self.outcome='partial';self.message='Residual cells remain; repair candidates/budget exhausted (not proven unreachable)';return False

    def summary(self):
        t=int(self.target.sum());seen=int(self.observed.sum())
        m=metrics(self.start,self.route,self.v,self.w)
        return dict(**m,outcome=self.outcome,target_cells=t,observed_cells=seen,remaining_cells=t-seen,
                    coverage_pct=100*seen/max(1,t),repeat_observed_cells=int((self.target & (self.hits>1)).sum()),
                    astar_calls=self.astar_calls,skipped_strips=self.skipped,failed_connections_or_scans=self.failed,
                    repair_attempts=self.repair_attempts,region_axes={str(i+1):'Y' if a else 'X' for i,a in self.axes.items()})
