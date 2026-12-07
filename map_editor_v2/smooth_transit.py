"""Collision-checked circular fillets for fixed-axis preview connectors.

All coordinates describe the nominal base reference, not an axle command.
Keep exact scan endpoints; fall back to the original checked path when needed.
"""
import math
import numpy as np


def angle(a,b):
    return math.remainder(b-a,2*math.pi)


def heading(a,b):
    return math.atan2(b[1]-a[1],b[0]-a[0])


def arc(center, radius, start_yaw, sweep, start_xy, step):
    """Forward circular arc, including both endpoints and tangent headings."""
    count=max(2,math.ceil(abs(sweep)/.10),math.ceil(radius*abs(sweep)/step))
    center=np.asarray(center,float); radial=np.asarray(start_xy,float)-center
    t=np.linspace(0,sweep,count+1); c,s=np.cos(t),np.sin(t)
    xy=center+np.column_stack((c*radial[0]-s*radial[1],s*radial[0]+c*radial[1]))
    return [[float(x),float(y),float(start_yaw+d)] for (x,y),d in zip(xy,t)]


def certified(fr,floor,start,points):
    # The legacy checked() applies continuous straight/turn footprint checks
    # to every sampled chord. Extra padding bounds between-sample arc motion.
    if not points:return True
    return bool(fr.checked(floor,start,points))


def arc_clear(floor,points,radius):
    p=np.asarray(points,float)
    if len(p)<2:return False
    dtheta=max(abs(angle(a,b)) for a,b in zip(p[:-1,2],p[1:,2]))
    # Covers translation and rotation of the nominal base footprint between
    # samples, including circular interpolation instead of the chord.
    pad=(radius+floor.envelope)*dtheta/2
    return bool(np.all(floor.poses_safe(p[:,:2],p[:,2],extra=pad)))


def semicircle(fr,floor,a,b,step):
    """Tangent U-turn for antiparallel headings; optional straight extensions."""
    u=np.array([math.cos(a[2]),math.sin(a[2])]); n=np.array([-u[1],u[0]])
    delta=np.asarray(b[:2])-a[:2]; side=float(delta@n); longitudinal=float(delta@u)
    if abs(side)<1e-7 or abs(abs(angle(a[2],b[2]))-math.pi)>1e-7:return None
    # If the adjacent lanes end at different Y positions, extend only along
    # their original directions; join on the farther longitudinal station.
    entry=np.asarray(a[:2])+max(0.,longitudinal)*u
    exit=np.asarray(b[:2])+max(0.,-longitudinal)*u
    radius=abs(side)/2
    pts=arc((entry+exit)/2,radius,a[2],math.copysign(math.pi,side),entry,step)
    pts[0]=[*entry,a[2]];pts[-1]=[*exit,b[2]]
    result=([pts[0]] if longitudinal>1e-7 else [])+pts[1:]+([list(b)] if longitudinal < -1e-7 else [])
    result[-1]=list(b)
    if arc_clear(floor,pts,radius) and certified(fr,floor,a,result):return result
    return None


def shortcut(fr,floor,a,raw,b):
    """Farthest line-of-sight shortcut on the original safe route."""
    xy=[list(a[:2])]
    for q in [*raw,b]:
        if math.dist(xy[-1],q[:2])>1e-8:xy.append(list(q[:2]))
    if len(xy)<2:return [list(b)]
    result=[];i=0;current=list(a)
    while i<len(xy)-1:
        chosen=None
        # Limit lookahead only for pathological very long routes.
        for j in range(min(len(xy)-1,i+128),i,-1):
            q=[*xy[j],b[2] if j==len(xy)-1 else heading(xy[i],xy[j])]
            if floor.segment(current,q):chosen=(j,q);break
        if chosen is None:return None
        i,current=chosen;result.append(current)
    return result if certified(fr,floor,a,result) else None


def fillet(a,c,b,requested,step):
    """Tangent circular arc cutting one polyline corner; None for U-turn/straight."""
    a,c,b=map(lambda p:np.asarray(p[:2],float),(a,c,b))
    d1=c-a;d2=b-c;l1=np.linalg.norm(d1);l2=np.linalg.norm(d2)
    if min(l1,l2)<1e-8:return None
    u=d1/l1;v=d2/l2;h1=math.atan2(u[1],u[0]);h2=math.atan2(v[1],v[0]);turn=angle(h1,h2)
    if abs(turn)<.03 or abs(turn)>math.pi-.03:return None
    t=math.tan(abs(turn)/2);trim=min(requested*t,.45*l1,.45*l2);radius=trim/t
    if radius<.025:return None
    p=c-u*trim;q=c+v*trim;normal=np.array([-u[1],u[0]])
    centre=p+math.copysign(radius,turn)*normal
    pts=arc(centre,radius,h1,turn,p,step);pts[-1]=[*q,h2]
    return pts,radius


def round_corners(fr,floor,a,points,radius,step):
    if len(points)<2:return None,0
    nodes=[list(a),*points];result=[];count=0;current=list(a)
    for i in range(1,len(nodes)-1):
        # Try a generous turn first, then progressively smaller arcs. Do not
        # move original scan endpoints or silently cross the obstacle.
        for scale in (1.,.65,.4):
            item=fillet(nodes[i-1],nodes[i],nodes[i+1],radius*scale,step)
            if item is None:continue
            pts,r=item
            if arc_clear(floor,pts,r) and certified(fr,floor,current,pts):
                result.extend(pts);current=pts[-1];count+=1;break
        else:
            q=nodes[i]
            if not floor.segment(current,q):return None,0
            result.append(q);current=q
    result.append(list(nodes[-1]))
    return (result,count) if count and certified(fr,floor,a,result) else (None,0)


def connect_smooth(fr,floor,a,b,*,radius=.20,raw_connect=None,max_uturn_span=None):
    """Return points, legacy A* search count, raw path and smoothing kind."""
    if raw_connect is None:
        from offline_cover import connect as raw_connect
    step=min(.02,floor.resolution/2)
    u=np.array([math.cos(a[2]),math.sin(a[2])]); n=np.array([-u[1],u[0]])
    span=abs(float((np.asarray(b[:2])-a[:2])@n))
    pts=semicircle(fr,floor,a,b,step) if max_uturn_span is None or span<=max_uturn_span else None
    if pts is not None:
        return pts,0,[], 'u-turn',1
    raw,calls=raw_connect(fr,floor,a,b)
    if raw is None:return None,calls,[], 'failed',0
    raw=[list(q) for q in raw]
    simple=shortcut(fr,floor,a,raw,b)
    if simple is not None:
        smoothed,count=round_corners(fr,floor,a,simple,radius,step)
        if smoothed is not None:return smoothed,calls,raw,'fillet',count
        # If no corner can be rounded safely, retain the safe shortcut.
        if len(simple)<len(raw):return simple,calls,raw,'shortcut',0
    return raw,calls,raw,'raw',0
