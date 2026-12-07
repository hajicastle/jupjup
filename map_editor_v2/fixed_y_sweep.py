"""Exact 0.168 m world-coordinate Y sweep. No additional lanes or repair."""
import math
import numpy as np

SPACING = .168


def lanes(floor):
    """Centre a single global lattice on the arena X midpoint.

    The grid is used for conservative safety, never to round lane X.
    Empty lanes remain part of the lattice but have no executable segments.
    """
    mask = np.asarray(floor.local_turn_free, bool)
    lo, hi = float(floor.boundary[:, 0].min()), float(floor.boundary[:, 0].max())
    mid = (lo + hi) / 2
    kmax = math.floor((hi-lo)/2/SPACING + 1e-10)
    ys = floor.xy[:, 0, 1]
    result = []
    for k in range(-kmax, kmax+1):
        x = mid + k*SPACING
        col = math.floor((x-floor.origin[0])/floor.resolution)
        good = np.zeros(len(ys), bool)
        if 0 <= col < mask.shape[1]:
            good = mask[:, col].copy()
            # Check the actual off-grid x at both longitudinal headings.
            xy = np.column_stack((np.full(len(ys), x), ys))
            good &= floor.poses_safe(xy, math.pi/2)
            good &= floor.poses_safe(xy, -math.pi/2)
        edges = np.flatnonzero(np.diff(np.r_[False, good, False].astype(np.int8)))
        intervals = [(float(ys[a]), float(ys[b-1])) for a,b in zip(edges[::2],edges[1::2]) if b-a>=2]
        result.append((float(x), intervals))
    return result


def plan(fr, floor, start, view, *, v=.09, w=.15, progress=print, connect=None, visible=None, metric=None, smooth=True, turn_radius=.20, transit_floor=None, relaxed_transit=False):
    # Lazy imports keep the geometry and routing independently testable.
    use_smoothing = smooth and connect is None
    tf = floor if transit_floor is None else transit_floor
    if connect is None:
        if relaxed_transit:
            from transit_clearance import connect_heading_first as connect
        else:
            from offline_cover import connect
    if use_smoothing:
        from smooth_transit import connect_smooth
    if visible is None:
        from online_sweep import visible_cells as visible
    if metric is None:
        from bcd_sweep import metrics as metric
    if not floor.safe(start):
        raise ValueError('Unsafe start')
    lattice = lanes(floor)
    # Choose the nearer side; choose the initial direction from the start Y.
    nonempty = [i for i,(_,runs) in enumerate(lattice) if runs]
    order = nonempty if not nonempty or abs(start[0]-lattice[nonempty[0]][0]) <= abs(start[0]-lattice[nonempty[-1]][0]) else nonempty[::-1]
    target = np.asarray(floor.floor, bool).copy()
    observed = np.zeros_like(target)
    p = list(map(float,start)); route=[]; scans=[]; joins=[]; skipped=[]; astar=0
    raw_joins=[]; kinds={}; arc_count=0
    def observe(q):
        observed.flat[visible(floor,view,q,target)] = True
    def move(q):
        nonlocal p
        q = list(map(float,q))
        d = math.dist(p[:2],q[:2])
        if d>1e-9:
            yaw=math.atan2(q[1]-p[1],q[0]-p[0])
            for xy in np.linspace(p[:2],q[:2],max(2,math.ceil(d/min(.05,floor.resolution/2))+1)):
                observe([*xy,yaw])
        observe(q);route.append(q);p=q
    observe(p)
    if order:
        runs=lattice[order[0]][1]
        up=abs(p[1]-runs[0][0])<=abs(p[1]-runs[-1][1])
        for j,i in enumerate(order):
            x,runs=lattice[i];forward=up if j%2==0 else not up
            yaw=math.pi/2 if forward else -math.pi/2
            for low,high in (runs if forward else runs[::-1]):
                a=[x,low if forward else high,yaw];b=[x,high if forward else low,yaw]
                # The entire scan must pass the original continuous footprint check.
                if not floor.segment(a,b):
                    skipped.append((a,b,'unsafe scan'));continue
                if use_smoothing:
                    points,calls,raw,kind,n_arcs=connect_smooth(fr,tf,p,a,radius=turn_radius,raw_connect=connect)
                else:
                    points,calls=connect(fr,tf,p,a);raw=points;kind='raw';n_arcs=0
                astar+=calls
                if points is None or not fr.checked(tf,p,points):
                    skipped.append((a,b,'no safe connector'));continue
                joins.append([p.copy(),*points])
                if raw:raw_joins.append([p.copy(),*raw])
                kinds[kind]=kinds.get(kind,0)+1;arc_count+=n_arcs
                for q in points:move(q)
                scans.append((a,b));move(b)
            progress(f'Fixed Y: lane {j+1}/{len(order)}, x={x:.3f} m, scans={len(scans)}')
    stats=metric(start,route,v,w);n=int(target.sum());seen=int(observed.sum())
    stats.update(spacing_m=SPACING,lattice_lines=len(lattice),usable_lines=len(nonempty),visited_lines=len(set(a[0] for a,b in scans)),scan_segments=len(scans),skipped_segments=len(skipped),astar_calls=astar,target_cells=n,observed_cells=seen,remaining_cells=n-seen,coverage_pct=100*seen/max(1,n))
    stats.update(connector_kinds=kinds,rounded_arcs=arc_count,smoothing=use_smoothing,
                 relaxed_transit=relaxed_transit,scan_margin_m=getattr(floor,'margin',None),transit_margin_m=getattr(tf,'margin',None))
    return dict(raw_joins=raw_joins,lattice=lattice,order=order,route=route,scans=scans,joins=joins,skipped=skipped,target=target,observed=observed,stats=stats)
