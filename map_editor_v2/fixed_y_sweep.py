"""Exact 0.168 m world-coordinate Y sweep. Ordered circuit with partial-lane entry."""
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
            xy = np.column_stack((np.full(len(ys), x), ys))
            good &= floor.poses_safe(xy, math.pi/2)
            good &= floor.poses_safe(xy, -math.pi/2)
        edges = np.flatnonzero(np.diff(np.r_[False, good, False].astype(np.int8)))
        intervals = [(float(ys[a]), float(ys[b-1])) for a,b in zip(edges[::2],edges[1::2]) if b-a>=2]
        result.append((float(x), intervals))
    return result


def directed_run(x, low, high, forward):
    yaw = math.pi/2 if forward else -math.pi/2
    return [x, low if forward else high, yaw], [x, high if forward else low, yaw]


def ranked_entries(p, pending, last_lane=None):
    """Nearest endpoint first, with same-column gap joins deferred.

    pending maps (lane, fragment) to the checked directed scan alternatives.
    A tie prefers an opposite scan direction (a normal U-turn). The endpoint
    distance is Euclidean, not a guarantee of globally minimum route length.
    """
    entries = []
    for key, options in pending.items():
        for a,b in options:
            same_lane = last_lane is not None and key[0] == last_lane
            opposite = abs(math.remainder(a[2]-p[2], 2*math.pi)) > math.pi/2
            rank = (same_lane, math.dist(p[:2],a[:2]), not opposite, key, a[2])
            entries.append((rank,key,a,b))
    return sorted(entries, key=lambda item:item[0])


def plan(fr, floor, start, view, *, v=.09, w=.15, progress=print, connect=None, visible=None, metric=None, smooth=True, turn_radius=.20, transit_floor=None, relaxed_transit=False, visit_policy="circuit"):
    if visit_policy not in ("circuit", "nearest"):
        raise ValueError("Unknown visit policy")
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
    nonempty = [i for i,(_,runs) in enumerate(lattice) if runs]
    target = np.asarray(floor.floor, bool).copy()
    observed = np.zeros_like(target)
    p = list(map(float,start)); route=[]; scans=[]; joins=[]; skipped=[]; astar=0
    raw_joins=[]; kinds={}; arc_count=0
    order=[]; pending={}; same_lane_joins=0; failed_attempts=0
    for i,(x,runs) in enumerate(lattice):
        for j,(low,high) in enumerate(runs):
            options=[directed_run(x,low,high,forward) for forward in (True,False)]
            safe=[(a,b) for a,b in options if floor.segment(a,b)]
            if safe:pending[i,j]=safe
            else:skipped.append((*options[0],'unsafe scan'))
    total=len(pending)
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
    last_lane=None
    phases=[];entry_pose=None;return_ok=False;return_join=None
    def try_join(a):
        nonlocal astar,failed_attempts
        # Prevent a giant U-turn across multiple columns. The original
        # collision-checked straight/A* connector still handles those cases.
        if use_smoothing:
            points,calls,raw,kind,n_arcs=connect_smooth(fr,tf,p,a,radius=turn_radius,raw_connect=connect,
                max_uturn_span=2*SPACING+1e-8 if visit_policy=='circuit' else None)
        else:
            points,calls=connect(fr,tf,p,a);raw=points;kind='raw';n_arcs=0
        astar+=calls
        if points is None or not fr.checked(tf,p,points):
            failed_attempts+=1;return None
        return points,raw,kind,n_arcs
    def append_join(item):
        nonlocal arc_count
        points,raw,kind,n_arcs=item
        joins.append([p.copy(),*points])
        if raw:raw_joins.append([p.copy(),*raw])
        kinds[kind]=kinds.get(kind,0)+1;arc_count+=n_arcs
        for q in points:move(q)
    def execute(key,a,b,item,phase):
        nonlocal last_lane,same_lane_joins
        append_join(item)
        scans.append((a,b));move(b)
        same_lane_joins+=int(last_lane==key[0]);last_lane=key[0]
        order.append(key[0]);phases.append(phase)
    if visit_policy=='circuit' and pending:
        from circuit_order import entry_candidates, make_runs, orient_runs
        # Use only intervals with a valid longitudinal scan, retaining the
        # global column indices and exact lattice coordinates.
        valid_lattice=[(x,[r for j,r in enumerate(rs) if (i,j) in pending])
                       for i,(x,rs) in enumerate(lattice)]
        boundary=getattr(floor,'boundary',None)
        if boundary is not None:
            divider=float((np.min(boundary[:,1])+np.max(boundary[:,1]))/2)
        else:
            ys=[y for _,rs in valid_lattice for r in rs for y in r]
            divider=(min(ys)+max(ys))/2
        safety_cache={}
        def scan_safe(a,b):
            key=(tuple(a),tuple(b))
            if key not in safety_cache:safety_cache[key]=floor.segment(a,b)
            return safety_cache[key]
        selected=None
        for entry in entry_candidates(valid_lattice,start):
            choices=[]
            for d in (1,-1):
                tasks,side=make_runs(valid_lattice,entry,divider,d)
                if not tasks:continue
                oriented,score=orient_runs(tasks,side,start,v,w,scan_safe)
                if oriented:choices.append((score,oriented,side))
            for _,oriented,side in sorted(choices,key=lambda item:item[0]):
                task,(a,b)=oriented[0]
                first_join=try_join(a)
                if first_join is not None:
                    selected=(oriented,side,first_join);entry_pose=a.copy();break
            if selected is not None:break
        if selected is None:
            for options in pending.values():
                a,b=options[0];skipped.append((a,b,'no safe circuit entry'))
        else:
            oriented,side,first_join=selected
            for j,(task,(a,b)) in enumerate(oriented):
                item=first_join if j==0 else try_join(a)
                if item is None and task.direction==0:
                    # Try the other direction on this same piece; never jump
                    # to another phase to rescue a failed connection.
                    for aa,bb in task.poses(side):
                        if aa==a or not floor.segment(aa,bb):continue
                        item=try_join(aa)
                        if item is not None:a,b=aa,bb;break
                if item is None:
                    skipped.append((a,b,'no safe circuit connector'));continue
                execute((task.lane,j),a,b,item,task.phase)
                progress(f'Fixed Y circuit: {task.phase} {j+1}/{len(oriented)}, x={a[0]:.3f} m')
            if scans:
                item=try_join(list(start))
                if item is not None:
                    append_join(item);return_join=joins[-1];return_ok=True
        pending.clear()
    while pending:
        # Preserve the outside-in starting convention; after the first scan,
        # choose among all unvisited fragments, not the remainder of one lane.
        eligible=pending
        if last_lane is None:
            outer=sorted({k[0] for k in pending})
            first=min((outer[0],outer[-1]),key=lambda i:abs(p[0]-lattice[i][0]))
            eligible={k:o for k,o in pending.items() if k[0]==first}
        entries=ranked_entries(p,eligible,last_lane)
        if eligible is not pending:
            entries+=ranked_entries(p,{k:o for k,o in pending.items() if k not in eligible},last_lane)
        for _,key,a,b in entries:
            item=try_join(a)
            if item is None:continue
            execute(key,a,b,item,'nearest');del pending[key]
            progress(f'Fixed Y: fragment {len(scans)}/{total}, x={a[0]:.3f} m')
            break
        else:
            # Failed candidates are retried after every successful move. If
            # none is reachable from the current pose, stop without inventing
            # an unsafe connector or extra scan line.
            for options in pending.values():
                a,b=options[0];skipped.append((a,b,'no safe connector'))
            break
    stats=metric(start,route,v,w);n=int(target.sum());seen=int(observed.sum())
    stats.update(spacing_m=SPACING,lattice_lines=len(lattice),usable_lines=len(nonempty),visited_lines=len(set(a[0] for a,b in scans)),scan_segments=len(scans),skipped_segments=len(skipped),astar_calls=astar,target_cells=n,observed_cells=seen,remaining_cells=n-seen,coverage_pct=100*seen/max(1,n))
    stats.update(connector_kinds=kinds,rounded_arcs=arc_count,smoothing=use_smoothing,
                 relaxed_transit=relaxed_transit,scan_margin_m=getattr(floor,'margin',None),transit_margin_m=getattr(tf,'margin',None),
                 visit_policy=visit_policy,same_lane_joins=same_lane_joins,failed_connector_attempts=failed_attempts,
                 entry_pose=entry_pose,returned_to_start=return_ok,
                 phase_counts={phase:phases.count(phase) for phase in dict.fromkeys(phases)})
    return dict(phases=phases,entry_pose=entry_pose,return_join=return_join,raw_joins=raw_joins,lattice=lattice,order=order,route=route,scans=scans,joins=joins,skipped=skipped,target=target,observed=observed,stats=stats)
