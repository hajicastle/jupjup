"""One immutable sweep axis per original connected safe region; no BCD.
Rank inexpensive geometric candidate estimates, then check candidates in order.
All accepted transit and scan segments use the original collision primitives.
"""
import math
import numpy as np
import bcd_sweep as common


def component_masks(fr, mask):
    groups = fr.components4(mask)
    if len(groups)*mask.size > 30_000_000:
        raise ValueError('Too many connected regions for this viewer')
    masks = []
    for group in groups:
        m = np.zeros_like(mask, dtype=bool)
        ys, xs = zip(*group)
        m[ys, xs] = True
        masks.append(m)
    return masks


def ranked_variants(floor, pose, mask, stride, v, w, previous_axis,
                    switch_s, overlap_s_m2, axis='auto'):
    """Manhattan joins estimate, not a collision certificate or exact cost."""
    ranks = []
    axes = (0,1) if axis == 'auto' else ((0,) if axis == 'x' else (1,))
    for a in axes:
        for reverse in (False,True):
            for sign in (1,-1):
                strips = common.variant_strips(mask,stride,a,reverse,sign)
                if not strips:
                    continue
                estimate = []
                p = list(pose)
                for strip in strips:
                    x,y = map(float,floor.xy[strip[0]])
                    # Nominal Manhattan transit; no A* during ranking.
                    for qx,qy in ((x,p[1]),(x,y)):
                        if math.dist(p[:2],(qx,qy)) > 1e-9:
                            p = [qx,qy,math.atan2(qy-p[1],qx-p[0])]
                            estimate.append(p)
                    ex,ey = map(float,floor.xy[strip[-1]])
                    yaw = math.atan2(ey-y,ex-x) if len(strip)>1 else a*math.pi/2
                    p = [ex,ey,yaw]
                    estimate.append(p)
                overlap,_ = common.strip_band_stats(mask,strips,stride,floor.resolution,a)
                cost = common.metrics(pose,estimate,v,w)['estimated_s'] + overlap_s_m2*overlap
                if previous_axis is not None and previous_axis != a:
                    cost += switch_s
                ranks.append((cost,(a,reverse,sign)))
    return sorted(ranks, key=lambda r:r[0])


def plan(fr,floor,start,spacing,*,v=.09,w=.15,switch_s=5.,overlap_s_m2=10.,axis='auto',progress=None):
    if axis not in ('auto','x','y') or not all(math.isfinite(x) and x>0 for x in (spacing,v,w)) or not all(math.isfinite(x) and x>=0 for x in (switch_s,overlap_s_m2)):
        raise ValueError('Invalid axis, spacing, speeds or penalties')
    masks = component_masks(fr, floor.local_turn_free)
    if not masks:
        raise RuntimeError('NO_FULL_TURN_SWEEP_SPACE')
    stride = max(1,round(spacing/floor.resolution))
    pending = list(range(len(masks)))
    coords = [floor.xy[m] for m in masks]
    result = common.Route(len(masks))
    pose = list(start)
    previous_axis = None
    evaluations,selected = [],[]
    while pending:
        order = sorted(pending,key=lambda i:float(np.linalg.norm(coords[i]-pose[:2],axis=1).min()))
        chosen = None
        for i in order:
            ranks = ranked_variants(floor,pose,masks[i],stride,v,w,previous_axis,switch_s,overlap_s_m2,axis)
            item = dict(pose=list(pose),mask=masks[i],options=[],region=i,
                        ranked_candidates=len(ranks),attempted=0)
            evaluations.append(item)
            for _,variant in ranks:
                item['attempted'] += 1
                if progress:
                    progress(f"Region {i+1}/{len(masks)}: checking candidate {item['attempted']}/{len(ranks)} (axis {'Y' if variant[0] else 'X'})")
                opts = common.options_for(fr,floor,pose,masks[i],stride,v,w,
                            previous_axis,switch_s,overlap_s_m2,variants=[variant])
                item['options'].extend(opts)
                if opts:
                    chosen = i,item,opts[0]
                    break
            if chosen is not None:
                break
        if chosen is None:
            break
        i,item,option = chosen
        pending.remove(i)
        selected.append((item,option))
        result.extend(option['piece'])
        pose = list(result[-1])
        previous_axis = option['axis']
        result.connected_components += 1
    result.omitted_cells = sum(int(masks[i].sum()) for i in pending)
    if not result:
        raise RuntimeError('NO_STATIC_SWEEP_ENTRY')
    closing = common.connector(fr,floor,pose,start)
    if closing is not None:
        result.extend(closing)
        result.closed_loop = True
    else:
        closing = []
    result.length_m = common.metrics(start,result,v,w)['distance_m']
    return dict(result=result,evaluations=evaluations,selected=selected,closing=closing,masks=masks)
