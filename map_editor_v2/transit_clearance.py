"""Preview-only transit clearance: keep hard footprint checks, remove scan reserve."""
import math


def transit_floor_for(floor, data, strict=False):
    """Reuse scan geometry but omit only the known navigation reserve.
    If a saved map lacks explicit margin provenance, keep its existing margin.
    """
    if strict:
        return floor
    snapshot=data.get('editor_snapshot') or {}
    hard=snapshot.get('margin_m')
    nav=snapshot.get('navigation_margin_m')
    if not all(type(x) in (int,float) and math.isfinite(x) and x>=0 for x in (hard,nav)):
        return floor
    if not math.isclose(hard+nav,floor.margin,rel_tol=1e-7,abs_tol=1e-8) or nav<=0:
        return floor
    relaxed=type(floor)(floor.boundary,floor.obstacles,floor.resolution,
                        floor.footprint,hard,axle_offset=floor.axle_offset)
    relaxed.prepare_local_search()
    return relaxed


def connect_heading_first(fr,floor,a,b,*,fallback=None):
    """Do not force transit to stay in the full-turn scan mask.
    Try a checked straight connector, then heading-aware A*, then the
    original conservative connector. No unchecked shortcut is returned.
    """
    if fallback is None:
        from offline_cover import connect as fallback
    if floor.segment(a,b):
        return [list(b)],0
    route=floor.route(a,b,budget_s=2.)
    if route is not None:
        points=[[float(q[0]),float(q[1]),float(q.yaw if getattr(q,'yaw',None) is not None else a[2])]
                for q in route[1:]]
        if not points or math.dist(points[-1][:2],b[:2])>1e-8 or abs(math.remainder(points[-1][2]-b[2],2*math.pi))>1e-8:
            points.append(list(b))
        if fr.checked(floor,a,points):
            return points,1
    points,calls=fallback(fr,floor,a,b)
    return (points if points is not None and fr.checked(floor,a,points) else None),calls+1
