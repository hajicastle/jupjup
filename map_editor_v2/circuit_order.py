"""Ordered perimeter-style sweep of fixed Y lanes, starting at a projection.

Work in a reflected Y coordinate where the entry side is always the lower
half. The phases are right on the entry side, left on the opposite side,
then right back to the entry. Only the two outermost lanes can switch sides.
"""
from dataclasses import dataclass
import math

EPS = 1e-8

@dataclass(frozen=True)
class Run:
    lane: int
    x: float
    lo: float
    hi: float
    phase: str
    direction: int = 0  # in reflected Y; 0 permits either direction

    def poses(self, side):
        for d in (self.direction,) if self.direction else (1, -1):
            yaw = side*d*math.pi/2
            yield ([self.x, side*(self.lo if d>0 else self.hi), yaw],
                   [self.x, side*(self.hi if d>0 else self.lo), yaw])


def entry_candidates(lattice, start):
    """Closest point on each original interval, not just its endpoints."""
    entries=[]
    for i,(x,runs) in enumerate(lattice):
        for j,(lo,hi) in enumerate(runs):
            y=min(hi,max(lo,start[1]))
            entries.append((math.hypot(x-start[0],y-start[1]),i,j,y))
    return sorted(entries)


def make_runs(lattice, entry, divider, first_direction):
    """Partition original intervals; no new X coordinates or covered claims.

    For a continuous interior lane, use a seam at the nearby split lane's
    entry-side inner endpoint, so the first pass may enter mid-line. Its
    complement is assigned to the opposite pass. The actual outermost
    continuous lanes span both halves, and are reserved for the side changes.
    The start interval is divided at the exact projected entry point.
    """
    _,si,sj,entry_y=entry
    side=1 if entry_y<=divider else -1
    if abs(entry_y-divider)<=EPS and lattice[si][1][sj][0]>=divider-EPS:
        side=-1
    div=side*divider; sy=side*entry_y
    reflected=[(x, sorted((min(side*a,side*b),max(side*a,side*b),j)
                          for j,(a,b) in enumerate(rs))) for x,rs in lattice]
    used=[i for i,(_,rs) in enumerate(reflected) if rs]
    left,right=used[0],used[-1]
    # Nearest inner edge of an actual split, relative to the entry side.
    inner={}
    for i,(x,rs) in enumerate(reflected):
        below=[b for a,b,j in rs if b<=div+EPS]
        above=[a for a,b,j in rs if a>=div-EPS]
        if below and above:inner[i]=max(below)
    early=[];upper=[];late=[];first=None;last=None;right_turn=None;left_turn=None
    def add(dst,i,x,a,b,phase,d=0):
        if b-a>EPS:dst.append(Run(i,x,a,b,phase,d))
    for i,(x,rs) in enumerate(reflected):
        for a,b,j in rs:
            if i==si and j==sj:
                # Start at the projection; defer the complementary interval
                # on this lane until the final pass. If it spans the divider,
                # give the opposite-side piece its own upper-pass task.
                seam=max(sy,min(b,div)) if a<div<b else b
                if a<div<b:
                    add(upper,i,x,seam,b,'opposite-left')
                else:seam=b
                if first_direction>0:
                    if seam-sy>EPS:first=Run(i,x,sy,seam,'entry-right',1)
                    if sy-a>EPS:last=Run(i,x,a,sy,'return-right',1)
                else:
                    if sy-a>EPS:first=Run(i,x,a,sy,'entry-right',-1)
                    if seam-sy>EPS:last=Run(i,x,sy,seam,'return-right',-1)
                continue
            if a<div-EPS and b>div+EPS:
                if i==right and i!=si:
                    right_turn=Run(i,x,a,b,'right-turn',1);continue
                if i==left and i!=si:
                    left_turn=Run(i,x,a,b,'left-turn',-1);continue
                seam=inner[min(inner,key=lambda k:(abs(k-i),k))] if inner else div
                if not a+EPS<seam<b-EPS:seam=div
            else:seam=min(b,max(a,div))
            # All entry-side portions on or to the right of the starting
            # lane precede the opposite pass. Left portions are done last.
            dst=early if i>=si else late
            add(dst,i,x,a,seam,'entry-right' if i>=si else 'return-right')
            add(upper,i,x,seam,b,'opposite-left')
    if first is None:return None,side
    # For multiple fragments on one lane, prefer outward-to-inward order
    # on the entry side and the reverse order on the opposite side.
    ordered=[first,*sorted(early,key=lambda r:(r.lane,r.lo))]
    if right_turn:ordered.append(right_turn)
    ordered.extend(sorted(upper,key=lambda r:(-r.lane,-r.hi)))
    if left_turn:ordered.append(left_turn)
    ordered.extend(sorted(late,key=lambda r:(r.lane,r.lo)))
    if last:ordered.append(last)
    return ordered,side


def edge_cost(a,b,v,w,zigzag=False):
    # During a sweep the desirable move is a local U-turn. Penalize
    # repeating the same heading, which otherwise favours skipping from
    # the end of one short fragment back to the far end of the next.
    d=math.dist(a[:2],b[:2]);turn=abs(math.remainder(b[2]-a[2],2*math.pi))
    if zigzag:
        return d/v + (math.pi-turn)/w
    return d/v+turn/w*.15


def orient_runs(runs,side,start,v,w,scan_safe):
    """Two-state DP minimizes local connector proxy for the fixed phase order."""
    options=[[pair for pair in r.poses(side) if scan_safe(*pair)] for r in runs]
    if any(not o for o in options):return None,math.inf
    costs=[edge_cost(start,a,v,w) for a,b in options[0]];parents=[]
    for index,(prev,cur) in enumerate(zip(options,options[1:]),1):
        # Give priority to the outbound zigzag ending at the rightmost
        # upward lane, even if an odd parity requires one adjustment later.
        outbound=runs[index].phase in ('entry-right','right-turn')
        def cost(j,b0,a):
            same=abs(math.remainder(b0[2]-a[2],2*math.pi))<1e-6
            return costs[j]+edge_cost(b0,a,v,w,zigzag=True)+(1000. if outbound and same else 0.)
        choices=[min((cost(j,b0,a),j) for j,(a0,b0) in enumerate(prev)) for a,b in cur]
        costs=[c for c,j in choices];parents.append([j for c,j in choices])
    score,j=min((c+edge_cost(options[-1][j][1],start,v,w),j) for j,c in enumerate(costs))
    ids=[j]
    for par in reversed(parents):ids.append(par[ids[-1]])
    pairs=[o[j] for o,j in zip(options,reversed(ids))]
    return list(zip(runs,pairs)),score
