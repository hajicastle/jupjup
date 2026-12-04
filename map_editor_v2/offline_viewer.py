"""Nine-stage viewer for offline camera coverage planning."""
import json
import math
import textwrap
import numpy as np
import matplotlib.pyplot as plt
from matplotlib.patches import Polygon
from matplotlib.collections import LineCollection
from matplotlib.widgets import Button, Slider
from offline_cover import plan

STAGES=[('1. Map','Floor and obstacles. Robot shown at the supplied/demo start.'),
        ('2. Safe candidate positions','Conservative full-turn connected space, sampled candidate centres.'),
        ('3. Candidate headings','Discrete orientations at one sampled location.'),
        ('4. Visibility and occlusion','One candidate camera footprint and visible floor cells.'),
        ('5. Candidate visibility union','All possible nominal views in the sampled candidate set.'),
        ('6. Greedy set cover','Select the largest uncovered cell set repeatedly. Move Item slider to replay.'),
        ('7. Initial visit order','Nearest-neighbour order; straight lines are only cost estimates, not drive paths.'),
        ('8. Optimized order + checked A*','2-opt improves nominal order. Actual safe connections are checked separately.'),
        ('9. Final simulated coverage','Observed during checked transit and at reached viewpoints; no real camera evidence.')]


def run(fr,floor,start,data,spacing,args):
    view=data['view'];headings=args.view_headings
    print('Offline camera set cover + open TSP: precomputing visibility and route...',flush=True)
    t=plan(fr,floor,start,view,step=args.viewpoint_step,headings=headings,v=args.speed,w=args.omega,progress=lambda s:print(s,flush=True))
    stats=t['stats'];print(json.dumps(stats,indent=2),flush=True)
    cs=t['candidates'];selected=t['selected'];positions=t['positions'];target=t['target']
    fig,ax=plt.subplots(figsize=(11,8.2));fig.subplots_adjust(left=.08,right=.72,bottom=.23,top=.90)
    side=fig.text(.74,.85,'',va='top',fontsize=10,linespacing=1.4)
    extent=[floor.origin[0],floor.origin[0]+floor.free.shape[1]*floor.resolution,floor.origin[1],floor.origin[1]+floor.free.shape[0]*floor.resolution]
    state={'stage':args.stage,'item':1};maxitem=max(2,len(cs),len(selected),len(positions))
    def mask(m,color,alpha=.65):
        from matplotlib.colors import to_rgb
        rgba=np.zeros((*m.shape,4));rgba[m]=(*to_rgb(color),alpha)
        ax.imshow(rgba,extent=extent,origin='lower',interpolation='nearest',zorder=1)
    def arrow(p,color='#215e99',scale=.12):
        ax.arrow(p[0],p[1],scale*math.cos(p[2]),scale*math.sin(p[2]),head_width=scale*.23,length_includes_head=True,color=color,zorder=6)
    def viewbox(p):
        x0,x1,y0,y1=view;c,s=math.cos(p[2]),math.sin(p[2]);R=np.array([[c,-s],[s,c]])
        poly=np.array([[x0,y0],[x1,y0],[x1,y1],[x0,y1]])@R.T+p[:2]
        ax.add_patch(Polygon(poly,closed=True,fill=False,edgecolor='#087b5b',ls='--',lw=2,zorder=5))
        arrow(p,scale=.18)
    def draw_order(order,color,ls='--'):
        points=np.asarray([start,*[cs[i].pose for i in order]],float)
        ax.plot(points[:,0],points[:,1],ls,color=color,lw=1.4,zorder=4)
        for n,i in enumerate(order,1):
            p=cs[i].pose;arrow(p,color,.09)
            if len(order)<=100:ax.annotate(str(n),p[:2],fontsize=7,color=color,zorder=7)
    def draw_legs():
        for i,pts,n in t['legs']:
            a=np.asarray(pts,float);ax.plot(a[:,0],a[:,1],'-' if n==0 else '--',color='#2a6da9' if n==0 else '#d97724',lw=1.6,zorder=4)
            arrow(cs[i].pose,'#215e99',.08)
        if t['failed']:
            p=np.array([cs[i].pose for i in t['failed']]);ax.scatter(p[:,0],p[:,1],marker='x',color='#ba3030',zorder=7)
    def render():
        stage=state['stage'];item=state['item'];ax.clear()
        ax.add_patch(Polygon(floor.boundary,closed=True,facecolor='#faf6ed',edgecolor='#333333',zorder=0))
        for ob in floor.obstacles:ax.add_patch(Polygon(ob,closed=True,color='#343942',zorder=3))
        ax.set(xlim=extent[:2],ylim=extent[2:],aspect='equal',xlabel='X (m)',ylabel='Y (m)',title=STAGES[stage-1][0]+' | offline camera planner')
        detail=STAGES[stage-1][1]+'\n\n'
        if stage==1:
            c,s=math.cos(start[2]),math.sin(start[2]);R=np.array([[c,-s],[s,c]])
            ax.add_patch(Polygon(np.asarray(floor.footprint)@R.T+start[:2],closed=True,facecolor='#7ab3d9',edgecolor='#215e99',alpha=.6,zorder=5));viewbox(start)
            detail+=f'Start: {np.round(start,3)}\nGrid: {floor.resolution:.3f} m\nView: {view}'
        elif stage==2:
            mask(t['safe_mask'],'#89b7d6');ax.scatter(positions[:,0],positions[:,1],s=10,color='#215e99',zorder=4)
            detail+=f'Positions: {len(positions)}\nNominal spacing: {args.viewpoint_step:.2f} m'
        elif stage==3:
            mask(t['safe_mask'],'#89b7d6',.35);i=min(item,len(positions))-1;p=positions[i];ax.scatter(*p,color='#215e99',zorder=5)
            for h in range(headings):arrow([*p,h*2*math.pi/headings],scale=.22)
            detail+=f'Position {i+1}/{len(positions)}\nHeadings: {headings}\nNonempty views: {len(cs)}'
        elif stage==4 and cs:
            i=min(item,len(cs))-1;c=cs[i];m=np.zeros_like(target);m.flat[c.cells]=True;mask(m,'#65bd91');viewbox(c.pose)
            detail+=f'Candidate {i+1}/{len(cs)}\nPose: {np.round(c.pose,3)}\nVisible cells: {len(c.cells)}\nArea: {len(c.cells)*floor.resolution**2:.3f} m²'
        elif stage==5:
            mask(target & ~t['union'],'#e5b075');mask(t['union'],'#65bd91');detail+=f"Candidate union: {stats['candidate_cover_pct']:.2f}%\nNot covered by sampled views: {int((target&~t['union']).sum())} cells\nNot proof of physical impossibility."
        elif stage==6:
            n=min(item,len(selected));m=t['initial'].copy()
            for i in selected[:n]:m.flat[cs[i].cells]=True;arrow(cs[i].pose,scale=.08)
            mask(m,'#65bd91')
            if n:viewbox(cs[selected[n-1]].pose)
            detail+=f'Selected {n}/{len(selected)}\nCoverage: {100*m.sum()/max(1,target.sum()):.2f}%\nLast gain: {t["gains"][n-1] if n else 0} cells'
        elif stage==7:
            mask(t['planned'],'#65bd91',.28);draw_order(t['nn'],'#8271a8');detail+=f"Views: {len(selected)}\nNominal NN cost: {stats['nominal_nn_s']:.1f} s\nNot collision checked."
        elif stage==8:
            mask(t['planned'],'#65bd91',.28);draw_legs();detail+=f"NN estimate: {stats['nominal_nn_s']:.1f} s\n2-opt estimate: {stats['nominal_2opt_s']:.1f} s\nActual checked route estimate: {stats['estimated_s']:.1f} s\nA* calls: {stats['astar_calls']}\nFailed views: {stats['failed_views']}\nBlue: direct\nOrange dashed: A*"
        elif stage==9:
            mask(target & ~t['observed'],'#e5b075');mask(t['observed'],'#65bd91');draw_legs();detail+=f"Outcome: {stats['outcome']}\nObserved: {stats['coverage_pct']:.2f}%\nRemaining: {stats['remaining_cells']} cells\nVisited: {stats['visited_views']}/{len(selected)}\nDistance: {stats['distance_m']:.2f} m\nRotation: {math.degrees(stats['rotation_rad']):.0f} deg\nEstimated: {stats['estimated_s']:.1f} s"
        ax.scatter(*start[:2],marker='*',s=110,color='#1d2939',zorder=8)
        side.set_text('\n'.join(textwrap.fill(x,32) for x in detail.splitlines()));fig.canvas.draw_idle()
    slider=Slider(fig.add_axes([.16,.16,.69,.025]),'Stage',1,9,valinit=args.stage,valstep=1)
    item=Slider(fig.add_axes([.16,.115,.69,.025]),'Item',1,maxitem,valinit=1,valstep=1)
    slider.on_changed(lambda v:(state.update(stage=int(v)),render()))
    item.on_changed(lambda v:(state.update(item=int(v)),render()))
    buttons=[]
    for x,label,cb in [(.14,'Previous',lambda _:slider.set_val(max(1,state['stage']-1))),(.31,'Next',lambda _:slider.set_val(min(9,state['stage']+1))),(.48,'Item -',lambda _:item.set_val(max(1,state['item']-1))),(.65,'Item +',lambda _:item.set_val(min(maxitem,state['item']+1)))]:
        b=Button(fig.add_axes([x,.045,.14,.045]),label);b.on_clicked(cb);buttons.append(b)
    fig.canvas.mpl_connect('key_press_event',lambda e:slider.set_val(max(1,min(9,state['stage']+(1 if e.key=='right' else -1)))) if e.key in ('left','right') else None)
    render()
    if args.export:
        args.export.mkdir(parents=True,exist_ok=True)
        for n in range(1,10):
            if n==6:item.set_val(max(1,len(selected)))
            slider.set_val(n);fig.savefig(args.export/f'{n:02d}.png',dpi=150)
        (args.export/'offline_summary.json').write_text(json.dumps(stats,indent=2)+'\n');plt.close(fig)
    else:plt.show()
