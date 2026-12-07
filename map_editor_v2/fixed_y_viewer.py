"""Nine-stage exact-spacing longitudinal sweep viewer; no robot I/O."""
import json
import math
import numpy as np
import matplotlib.pyplot as plt
from matplotlib.patches import Polygon
from matplotlib.widgets import Slider, Button
from fixed_y_sweep import plan, SPACING
from transit_clearance import transit_floor_for

TITLES = ['Map and footprint','Conservative safe centres','Exact 0.168 m lattice','Safe longitudinal segments','Ordered circuit / scan visit order','Skipped segments','Checked scans and smoothed transit','Nominal camera coverage','Final route and coverage']


def run(fr,floor,start,data,spacing,args):
    strict=getattr(args,'strict_connectors',False)
    tf=transit_floor_for(floor,data,strict)
    print(f'Fixed Y: scan margin {floor.margin:.3f} m, transit margin {tf.margin:.3f} m; relaxed transit={not strict}',flush=True)
    result=plan(fr,floor,start,data['view'],v=args.speed,w=args.omega,smooth=not args.raw_connectors,turn_radius=args.turn_radius,transit_floor=tf,relaxed_transit=not strict,visit_policy=getattr(args,'visit_policy','circuit'))
    stats=result['stats'];print(json.dumps(stats,indent=2),flush=True)
    fig,ax=plt.subplots(figsize=(10.5,8));fig.subplots_adjust(left=.09,right=.72,bottom=.19,top=.91)
    side=fig.text(.74,.85,'',va='top',fontsize=10,linespacing=1.4)
    extent=[floor.origin[0],floor.origin[0]+floor.free.shape[1]*floor.resolution,floor.origin[1],floor.origin[1]+floor.free.shape[0]*floor.resolution]
    def mask(m,color,alpha):
        from matplotlib.colors import to_rgb
        img=np.zeros((*m.shape,4));img[m]=(*to_rgb(color),alpha)
        ax.imshow(img,origin='lower',extent=extent,interpolation='nearest',zorder=1)
    def path(points,color,style='-',width=1.5):
        if len(points):
            a=np.asarray(points);ax.plot(a[:,0],a[:,1],style,color=color,lw=width,zorder=4)
    def render(value):
        stage=int(value);ax.clear()
        ax.add_patch(Polygon(floor.boundary,closed=True,facecolor='#f4f2ed',edgecolor='#343942'))
        if stage>=2 and stage<=7:mask(floor.local_turn_free,'#7eb894',.48)
        if stage>=8:
            mask(result['target'] & ~result['observed'],'#e4b17b',.65);mask(result['observed'],'#79c5a4',.7)
        for poly in floor.obstacles:ax.add_patch(Polygon(poly,closed=True,color='#343942',zorder=3))
        if stage==3:
            for x,_ in result['lattice']:ax.axvline(x,color='#6583ab',ls='--',lw=1)
        if stage in (4,5,6):
            for x,runs in result['lattice']:
                for lo,hi in runs:path([(x,lo),(x,hi)],'#8ba2bf',width=2)
        if stage>=5:
            for i,(a,b) in enumerate(result['scans'],1):
                path([a,b],'#245d9e',width=2)
                if stage in (5,7):ax.annotate(str(i),xy=a[:2],xytext=(4,4),textcoords='offset points',fontsize=7,color='#245d9e',zorder=7)
                if stage<=7:ax.annotate('',xy=b[:2],xytext=a[:2],arrowprops=dict(arrowstyle='->',color='#245d9e',lw=1),zorder=5)
        if stage==6:
            for a,b,_ in result['skipped']:path([a,b],'#b34a41','--',2)
        if stage==7 and stats['smoothing']:
            for points in result['raw_joins']:path(points,'#8993a1',':',.9)
        if stage>=7:
            for points in result['joins']:path(points,'#d78a34','-',1.8)
            if result['return_join']:path(result['return_join'],'#8856a7','--',2)
        if stage>=5 and result['entry_pose'] is not None:
            ex,ey,_=result['entry_pose'];ax.scatter(ex,ey,color='#19734f',marker='D',s=38,zorder=9)
            ax.annotate('Entry',xy=(ex,ey),xytext=(7,-12),textcoords='offset points',fontsize=8,color='#19734f',zorder=9)
        if stage==9:path([start,*result['route']],'#586779','--',.8)
        x,y,yaw=start;c,s=math.cos(yaw),math.sin(yaw);R=np.array([[c,-s],[s,c]])
        ax.add_patch(Polygon(np.asarray(floor.footprint)@R.T+[x,y],closed=True,facecolor='#3176b9',alpha=.45,zorder=6))
        ax.scatter(x,y,color='#194b8e',s=24,zorder=7)
        if stage==1:
            x0,x1,y0,y1=data['view'];poly=np.array([[x0,y0],[x1,y0],[x1,y1],[x0,y1]])@R.T+[x,y]
            ax.add_patch(Polygon(poly,closed=True,fill=False,edgecolor='#087b5b',ls=':',lw=2))
        ax.set(xlim=extent[:2],ylim=extent[2:],aspect='equal',xlabel='X (m)',ylabel='Y (m)',title=f'{stage}. {TITLES[stage-1]} | Fixed Y')
        side.set_text(f"Scan axis: Y (+/- 90 deg)\nExact spacing: {SPACING:.3f} m\nGlobal centred lattice\nPolicy: {stats['visit_policy']}\nNo extra/repair lines\nTransit: {'heading-aware' if stats['relaxed_transit'] else 'strict'}\nMargins: scan {stats['scan_margin_m']:.3f} m / transit {stats['transit_margin_m']:.3f} m\n\nLattice lines: {stats['lattice_lines']}\nUsable lines: {stats['usable_lines']}\nVisited lines: {stats['visited_lines']}\nScan segments: {stats['scan_segments']}\nSkipped segments: {stats['skipped_segments']}\nSame-lane gap joins: {stats['same_lane_joins']}\nReturn to start: {stats['returned_to_start']}\nA* calls: {stats['astar_calls']}\nRounded arcs: {stats['rounded_arcs']}\nRaw joins: {stats['connector_kinds'].get('raw',0)}\n\nCoverage: {stats['coverage_pct']:.1f}%\nRemaining: {stats['remaining_cells']:,}\nDistance: {stats['distance_m']:.2f} m\nRotation: {math.degrees(stats['rotation_rad']):.0f} deg\nEstimated: {stats['estimated_s']:.1f} s\n\nBlue: longitudinal scan\nOrange: final transit\nGray dotted: original transit\nGreen diamond: entry\nPurple dashed: final return\nGreen: observed\nTan: unobserved\nRed: rejected segments")
        fig.canvas.draw_idle()
    slider=Slider(fig.add_axes([.14,.12,.65,.03]),'Stage',1,9,valinit=args.stage,valstep=1);slider.on_changed(render)
    prev=Button(fig.add_axes([.23,.045,.16,.055]),'Previous');nxt=Button(fig.add_axes([.48,.045,.16,.055]),'Next')
    prev.on_clicked(lambda _:slider.set_val(max(1,int(slider.val)-1)));nxt.on_clicked(lambda _:slider.set_val(min(9,int(slider.val)+1)))
    render(args.stage)
    if args.export:
        args.export.mkdir(parents=True,exist_ok=True)
        for i in range(1,10):render(i);fig.savefig(args.export/f'{i:02d}.png',dpi=150)
        (args.export/'fixed_y_summary.json').write_text(json.dumps(stats,indent=2)+'\n');plt.close(fig)
    else:plt.show()
