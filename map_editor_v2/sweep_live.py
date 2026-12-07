"""Interactive stages of the existing fixed sweep planner; no ROS or MuJoCo."""
import argparse
import json
import math
import sys
from pathlib import Path
import numpy as np
import matplotlib.pyplot as plt
from matplotlib.patches import Polygon, Circle
from matplotlib.widgets import Button, Slider
from trace_plan import record_plan
import bcd_sweep as bcd
import axis_sweep

ROOT=Path(__file__).resolve().parent
STAGES=[('1. Original map','Original boundary, central bin and resolved robot footprint.'),
        ('2. Grid','Cell centres of the original occupancy grid. Each cell is 2 cm in the default map.'),
        ('3. Heading-safe vs full-turn','Blue: safe in at least one of 8 headings. Green: conservative full-turn mask used by the sweep.'),
        ('4. Connected components','Four-neighbour connectivity splits the full-turn mask into independent regions.'),
        ('5. Eight sweep patterns','Inspect X/Y axis, row direction and first strip direction for one component.'),
        ('6. Entry selection','Candidate strip starts and the actual selected safe connector from the preceding pose.'),
        ('7. A* joins and cost','Selected strips (blue), actual checked path (orange), and entry connector (purple).'),
        ('8. Component order and return','Actual chosen component paths, numbered in visit order; return leg in purple.'),
        ('9. Final grey dashed path','Original planner output, including corner waypoints and optional return leg.')]
COLORS=['#4579ba','#e29a48','#44996d','#a46abc','#cf6262','#679da8','#999d4e','#576779']


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--map-json',type=Path,default=ROOT/'map.json')
    parser.add_argument('--original-dir',type=Path,default=ROOT.parent/'sweep_visualizer',help='Existing sweep_visualizer folder with imported original/ source')
    parser.add_argument('--start',nargs=3,type=float,metavar=('X','Y','YAW_DEG'))
    parser.add_argument('--export',type=Path,help='Export all nine stages as PNG files instead of opening GUI')
    parser.add_argument('--stage',type=int,choices=range(1,10),default=7)
    parser.add_argument('--algorithm',choices=('fixed-y','online','offline','legacy','bcd','axis','compare'),default='fixed-y',help='fixed-y: exact 0.168 m Y lanes without repairs; offline: camera set cover + TSP; online: incremental coverage; axis: fixed scan axis; compare: axis versus legacy')
    parser.add_argument('--axis',choices=('auto','x','y'),default='auto',help='Force scan axis in online/axis/compare modes')
    parser.add_argument('--speed',type=float,default=.09,help='Nominal speed for BCD and metrics (m/s)')
    parser.add_argument('--omega',type=float,default=.15,help='Nominal turn speed for BCD and metrics (rad/s)')
    parser.add_argument('--switch-penalty',type=float,default=5.,help='Seconds per region-to-region axis change')
    parser.add_argument('--overlap-penalty',type=float,default=10.,help='Seconds per m^2 of overlapping nominal strip bands')
    parser.add_argument('--repair-limit',type=int,default=120,help='Maximum online residual-view decisions')
    parser.add_argument('--viewpoint-step',type=float,default=.12,help='Offline viewpoint position sampling spacing in metres')
    parser.add_argument('--view-headings',type=int,choices=(4,8,16),default=8,help='Offline candidate headings per position')
    parser.add_argument('--visit-policy',choices=('circuit','nearest'),default='circuit',help='Fixed-Y: ordered right/up/left/return circuit (default) or previous nearest-fragment order')
    parser.add_argument('--strict-connectors',action='store_true',help='Fixed-Y: retain scan navigation reserve and original A* connector priority')
    parser.add_argument('--raw-connectors',action='store_true',help='Fixed-Y: disable connector smoothing for comparison')
    parser.add_argument('--turn-radius',type=float,default=.20,help='Fixed-Y: preferred fillet radius in metres (adaptive, not a minimum)')
    args=parser.parse_args()
    if not math.isfinite(args.turn_radius) or args.turn_radius<=0:parser.error('Turn radius must be positive')
    if not math.isfinite(args.viewpoint_step) or args.viewpoint_step<=0:parser.error('Viewpoint step must be positive')
    if args.repair_limit<0:parser.error('Repair limit must be nonnegative')
    if not all(math.isfinite(x) and x>0 for x in (args.speed,args.omega)) or not all(math.isfinite(x) and x>=0 for x in (args.switch_penalty,args.overlap_penalty)):parser.error('Invalid speed or penalty')
    if not (args.original_dir/'original'/'fixed_route.py').is_file():parser.error('Run the old sweep_visualizer import_original.py first.')
    sys.path.insert(0,str(args.original_dir.resolve()))
    from original import fixed_route as fr
    from original.footprint_map import FootprintMap
    if not args.map_json.is_file():parser.error('Save a laptop map in the editor first.')
    data=json.loads(args.map_json.read_text())
    print('Map snapshot:',args.map_json.resolve(),flush=True)
    floor=FootprintMap(data['boundary'],data['obstacles'],data['resolution_m'],data['footprint_base_xy_m'],data['margin_m'],axle_offset=data['axle_offset'])
    floor.prepare_local_search()
    start=data.get('start')
    if args.start:
        start=[*args.start[:2],math.radians(args.start[2])]
        data['start_source']='user_supplied_map_pose'
    if start is None:
        # Select a safe demonstrative pose, explicitly not the measured ArUco start.
        choices=floor.xy[floor.local_turn_free]
        if not len(choices):parser.error('No full-turn cells in original geometry.')
        pos=choices[np.argmin(np.linalg.norm(choices-np.array([-.65,-.65]),axis=1))]
        start=[*map(float,pos),0.]
        data['start_source']='safe_example'
        print('Using safe example start (not actual ArUco pose):',start)
    if not floor.safe(start):parser.error('Start pose is not footprint-safe. Choose another --start X Y YAW_DEG.')
    spacing=max(.08,(data['view'][3]-data['view'][2])*(1-data['overlap']))
    if args.algorithm=='fixed-y':
        from fixed_y_viewer import run
        return run(fr,floor,start,data,spacing,args)
    if args.algorithm=='offline':
        from offline_viewer import run
        return run(fr,floor,start,data,spacing,args)
    if args.algorithm=='online':
        from online_viewer import run
        return run(fr,floor,start,data,spacing,args)
    stride=max(1,round(spacing/floor.resolution))
    is_bcd=args.algorithm!='legacy'  # both axis-locked viewers share rendering
    use_axis=args.algorithm in ('axis','compare')
    mode='axis' if use_axis else args.algorithm
    stages=list(STAGES)
    if is_bcd:
        stages[3]=('4. BCD regions','Split at scanline branch/merge events; each colored region chooses one scan axis.')
        stages[5]=('6. Axis and entry selection','Compare 8 complete patterns. Lock the selected X or Y axis for this region.')
        stages[6]=('7. Axis-locked sweep and A* joins','Blue: scan strips. Orange dashed: transit joins. Purple: entry. Transit is not a scan.')
        stages[7]=('8. Region order and return','Greedy nearest reachable region; one scan axis per region; checked return if possible.')
    if use_axis:
        stages[3]=('4. Connected regions','Original four-neighbour connected components; no BCD splits.')
        stages[5]=('6. Axis and entry selection','Rank patterns cheaply, then check in order; first feasible axis is locked.')
    print(f'Computing {args.algorithm} route...',flush=True)
    if use_axis:
        trace=axis_sweep.plan(fr,floor,start,spacing,v=args.speed,w=args.omega,switch_s=args.switch_penalty,overlap_s_m2=args.overlap_penalty,axis=args.axis,progress=lambda msg:print(msg,flush=True))
        masks=trace['masks'];groups=masks
    elif is_bcd:
        trace=bcd.plan(fr,floor,start,spacing,v=args.speed,w=args.omega,switch_s=args.switch_penalty,overlap_s_m2=args.overlap_penalty)
        masks=trace['masks'];groups=masks
    else:
        groups=fr.components4(floor.local_turn_free)
        masks=[]
        for group in groups:
            m=np.zeros_like(floor.free); yy,xx=zip(*group);m[yy,xx]=True;masks.append(m)
        trace=record_plan(fr,floor,start,spacing)
    result=trace['result']; selected=trace['selected']; closing=trace['closing']
    def describe(t):
        r=t['result'];m=bcd.metrics(start,r,args.speed,args.omega)
        m.update(regions=r.components,visited=r.connected_components,omitted_cells=r.omitted_cells,closed=r.closed_loop)
        if 'masks' in t:
            axes=[o['axis'] for _,o in t['selected']]
            m.update(axis_switches=sum(a!=b for a,b in zip(axes,axes[1:])),within_region_switches=0,nominal_band_overlap_m2=sum(o['band_overlap_m2'] for _,o in t['selected']))
        return m
    stats=describe(trace);comparison=None
    if args.algorithm=='compare':
        try:comparison=describe(record_plan(fr,floor,start,spacing))
        except RuntimeError as exc:print('Legacy route unavailable:',exc,flush=True)
    print(json.dumps({mode:stats,**({'legacy':comparison} if comparison else {})},indent=2),flush=True)
    print(f'{len(result)} waypoints | {result.length_m:.3f} m | closed={result.closed_loop} | regions={result.connected_components}/{result.components}',flush=True)
    strip_fn=bcd.variant_strips if is_bcd else fr.sweep_stations
    fig,ax=plt.subplots(figsize=(10.5,8.2));fig.subplots_adjust(left=.09,right=.73,bottom=.22,top=.89)
    state={'stage':args.stage-1,'component':0,'pattern':0}
    extent=[floor.origin[0],floor.origin[0]+floor.free.shape[1]*floor.resolution,floor.origin[1],floor.origin[1]+floor.free.shape[0]*floor.resolution]
    def mask(m,color,alpha=.48):
        import matplotlib.colors as mc
        rgba=np.zeros((*m.shape,4));rgba[m]=(*mc.to_rgb(color),alpha)
        ax.imshow(rgba,origin='lower',extent=extent,interpolation='nearest',zorder=1)
    def path(points,color,style='-',width=1.6,markers=False):
        if not len(points):return
        a=np.asarray(points,float)
        ax.plot(a[:,0],a[:,1],style,color=color,lw=width,marker='o' if markers else None,ms=3,zorder=4)
    def strips_plot(strips,color):
        for strip in strips:
            pts=[floor.xy[c] for c in strip];path(pts,color,markers=True,width=2)
            if len(pts)>1:ax.annotate('',xy=pts[-1],xytext=pts[0],arrowprops=dict(arrowstyle='->',color=color,lw=1),zorder=5)
    def robot(p):
        c,s=math.cos(p[2]),math.sin(p[2]);rotation=np.array([[c,-s],[s,c]])
        poly=np.asarray(floor.footprint)@rotation.T+p[:2]
        ax.add_patch(Polygon(poly,closed=True,facecolor='#3577d2',alpha=.20,edgecolor='#194b8e',zorder=6))
        ax.scatter(*p[:2],color='#194b8e',s=40,zorder=7);ax.arrow(*p[:2],.18*c,.18*s,head_width=.05,color='#194b8e',length_includes_head=True,zorder=7)
    side=fig.text(.76,.83,'',va='top',fontsize=10,linespacing=1.5)
    def render():
        stage=state['stage'];ax.clear()
        ax.add_patch(Polygon(floor.boundary,closed=True,facecolor='#f6f7f8',edgecolor='#333333',zorder=0))
        for obstacle in floor.obstacles:ax.add_patch(Polygon(obstacle,closed=True,facecolor='#343942',edgecolor='#171b22',zorder=3))
        ax.set(xlim=(extent[0]-.08,extent[1]+.08),ylim=(extent[2]-.08,extent[3]+.08),aspect='equal',xlabel='x (m)',ylabel='y (m)')
        ax.set_title(stages[stage][0]+' | '+('Connected-region axis lock' if use_axis else 'BCD axis lock' if is_bcd else 'legacy'),fontsize=13,pad=12)
        detail=stages[stage][1];detail+='\n\n' # wrap below
        if stage==1:
            ax.scatter(floor.xy[...,0].ravel(),floor.xy[...,1].ravel(),s=.5,color='#8d99a5',alpha=.7)
            detail+=f'Grid: {floor.free.shape[1]} x {floor.free.shape[0]}\nResolution: {floor.resolution:.3f} m'
        elif stage==2:
            mask(floor.free,'#5186c4',.36);mask(floor.local_turn_free,'#45a26b',.85)
            radius=floor.envelope+2*math.hypot(*floor.axle_offset)+floor.margin+floor.resolution*(math.sqrt(2)+.25)
            ax.add_patch(Circle(start[:2],radius,fill=False,ls='--',color='#a35d24',zorder=5))
            detail+=f'Envelope: {floor.envelope:.3f} m\nFull-turn radius: {radius:.3f} m\nHeading-safe: {floor.free.sum()} cells\nFull-turn: {floor.local_turn_free.sum()} cells'
        elif stage>=3:
            for i,m in enumerate(masks):
                mask(m,COLORS[i%len(COLORS)],.30 if stage>=7 else .52)
                if stage==3:
                    xy=floor.xy[m].mean(axis=0);ax.text(*xy,str(i+1),ha='center',va='center',fontsize=13,weight='bold')
            detail+=f'Regions: {len(groups)}\nStrip spacing: {stride*floor.resolution:.2f} m\n'
            if stage==4:
                i=state['component']%len(masks);variant=state['pattern']%8
                axis=variant//4;rev=bool((variant//2)%2);sign=1 if variant%2==0 else -1
                strips=strip_fn(masks[i],stride,axis,rev,sign)
                strips_plot(strips,'#2459a3')
                detail+=f'Component {i+1}\nPattern {variant+1}/8\nAxis: {"Y" if axis else "X"}\nReverse rows: {rev}\nFirst sign: {sign:+d}\nStrips: {len(strips)}'
            elif stage in (5,6):
                if selected:
                    i=state['component']%len(selected);item,option=selected[i];p=item['pose']
                    if stage==5:
                        variants=[strip_fn(item['mask'],stride,axis,rev,sign) for axis in (0,1) for rev in (False,True) for sign in (1,-1)]
                        starts=list(dict.fromkeys(v[0][0] for v in variants if v)) if is_bcd else list(dict.fromkeys(strip[0] for v in variants for strip in v))
                        pts=np.array([floor.xy[c] for c in starts]);ax.scatter(pts[:,0],pts[:,1],s=18,facecolors='none',edgecolors='#ca8c20',zorder=4)
                        ax.scatter(*floor.xy[option['start_cell']],s=75,marker='D',color='#b47a17',zorder=6)
                        path([p,*option['connector']],'#8650a6',width=2.5,markers=True)
                        detail+=f'Selected visit {i+1}/{len(selected)}\nCandidate entries: {len(starts)}\nChosen: {floor.xy[option["start_cell"]].round(2)}'
                    else:
                        strips_plot(option['strips'],'#2a6da9')
                        if is_bcd:
                            for join in option['joins']:path(join,'#de8428','--',width=2,markers=True)
                        else:path([p,*option['piece']],'#de8428',width=2,markers=True)
                        path([p,*option['connector']],'#8650a6',width=3)
                        costs=sorted(o['cost'] for o in item['options'])
                        detail+=f'Selected visit {i+1}/{len(selected)}\nFeasible-entry variants: {len(costs)}\nChosen cost: {option["cost"]:.2f} s\nCandidate costs:\n'+', '.join(f'{v:.1f}' for v in costs[:12])
                    if use_axis:
                        detail+=f'\nRanked: {item["ranked_candidates"]}; checked: {item["attempted"]}'
                    if is_bcd:
                        detail+=f'\nRegion {item["region"]+1}\nLocked axis: {"Y" if option["axis"] else "X"}\nScan axis changes: 0'
                    robot(p)
            elif stage==7:
                for i,(item,option) in enumerate(selected):
                    path([item['pose'],*option['piece']],COLORS[i%len(COLORS)],width=2,markers=True)
                    ax.annotate(str(i+1)+((' Y' if option['axis'] else ' X') if is_bcd else ''),floor.xy[option['start_cell']],fontsize=12,weight='bold',zorder=7)
                if closing and selected:path([selected[-1][1]['piece'][-1],*closing],'#8650a6',width=2.4,markers=True)
                detail+=f'Visited: {result.connected_components}\nOmitted cells: {result.omitted_cells}\nClosed: {result.closed_loop}'
            elif stage==8:
                path([start,*result],'#737b86','--',2,True)
                detail+=f'Waypoints: {len(result)}\nLength: {result.length_m:.3f} m\nClosed: {result.closed_loop}\nOmitted cells: {result.omitted_cells}'
        if stage==8:
            detail+=f'\nRotation: {math.degrees(stats["rotation_rad"]):.0f} deg\nEst. time: {stats["estimated_s"]:.1f} s'
            if is_bcd:detail+=f'\nAxis changes between regions: {stats["axis_switches"]}\nWithin regions: 0'
            if comparison:detail+=f'\nLegacy: {comparison["distance_m"]:.2f} m, {math.degrees(comparison["rotation_rad"]):.0f} deg, {comparison["estimated_s"]:.1f} s\nLegacy omitted: {comparison["omitted_cells"]}'
        if stage not in (5,6) or not selected:robot(start)
        if stage==0:detail+=f'Footprint envelope: {floor.envelope:.3f} m\nStart: {np.round(start,3)}\nStart type: {data.get("start_source", "unknown")}\nPi map commit: {data.get("source_commit", "")[:8]}'
        import textwrap
        side.set_text('\n'.join(textwrap.fill(line,33) if line else '' for line in detail.splitlines()))
        fig.canvas.draw_idle()
    def step(delta):slider.set_val((state['stage']+delta)%len(STAGES)+1)
    def comp(delta):state['component']+=delta;render()
    def pat(delta):state['pattern']+=delta;render()
    buttons=[]
    for x,w,label,fn in [(.09,.12,'Previous',lambda e:step(-1)),(.22,.12,'Next',lambda e:step(1)),(.36,.14,'Component -',lambda e:comp(-1)),(.51,.14,'Component +',lambda e:comp(1)),(.66,.12,'Pattern -',lambda e:pat(-1)),(.79,.12,'Pattern +',lambda e:pat(1))]:
        button=Button(fig.add_axes([x,.075,w,.055]),label);button.on_clicked(fn);buttons.append(button)
    slider=Slider(fig.add_axes([.14,.155,.72,.025]),'Stage',1,9,valinit=args.stage,valstep=1)
    def on_slider(value):state['stage']=int(value)-1;render()
    slider.on_changed(on_slider)
    fig.canvas.mpl_connect('key_press_event',lambda e:step(1 if e.key=='right' else -1) if e.key in ('right','left') else None)
    if args.export:
        args.export.mkdir(parents=True,exist_ok=True)
        for i in range(len(STAGES)):
            slider.set_val(i+1);fig.savefig(args.export/f'{i+1:02d}.png',dpi=150)
        print('Exported stages to',args.export);plt.close(fig)
    else:render();plt.show()

if __name__=='__main__':main()
