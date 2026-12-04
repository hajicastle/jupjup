"""Live, stepwise nominal coverage simulation (no robot I/O)."""
import json
import matplotlib.pyplot as plt
from matplotlib.colors import ListedColormap
from matplotlib.patches import Polygon
from matplotlib.widgets import Button, Slider
import numpy as np
from online_sweep import OnlineSweep


def run(fr,floor,start,data,spacing,args):
    sim=OnlineSweep(fr,floor,start,data['view'],spacing,axis=args.axis,v=args.speed,w=args.omega,
                    repair_limit=args.repair_limit)
    print('Online mode: no complete path precomputed. Observations are simulated.',flush=True)
    if args.export:
        # Headless final snapshot; the same incremental engine runs to completion.
        while not sim.done:sim.step()
    fig,ax=plt.subplots(figsize=(10.5,8));fig.subplots_adjust(left=.09,right=.72,bottom=.19,top=.91)
    side=fig.text(.74,.85,'',va='top',fontsize=10,linespacing=1.4)
    extent=[floor.origin[0],floor.origin[0]+floor.free.shape[1]*floor.resolution,
            floor.origin[1],floor.origin[1]+floor.free.shape[0]*floor.resolution]
    cmap=ListedColormap(['#343942','#f5dcb4','#d7a56b','#8ac7ad'])
    status={'running':False,'reported':False}
    def render():
        ax.clear()
        image=np.zeros(sim.target.shape,np.uint8);image[sim.target]=1
        image[sim.target & ~floor.free]=2;image[sim.observed]=3
        ax.imshow(image,origin='lower',extent=extent,cmap=cmap,vmin=0,vmax=3,interpolation='nearest')
        for obstacle in floor.obstacles:ax.add_patch(Polygon(obstacle,closed=True,color='#343942',zorder=3))
        for kind,color,style in [('scan','#2a6da9','-'),('transit','#de8428','--'),('repair','#8650a6','--')]:
            segments=[(a,b) for a,b,k in sim.segments if k==kind]
            if segments:
                from matplotlib.collections import LineCollection
                ax.add_collection(LineCollection([[a[:2],b[:2]] for a,b in segments],colors=color,linestyles=style,linewidths=1.6,zorder=4))
        x,y,yaw=sim.pose;c,s=np.cos(yaw),np.sin(yaw);R=np.array([[c,-s],[s,c]])
        ax.add_patch(Polygon(np.asarray(floor.footprint)@R.T+[x,y],closed=True,facecolor='#3176b9',alpha=.45,edgecolor='#15436b',zorder=5))
        x0,x1,y0,y1=sim.view
        ax.add_patch(Polygon(np.array([[x0,y0],[x1,y0],[x1,y1],[x0,y1]])@R.T+[x,y],closed=True,fill=False,edgecolor='#087b5b',ls=':',lw=2,zorder=6))
        ax.set(xlim=extent[:2],ylim=extent[2:],aspect='equal',xlabel='X (m)',ylabel='Y (m)',title='7. Online axis-locked sweep + A*')
        m=sim.summary();axes=', '.join(f'{i}:{a}' for i,a in m['region_axes'].items()) or 'not chosen yet'
        import textwrap
        msg='\n'.join(textwrap.wrap(sim.message,34))
        side.set_text(f"{sim.outcome.upper()} / {sim.phase}\n{msg}\n\nCoverage: {m['coverage_pct']:.1f}%\nObserved: {m['observed_cells']:,}\nRemaining: {m['remaining_cells']:,}\nA* calls: {m['astar_calls']}\nSkipped strips: {m['skipped_strips']}\nFailed: {m['failed_connections_or_scans']}\nRepair decisions: {m['repair_attempts']}\nAxes: {axes}\nDistance: {m['distance_m']:.2f} m\nRotation: {np.degrees(m['rotation_rad']):.0f} deg\nEstimated: {m['estimated_s']:.1f} s\n\nGreen: observed\nTan: unobserved\nBrown: unobserved, unsafe centre\nBlue: scans\nOrange: transit\nPurple: residual repair\nDotted: nominal view")
        fig.canvas.draw_idle()
        if sim.done and not status['reported']:
            print(json.dumps(m,indent=2),flush=True);status['reported']=True
    def advance():
        if not sim.done:sim.step()
        render()
        if sim.done:status['running']=False;timer.stop()
    def tick():
        if status['running']:advance()
    timer=fig.canvas.new_timer(interval=120);timer.add_callback(tick)
    def play(_):
        if not sim.done:status['running']=True;timer.start()
    def pause(_):status['running']=False;timer.stop()
    def one(_):pause(None);advance()
    buttons=[]
    for x,label,cb in [(.12,'Run',play),(.28,'Pause',pause),(.44,'Step',one)]:
        b=Button(fig.add_axes([x,.07,.13,.055]),label);b.on_clicked(cb);buttons.append(b)
    slider=Slider(fig.add_axes([.64,.087,.23,.026]),'Delay ms',20,1000,valinit=120,valstep=20)
    slider.on_changed(lambda val:setattr(timer,'interval',int(val)))
    fig.canvas.mpl_connect('close_event',lambda _:timer.stop())
    render()
    if args.export:
        args.export.mkdir(parents=True,exist_ok=True);fig.savefig(args.export/'online_final.png',dpi=150)
        (args.export/'online_summary.json').write_text(json.dumps(sim.summary(),indent=2)+'\n');plt.close(fig)
    else:plt.show()
