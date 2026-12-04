#!/usr/bin/env python3
"""Desktop map editor; no ROS, no motor commands. Requires Tk and SSH."""
import argparse
import json
import math
from pathlib import Path
import shlex
import subprocess
import threading
import sys
import time
import tkinter as tk
from tkinter import ttk, messagebox, filedialog
from local_map import DEFAULT_MAP, read_saved, write_saved, bundle, resized
from camera_panel import CameraPanel

HELPER=Path(__file__).with_name('remote_map.py').read_text()

class Editor:
    def __init__(self, root, args):
        self.root=root; self.args=args; self.data=None; self.busy=False; self.sync=True; self.local_data=None; self.local_path=Path(args.local_map).expanduser().resolve()
        root.title('Capstone2 | Map Editor'); root.geometry('1450x820'); root.minsize(1100,720)
        root.columnconfigure(0,weight=1); root.rowconfigure(1,weight=1)
        bar=ttk.Frame(root,padding=12); bar.grid(row=0,column=0,sticky='ew'); bar.columnconfigure(1,weight=1)
        ttk.Label(bar,text='Pi5  SSH').grid(row=0,column=0,sticky='w')
        self.host=tk.StringVar(value=args.host); ttk.Entry(bar,textvariable=self.host).grid(row=0,column=1,sticky='ew',padx=8)
        self.load_btn=ttk.Button(bar,text='Load / Reload',command=self.load); self.load_btn.grid(row=0,column=2)
        panel=ttk.Frame(root,padding=(12,0,12,12)); panel.grid(row=1,column=0,sticky='nsew'); panel.columnconfigure(1,weight=1); panel.rowconfigure(0,weight=1)
        controls=ttk.Frame(panel,padding=(0,8,14,0)); controls.grid(row=0,column=0,sticky='nsw')
        self.vars=[tk.StringVar(value='2.50'),tk.StringVar(value='2.50')]; self.sliders=[]; self.entries=[]
        for i,(label,var) in enumerate(zip(('Width X (m)','Height Y (m)'),self.vars)):
            ttk.Label(controls,text=label,font=('TkDefaultFont',12,'bold')).grid(row=3*i,column=0,sticky='w',pady=(6,2))
            ent=ttk.Entry(controls,textvariable=var,width=17); ent.grid(row=3*i+1,column=0,sticky='ew'); self.entries.append(ent)
            sc=ttk.Scale(controls,from_=.5,to=10,orient='horizontal',length=245,command=lambda x,i=i:self.slide(i,x));sc.set(2.5);sc.grid(row=3*i+2,column=0,sticky='ew',pady=(2,6));self.sliders.append(sc)
            var.trace_add('write',lambda *_,i=i:self.typed(i))
        self.lock=tk.BooleanVar(value=False); ttk.Checkbutton(controls,text='Square map (X = Y)',variable=self.lock,command=self.square).grid(row=6,column=0,sticky='w',pady=5)
        self.details=tk.StringVar(value='Load Pi configuration first.')
        ttk.Label(controls,textvariable=self.details,wraplength=240,justify='left').grid(row=7,column=0,sticky='w',pady=6)
        self.save_pi=tk.BooleanVar(value=True);self.save_local=tk.BooleanVar(value=True)
        ttk.Checkbutton(controls,text='Save to robot (Pi)',variable=self.save_pi,command=self.changed).grid(row=8,column=0,sticky='w')
        ttk.Checkbutton(controls,text='Save to this laptop',variable=self.save_local,command=self.changed).grid(row=9,column=0,sticky='w')
        self.save_btn=ttk.Button(controls,text='Save selected destinations',command=self.save,state='disabled');self.save_btn.grid(row=10,column=0,sticky='ew',pady=4)
        ttk.Button(controls,text='Reset to loaded size',command=self.reset).grid(row=11,column=0,sticky='ew',pady=4)
        self.audit=tk.StringVar(value='Box: not loaded'); ttk.Label(controls,textvariable=self.audit,wraplength=290,justify='left').grid(row=12,column=0,sticky='w',pady=(8,4))
        self.local_info=tk.StringVar(value='Local map: not saved');ttk.Label(controls,textvariable=self.local_info,wraplength=290,justify='left').grid(row=13,column=0,sticky='w',pady=4)
        self.algorithm=tk.StringVar(value='fixed-y');ttk.Combobox(controls,textvariable=self.algorithm,values=('fixed-y','online','offline','axis','legacy','bcd','compare'),state='readonly').grid(row=14,column=0,sticky='ew')
        self.sweep_btn=ttk.Button(controls,text='Run saved local sweep (Stage 7)',command=self.preview,state='disabled');self.sweep_btn.grid(row=15,column=0,sticky='ew',pady=4)
        ttk.Label(controls,text='Pi map is preferred on reload.\nLocal sweep never connects to Pi.',wraplength=290,justify='left').grid(row=16,column=0,sticky='w',pady=4)
        self.canvas=tk.Canvas(panel,bg='#f7fafc',highlightthickness=1,highlightbackground='#cbd5e1');self.canvas.grid(row=0,column=1,sticky='nsew'); self.canvas.bind('<Configure>',lambda e:self.draw())
        self.camera_panel=CameraPanel(panel,self.host,self.args.source);self.camera_panel.grid(row=0,column=2,sticky='nsew',padx=(10,0))
        root.protocol('WM_DELETE_WINDOW',self.close)
        self.status=tk.StringVar(value='Connect to the Pi to load the actual map.');ttk.Label(root,textvariable=self.status,padding=(12,7),wraplength=950).grid(row=2,column=0,sticky='ew')
        self.loaded_host=None; self.host.trace_add('write',lambda *_:self.changed()); self.sync=False; self.refresh_local(); self.changed();root.after(150,self.load)
    def close(self):
        self.camera_panel.close()
        self.root.destroy()
    def values(self):
        w,h=map(float,(v.get() for v in self.vars))
        if not all(math.isfinite(x) and .5<=x<=30 for x in (w,h)):raise ValueError('Dimensions: 0.5–30 m')
        return w,h
    def slide(self,i,x):
        if self.sync:return
        self.sync=True
        self.vars[i].set(f'{float(x):.2f}')
        if self.lock.get():self.vars[1-i].set(self.vars[i].get());self.sliders[1-i].set(float(x))
        self.sync=False;self.changed()
    def typed(self,i):
        if self.sync:return
        if self.lock.get():
            self.sync=True;self.vars[1-i].set(self.vars[i].get());self.sync=False
        self.changed()
    def square(self):
        if self.lock.get():self.vars[1].set(self.vars[0].get())
    def set_size(self,w,h):
        self.sync=True
        for v,s,x in zip(self.vars,self.sliders,(w,h)):
            v.set(str(x));s.configure(to=max(10,x));s.set(x)
        self.sync=False;self.changed()
    def reset(self):
        if self.data:self.set_size(self.data['map_width_m'],self.data['map_height_m'])
    def changed(self):
        if self.sync:return
        try:
            w,h=self.values()
            self.sync=True
            for s,x in zip(self.sliders,(w,h)):s.configure(to=max(10,x));s.set(x)
            self.sync=False
            n=math.ceil(w/self.data['resolution_m'])*math.ceil(h/self.data['resolution_m']) if self.data else 0
            orig=f"{'Pi' if self.loaded_host else 'Local'} loaded: {self.data['map_width_m']:.2f} × {self.data['map_height_m']:.2f} m" if self.data else 'Not loaded'
            self.details.set(f'{orig}\nPreview: {w:.2f} × {h:.2f} m\nArea: {w*h:.2f} m²\nGrid cells: {n:,}' if self.data else f'{orig}\nPreview: {w:.2f} × {h:.2f} m')
            pi_current=self.loaded_host is not None and self.host.get().strip()==self.loaded_host
            local_edit=pi_current or (self.loaded_host is None and self.local_data is not None)
            enabled=(self.data is not None and not self.busy and (self.save_pi.get() or self.save_local.get()) and (not self.save_pi.get() or pi_current) and (not self.save_local.get() or local_edit))
        except (ValueError,TypeError,ZeroDivisionError):
            self.sync=False;enabled=False;self.details.set('Enter valid dimensions (0.5–30 m).')
        self.save_btn.configure(state='normal' if enabled else 'disabled');self.sweep_btn.configure(state='normal' if self.local_data is not None and not self.busy else 'disabled');self.draw()
    def draw(self):
        c=self.canvas;c.delete('all')
        try:w,h=self.values()
        except ValueError:return
        cw,ch=max(c.winfo_width(),100),max(c.winfo_height(),100)
        oldw=self.data['map_width_m'] if self.data else w;oldh=self.data['map_height_m'] if self.data else h
        scale=max(.1,min((cw-100)/max(w,oldw),(ch-100)/max(h,oldh)));cx,cy=cw/2,ch/2
        xy=lambda x,y:(cx+x*scale,cy-y*scale)
        rect=lambda a,b:(*xy(-a/2,b/2),*xy(a/2,-b/2))
        c.create_rectangle(*rect(w,h),fill='#e6f4ee',outline='#137c57',width=3)
        step=next((s for s in (.1,.2,.25,.5,1,2,5) if s*scale>=28),5)
        for i in range(math.ceil(-w/2/step),math.floor(w/2/step)+1):
            x=i*step;c.create_line(*xy(x,-h/2),*xy(x,h/2),fill='#c9ddd5')
        for i in range(math.ceil(-h/2/step),math.floor(h/2/step)+1):
            y=i*step;c.create_line(*xy(-w/2,y),*xy(w/2,y),fill='#c9ddd5')
        c.create_rectangle(*rect(oldw,oldh),outline='#64748b',dash=(5,4),width=2)
        c.create_line(*xy(-w/2,0),*xy(w/2,0),fill='#94a3b8');c.create_line(*xy(0,-h/2),*xy(0,h/2),fill='#94a3b8')
        for i,poly in enumerate(self.data.get('obstacles',[]) if self.data else [],1):
            if len(poly)<3:continue
            invalid=any(abs(x)>=w/2 or abs(y)>=h/2 for x,y in poly)
            c.create_polygon(*[a for p in poly for a in xy(*p)],fill='#ef4444' if invalid else '#475569',outline='#1e293b')
            x=sum(p[0] for p in poly)/len(poly);y=sum(p[1] for p in poly)/len(poly);c.create_text(*xy(x,y),text=str(i),fill='white')
        if self.data and self.data.get('localization_initialization')!='aruco' and self.data.get('initial_pose_map'):
            x,y,t=self.data['initial_pose_map'];a,b=xy(x,y);c.create_oval(a-5,b-5,a+5,b+5,fill='#2563eb');c.create_line(a,b,*xy(x+.18*math.cos(t),y+.18*math.sin(t)),arrow='last',fill='#2563eb',width=2)
        if self.data:
            audit=self.data.get('box_audit',{})
            for m in audit.get('markers',[]):
                x,y=m['x'],m['y'];a,b=xy(x,y);nx,ny=m['nx'],m['ny'];l=audit['tag']/2
                c.create_line(*xy(x+ny*l,y-nx*l),*xy(x-ny*l,y+nx*l),fill='#f59e0b',width=3)
                dx,dy=nx*max(.10,20/scale),ny*max(.10,20/scale)
                c.create_text(*xy(x+dx,y+dy),text=f"ID {m['id']}",fill='#a16207',font=('TkDefaultFont',10,'bold'))
        c.create_text(cx,cy-h*scale/2-14,text=f'{w:.2f} m  (X)',fill='#116149',font=('TkDefaultFont',11,'bold'))
        c.create_text(cx+w*scale/2+12,cy,text=f'{h:.2f} m (Y)',angle=90,fill='#116149',font=('TkDefaultFont',11,'bold'))
        c.create_text(12,12,anchor='nw',text='Green: preview  |  Dashed: loaded boundary  |  Gray: obstacle',fill='#334155')
        c.create_text(cx+7,cy+7,anchor='nw',text='(0,0)',fill='#334155')
    def rpc(self, action, payload, callback, on_error=None):
        if self.busy:return
        host=self.host.get().strip()
        if not host or host.startswith('-') or any(ch.isspace() for ch in host):messagebox.showerror('SSH','Invalid SSH host');return
        self.busy=True; self.load_btn.configure(state='disabled'); self.changed();self.status.set('Connecting to Pi…')
        req=dict(action=action,source=self.args.source,runtime=self.args.runtime,**payload)
        def worker():
            try:
                p=subprocess.run(['ssh','-o','BatchMode=yes','-o','ConnectTimeout=7',host,'python3 -c '+shlex.quote(HELPER)],input=json.dumps(req),text=True,capture_output=True,timeout=45)
                try:r=json.loads(p.stdout)
                except ValueError:raise RuntimeError(p.stderr.strip() or p.stdout.strip() or 'No response from Pi')
                if not r.get('ok'):raise RuntimeError(r.get('error','Pi error'))
                result=r['data']; err=None
            except Exception as e:result=None;err=str(e)
            self.root.after(0,lambda:self.finished(host,result,err,callback,on_error))
        threading.Thread(target=worker,daemon=True).start()
    def finished(self,host,data,err,callback,on_error=None):
        self.busy=False;self.load_btn.configure(state='normal')
        if err:
            if on_error:on_error(err)
            else:self.status.set('Request failed / save unconfirmed: '+err);messagebox.showerror('Pi map editor',err)
        else: self.loaded_host=host; callback(data)
        self.changed()
    def refresh_local(self):
        try:
            self.local_data=read_saved(self.local_path);s=self.local_data['editor_snapshot']
            same=self.data is not None and self.loaded_host is not None and self.local_data.get('pi_saved') and s['sha256']==self.data['sha256'] and self.local_data.get('source_host')==self.loaded_host
            state='matches loaded Pi YAML' if same else 'local snapshot / not verified against current Pi'
            self.local_info.set(f"Local: {s['map_width_m']:.2f} × {s['map_height_m']:.2f} m\n{state}")
        except (OSError,ValueError,KeyError,TypeError) as exc:
            self.local_data=None;self.local_info.set('Local map: not saved or invalid')
    def load(self):self.rpc('read',{},self.loaded,self.load_failed)
    def load_failed(self,err):
        self.loaded_host=None;self.refresh_local()
        if self.local_data is not None:
            self.data=self.local_data['editor_snapshot'];self.save_pi.set(False);self.save_local.set(True)
            self.show_audit();self.reset();self.status.set('OFFLINE: using last local snapshot. Robot not modified. '+err)
        else:
            self.data=None;self.audit.set('Box: not loaded');self.status.set('Pi unavailable and no local map: '+err);messagebox.showerror('Load map',err)

    def show_audit(self):
        a=self.data.get('box_audit',{}); b=a.get('box_size'); lines=['ArUco box audit: '+('PASS' if a.get('ok') is True else 'CHECK')]
        if b:lines.append(f"Box X/Y: {100*b[0]:.1f} × {100*b[1]:.1f} cm")
        if a.get('height') is not None:lines.append(f"Height: {100*a['height']:.1f} cm")
        if a.get('tag') is not None:lines.append(f"Marker: {100*a['tag']:.1f} cm")
        lines.extend([a.get('message','Unknown'), 'Pi planner: '+str(self.data.get('coverage_algorithm','unknown'))]);self.audit.set('\n'.join(lines))
    def loaded(self,data):self.data=data;self.refresh_local();self.show_audit();self.reset();self.status.set('Loaded real Pi YAML (priority). Local file unchanged until Save.')
    def preview(self):
        self.refresh_local()
        if self.local_data is None:messagebox.showerror('Sweep','Save a map to this laptop first.');self.changed();return
        folder=Path(self.args.sweep_dir).expanduser()
        if not (folder/'original/fixed_route.py').is_file():
            chosen=filedialog.askdirectory(title='Choose existing sweep_visualizer folder (with original/)',initialdir=str(folder.parent))
            if not chosen:return
            folder=Path(chosen)
        if not (folder/'original/fixed_route.py').is_file():messagebox.showerror('Sweep','Run the old sweep_visualizer import_original.py first.');return
        self.launch_sweep(folder)
    def launch_sweep(self,folder):
        out=Path(__file__).resolve().parent/'previews';out.mkdir(exist_ok=True)
        log=out/f'local_sweep_{time.time_ns()}.log'
        exe=folder/'.venv/bin/python';exe=str(exe) if exe.is_file() else sys.executable
        cmd=[exe,str(Path(__file__).with_name('sweep_live.py').resolve()),'--map-json',str(self.local_path),'--original-dir',str(folder),'--stage','7','--algorithm',self.algorithm.get()]
        with log.open('w') as f:subprocess.Popen(cmd,stdout=f,stderr=subprocess.STDOUT,start_new_session=True)
        self.status.set(f'Stage 7 ({self.algorithm.get()}) using SAVED local map. Log: '+str(log))
    def save(self):
        if not self.data:return
        try:w,h=self.values()
        except ValueError:return
        to_pi,to_local=self.save_pi.get(),self.save_local.get()
        if not (to_pi or to_local):return
        if self.data.get('box_audit',{}).get('ok') is False:
            messagebox.showerror('Box audit','ArUco and obstacle geometry disagree. Correct the Pi YAML first.');return
        online=self.loaded_host is not None and self.loaded_host==self.host.get().strip()
        if to_pi and not online:messagebox.showerror('Save','Reload the real Pi map first.');return
        if to_pi:
            destinations='Pi and laptop' if to_local else 'Pi only (local map unchanged)'
            if not messagebox.askyesno('Save map',f'Confirm patrol is stopped and the physical area matches these dimensions.\n\nSave to {destinations} for the NEXT patrol run?\nNo automatic restart.'):return
            self.rpc('save',dict(width=w,height=h,sha256=self.data['sha256'],include_preview=to_local),lambda data:self.saved(data,to_local))
        elif online:
            self.rpc('preview',dict(width=w,height=h,sha256=self.data['sha256']),self.saved_local)
        elif self.loaded_host is None and self.local_data is not None:
            try:
                draft=resized(self.local_data,w,h);write_saved(draft,self.local_path);self.refresh_local();self.data=self.local_data['editor_snapshot'];self.reset()
                self.status.set('OFFLINE: local map saved; Pi unchanged.')
            except Exception as exc:messagebox.showerror('Local map',str(exc))
        else:messagebox.showerror('Save','Reload the Pi map or use the saved offline snapshot.')
    def saved_local(self,preview):
        try:
            s=preview['editor_snapshot'];same=(s['map_width_m'],s['map_height_m'])==(self.data['map_width_m'],self.data['map_height_m'])
            write_saved(bundle(preview,s,host=self.loaded_host,pi_saved=same),self.local_path)
            self.refresh_local();self.status.set('Laptop map saved; Pi YAML unchanged. '+str(self.local_path))
        except Exception as exc:self.status.set('Local save failed: '+str(exc));messagebox.showerror('Local map',str(exc))
    def saved(self,data,to_local):
        preview=data.pop('preview',None);backup=data.pop('backup',None);self.data=data;self.show_audit();self.reset()
        if to_local:
            try:write_saved(bundle(preview,data,host=self.loaded_host,pi_saved=True),self.local_path)
            except Exception as exc:
                self.refresh_local();self.status.set('PARTIAL: Pi saved, laptop save failed. '+str(exc));messagebox.showerror('Partial save','Pi was updated, but laptop was NOT updated. Retry local-only Save.\n'+str(exc));return
        self.refresh_local();destinations='Pi + laptop' if to_local else 'Pi only (local unchanged)'
        self.status.set(f'Saved {destinations}. Backup: {backup or "no change"}');messagebox.showinfo('Saved',f'Saved: {destinations}. Restart patrol manually when the area is safe.')

if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--host',default='capstone-pi');p.add_argument('--source',default='~/capstone2/source');p.add_argument('--runtime',default=None);p.add_argument('--sweep-dir',default=str(Path(__file__).resolve().parents[1]/'sweep_visualizer'));p.add_argument('--local-map',type=Path,default=DEFAULT_MAP);a=p.parse_args()
    root=tk.Tk();Editor(root,a);root.mainloop()
