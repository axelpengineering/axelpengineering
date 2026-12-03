"""V32.5: undo/redo, BAB no-dip rule and adaptive compact search."""
import argparse, copy, math, queue, threading, subprocess, sys, os, zipfile, json
from pathlib import Path
from datetime import datetime
import tkinter as tk
from tkinter import ttk, messagebox, filedialog, simpledialog
import numpy as np
import TAB_Hinge_Viewer_V32_4 as previous
core = previous.core
VERSION = 'V32.5'
PATH_RULE = 'bab-upper-envelope-and-seams-v1'
TOL = .1  # mm; numerical/linework tolerance, NOT clearance allowance


def lines(g):
    if g.geom_type == 'Polygon':
        yield np.asarray(g.exterior.coords)[:, :2]
        for ring in g.interiors: yield np.asarray(ring.coords)[:, :2]
    elif hasattr(g, 'geoms'):
        for part in g.geoms: yield from lines(part)
    elif hasattr(g, 'coords'):
        a=np.asarray(g.coords)
        if len(a): yield a[:, :2]


class OpeningPath:
    """Conservative projected BAB upper convex envelope, plus closed TAB seams.
    Piecewise-linear margin is exact along each sampled TAB segment: extrema
    occur at vertices or at intersections with envelope breakpoints.
    """
    def __init__(self, geo, config):
        if any(k not in geo or geo[k].is_empty for k in ('TAB','BAB')):
            raise ValueError('Classify TAB and BAB before checking the opening path.')
        self.c=config
        paths=list(lines(geo['TAB']));self.points=np.vstack(paths)
        self.a=np.vstack([p[:-1] for p in paths]);self.b=np.vstack([p[1:] for p in paths])
        if not len(self.a):raise ValueError('TAB needs line or polygon geometry.')
        bp=core.vehicle(np.vstack(list(lines(geo['BAB']))),config)
        # Upper convex chain, bridging gaps deliberately rather than permitting
        # the TAB to enter the projected interior through an unclassified gap.
        top={}
        for y,z in bp:top[y]=max(top.get(y,-math.inf),z)
        chain=[]
        for p in sorted(top.items()):
            while len(chain)>=2:
                a,b=chain[-2:];cross=(b[0]-a[0])*(p[1]-b[1])-(b[1]-a[1])*(p[0]-b[0])
                if cross<0:break
                chain.pop()
            chain.append(p)
        if len(chain)<2:raise ValueError('BAB needs a nonzero horizontal extent.')
        self.y,self.z=np.asarray(chain).T
        # Both outboard closed TAB seam points, not attachment pivots.
        pv=core.vehicle(self.points,config);self.seams=[]
        for sign in (-1,1):
            ids=np.flatnonzero(sign*pv[:,0]>=max(sign*pv[:,0])-1e-6)
            self.seams.append(self.points[ids[np.argmin(pv[ids,1])]])
        self.seams=np.array(self.seams);self.seam_z=core.vehicle(self.seams,config)[:,1]
        self.closed_margin=self.envelope_margin(np.eye(2),np.zeros(2))
        # Do not hide a bad closed geometry with an arbitrary baseline offset.
    def envelope_margin(self,R,T):
        p=core.vehicle(self.points@R.T+T,self.c);mask=(p[:,0]>=self.y[0])&(p[:,0]<=self.y[-1]);vals=[]
        if mask.any():vals.append(float(np.min(p[mask,1]-np.interp(p[mask,0],self.y,self.z))))
        a=core.vehicle(self.a@R.T+T,self.c);b=core.vehicle(self.b@R.T+T,self.c)
        dx=b[:,0]-a[:,0];moving=np.abs(dx)>1e-12
        for y,z in zip(self.y,self.z):
            mask=moving&(y>=np.minimum(a[:,0],b[:,0]))&(y<=np.maximum(a[:,0],b[:,0]))
            if mask.any():
                t=(y-a[mask,0])/dx[mask];vals.append(float(np.min(a[mask,1]+t*(b[mask,1]-a[mask,1])-z)))
        return min(vals) if vals else None
    def margin(self,pose):
        R,T=pose[:2];env=self.envelope_margin(R,T)
        seam=float(np.min(core.vehicle(self.seams@R.T+T,self.c)[:,1]-self.seam_z))
        return min(seam,env) if env is not None else seam
    def check(self,m,s,max_step=.5):
        first=None;worst=None;worst_angle=None;count=0;reached=True
        for end in (float(s['lo']),float(s['hi'])):
            if end==0:continue
            step=min(max_step,float(s['step']));n=max(1,math.ceil(abs(end)/step))
            angles=sorted(set([min(.1,abs(end)),*np.linspace(0,abs(end),n+1)[1:]]))
            for angle in angles:
                a=math.copysign(angle,end);solved=m.solve_tab(a)
                if solved is None:reached=False;break
                margin=self.margin(solved[1]);count+=1
                if worst is None or margin<worst:worst,worst_angle=margin,a
                if margin < -TOL and (first is None or abs(a)<abs(first)):first=a
        # A pre-existing closed dip is itself a violation, not permission to dive further.
        if self.closed_margin is not None and self.closed_margin < -TOL:
            first=0.;worst=min(self.closed_margin,worst if worst is not None else self.closed_margin)
            if worst==self.closed_margin:worst_angle=0.
        return dict(rule=PATH_RULE,passed=first is None and reached and count>0,first_angle=first,worst_margin=worst,worst_angle=worst_angle,samples=count,complete=reached)


_original_evaluate=core.Engine19.evaluate
_original_feasible=core.full_range_feasible

def evaluate_with_path(self,m,s):
    r=_original_evaluate(self,m,s)
    if s.get('opening_path_rule')==PATH_RULE:
        actual=r['settings'];path=OpeningPath(self.geo,actual['v19']).check(m,actual)
        r['opening_path']=path;r['path_failed']=not path['passed'];r['full_range_feasible']=full_range_feasible(r)
        # Help the global search rank infeasible path candidates without treating
        # the new restriction as a fabricated physical collision.
        if r['path_failed'] and path['worst_margin'] is not None:
            r['score19']=max(0.,r['score19']-min(100.,max(0.,-path['worst_margin'])*2))
    return r

def full_range_feasible(r):
    return _original_feasible(r) and not r.get('path_failed',False) and (r.get('settings',{}).get('opening_path_rule')!=PATH_RULE or r.get('opening_path',{}).get('passed',False))

# The legacy global search, local refinement and regular scans all use this engine.
core.Engine19.evaluate=evaluate_with_path
core.full_range_feasible=full_range_feasible


def adaptive_search(m,settings,geo,budget=48,step=10.,seed=42,locks=None,cancel=None,progress=lambda n,k:None):
    """Seeded, multi-scale, bidirectional local search. Fine-rescan every winner."""
    if not 1<=int(budget)<=500 or not math.isfinite(step) or step<=0:raise ValueError('Budget 1–500; positive step required.')
    s=copy.deepcopy(settings);s.update(opening_path_rule=PATH_RULE,auto_upward_direction=False)
    fine=dict(s,step=min(.5,float(s['step'])));coarse=dict(s,step=min(2.,max(.5,float(s['step']))))
    engine=core.Engine19(geo);rng=np.random.default_rng(seed);locks=locks or {};original=m.serial();best=None;best_r=None;near=None;near_rank=None;seen=set();failures={};count=0
    free=[(k,j) for k in m.p for j in range(2) if not locks.get(k,[False,False])[j]]
    def reject(reason):failures[reason]=failures.get(reason,0)+1
    def evaluate(p,baseline=False):
        nonlocal best,best_r,near,near_rank,count
        if cancel is not None and cancel.is_set():return
        # Reapply exact locks, even for combined moves.
        for k in original:
            for j in range(2):
                if locks.get(k,[False,False])[j]:p[k][j]=original[k][j]
        key=tuple(round(v,7) for k in original for v in p[k])
        if key in seen:return
        seen.add(key);count+=1
        try:
            candidate=core.Mechanism(m.mode,p);r=engine.evaluate(candidate,fine if baseline else coarse)
            if core.full_range_feasible(r) and not baseline and coarse['step']!=fine['step']:
                if cancel is not None and cancel.is_set():return
                r=engine.evaluate(candidate,fine)
            if core.full_range_feasible(r):
                length=core.moving_link_length(candidate)
                if best is None or (length,-r['score19'])<(core.moving_link_length(best),-best_r['score19']):best,best_r=candidate,r
            else:
                path=r.get('opening_path',{});dip=max(0.,-(path.get('worst_margin') or 0.));b=r['best'];reason='Opening path dips' if r.get('path_failed') else 'Motion / clearance / access';reject(reason)
                rank=(min(b['safe'],s['target']),-dip,-r['hits'],float(r.get('clearance_margin') or 0),float(r.get('score19') or 0),-core.moving_link_length(candidate))
                if near_rank is None or rank>near_rank:near,near_rank=candidate,rank
        except (ValueError,ArithmeticError,TypeError,KeyError) as e:reject(str(e))
    evaluate(copy.deepcopy(original),True)
    if not free:return best,best_r,failures,count
    i=0;attempts=0;coordinate_cursor=0;level=0;stagnation=0;last_best=math.inf if best is None else core.moving_link_length(best)
    while i<int(budget) and attempts<int(budget)*8:
        if cancel is not None and cancel.is_set():break
        attempts+=1;base=best or near or m;p=base.serial();h=step*max(.125,.5**level);slot=attempts-1
        if slot%5==0 and len(free)==2*len(original):
            end=s['hi'] if s['hi'] else s['lo'];samples=core.scale_path_samples(base,end,count=11)
            factor=1-max(.005,.04*.5**level)
            anchor=core.path_fit_scale_centre(base,samples) if (slot//5)%2==0 else None
            if anchor is not None and 'TAB' in geo and 'BAB' in geo:
                try:
                    _,scaled,_=core.feasible_scale_centre(base,samples,factor,lambda candidate:engine.validate_region(candidate.p,dict(s,mode19=candidate.mode)))
                    p=scaled.serial()
                except ValueError:p=core.scale_mechanism_points(m.mode,p,factor,anchor)
            else:p=core.scale_mechanism_points(m.mode,p,factor,anchor)
        elif slot%5==4:
            for k,j in free:
                if rng.random()<.5:p[k][j]+=float(rng.choice([-1,1]))*h
        else:
            # Each free coordinate is tried in BOTH directions before repeating.
            t=coordinate_cursor;coordinate_cursor+=1;k,j=free[(t//2)%len(free)];p[k][j]+=h*(1 if t%2==0 else -1)
        before=count;evaluate(p)
        if count==before:
            if attempts%max(6,len(free))==0:level=min(3,level+1)
            continue
        i+=1;current=math.inf if best is None else core.moving_link_length(best)
        if current<last_best-1e-7:last_best=current;stagnation=0
        else:stagnation+=1
        if stagnation>=max(6,len(free)):level=min(3,level+1);stagnation=0
        progress(i,int(budget))
    return best,best_r,failures,count


class History:
    def __init__(self,limit=30):self.undo=[];self.redo=[];self.limit=limit
    def record(self,label,before,after):
        if before==after:return
        self.undo.append((label,copy.deepcopy(before)));self.undo=self.undo[-self.limit:];self.redo.clear()
    def take(self,redo,current):
        source,target=(self.redo,self.undo) if redo else (self.undo,self.redo)
        if not source:return None
        label,state=source.pop();target.append((label,copy.deepcopy(current)));return label,state


class ViewerV35(previous.ViewerV34):
    def __init__(self,root,folder=None):
        self.history=History();self._history_ready=False;self._history_depth=0
        super().__init__(root,folder)
        previous.VERSION=VERSION
        root.title('Blue Sky Solar | TAB hinge V32.5 — undo and no-dip optimization')
        menu=root.nametowidget(root.cget('menu'));edit=tk.Menu(menu,tearoff=False);menu.insert_cascade(1,label='Edit',menu=edit)
        edit.add_command(label='Undo',accelerator='Ctrl+Z',command=lambda:self.history_move(False));edit.add_command(label='Redo',accelerator='Ctrl+Y',command=lambda:self.history_move(True))
        f=self.row(self.global_plot_panel);self.undo_btn=ttk.Button(f,text='Undo',command=lambda:self.history_move(False));self.undo_btn.pack(side='left');self.redo_btn=ttk.Button(f,text='Redo',command=lambda:self.history_move(True));self.redo_btn.pack(side='left',padx=4)
        root.bind('<Control-z>',lambda e:self.history_key(e,False),add='+');root.bind('<Control-y>',lambda e:self.history_key(e,True),add='+')
        self._history_ready=True;self.history_buttons();self.update_library();self.status.set('V32.5 | Undo/redo • full opening path constraint • adaptive compact refinement')
    def settings(self):return dict(super().settings(),opening_path_rule=PATH_RULE)
    def history_key(self,e,redo):
        if isinstance(e.widget,(tk.Entry,ttk.Entry,tk.Text,ttk.Combobox)):return
        self.history_move(redo);return 'break'
    def history_buttons(self):
        if hasattr(self,'undo_btn'):
            self.undo_btn.configure(state='normal' if self.history.undo else 'disabled');self.redo_btn.configure(state='normal' if self.history.redo else 'disabled')
    def history_state(self):
        keys=('lo','hi','step','target','threshold','link_half_width','obstacle_half_width','joint_relief_radius','unassigned','seam')
        return copy.deepcopy(dict(snapshot=self.snapshot(),mechanism=None if self.mechanism is None else dict(mode=self.mechanism.mode,points=self.mechanism.serial()),config=self.c19,planes=self.plane_assignments,rules=self.pair_clearances,opts={k:getattr(self,k).get() for k in keys},active=self.active_design,drive=self.drive.get(),name=self.name.get(),mode=self.mode.get()))
    def history_restore(self,s):
        self.stop_play();self.cancel_picking();self.edit.set(False);self._history_depth+=1
        try:
            self.c19=copy.deepcopy(s['config']);self.plane_assignments=copy.deepcopy(s['planes']);self.pair_clearances=copy.deepcopy(s['rules'])
            m=s['mechanism'];self.mechanism=None if m is None else core.Mechanism(m['mode'],m['points'])
            self.mode.set(m['mode'] if m else s['mode'])
            self.drive.set(s['drive'] if m else 'Manual');self.active_design=s['active'];self.name.set(s['name'])
            for k,v in s['opts'].items():getattr(self,k).set(v)
            self.apply_snapshot(s['snapshot']);self.c19=copy.deepcopy(s['config']);self.sync_fields();self.sync_motion();self.apply_axes()
            for k,v in s['opts'].items():getattr(self,k).set(v)
            self.active_design=s['active'];self.name.set(s['name']);self.invalidate();self.update_joint_table();self.update_library();self.update_traces();self.refresh();self.save_state()
        finally:self._history_depth-=1
    def history_move(self,redo):
        if self._local_cancel is not None or self._opt is not None or self._refine_cancel is not None:return self.status.set('Cancel optimization before undo/redo.')
        current=self.history_state();old=copy.deepcopy((self.history.undo,self.history.redo));item=self.history.take(redo,current)
        if not item:return self.status.set('Nothing to '+('redo' if redo else 'undo')+'.')
        label,state=item
        try:self.history_restore(state)
        except Exception as e:
            self.history.undo,self.history.redo=old
            try:self.history_restore(current)
            except Exception:pass
            messagebox.showerror('Undo / redo',str(e),parent=self.root);return
        self.history_buttons();self.status.set(('Redid ' if redo else 'Undid ')+label+'; run a fresh scan.')
    def history_action(self,label,fn,*args,**kwargs):
        if not self._history_ready or self._history_depth:return fn(*args,**kwargs)
        before=self.history_state();self._history_depth+=1
        try:return fn(*args,**kwargs)
        finally:
            self._history_depth-=1;self.history.record(label,before,self.history_state());self.history_buttons()
    def install_mechanism(self,m,repair_joint=None):return self.history_action('mechanism edit',super().install_mechanism,m,repair_joint=repair_joint)
    def clear_points(self):return self.history_action('clear mechanism',super().clear_points)
    def load_design(self):return self.history_action('load candidate',super().load_design)
    def load_opt(self):return self.history_action('load optimizer result',super().load_opt)
    def load_preset(self):return self.history_action('load geometry preset',super().load_preset)
    def assign(self):return self.history_action('curve assignment',super().assign)
    def exclude_curves(self,*a):return self.history_action('exclude curves',super().exclude_curves,*a)
    def restore_curves(self):return self.history_action('restore curves',super().restore_curves)
    def apply19(self):return self.history_action('apply requirements',super().apply19)
    def delete_region(self):return self.history_action('delete shape',super().delete_region)
    def create_shape(self):
        w=tk.Toplevel(self.root);w.title('Create collision shape');w.transient(self.root)
        vals={'Name':'Obstacle','Type':'Polygon (draw)','Checks':'All moving','Plane':'ALL','Y centre':'0','Z centre':'0','Width mm':'50','Height mm':'50'}
        fields={}
        for key,val in vals.items():
            f=ttk.Frame(w);f.pack(fill='x',padx=8,pady=2);ttk.Label(f,text=key,width=15).pack(side='left');v=tk.StringVar(value=val);fields[key]=v
            options={'Type':['Polygon (draw)','Rectangle','Ellipse'],'Checks':['All moving','TAB body','Links']}.get(key)
            (ttk.Combobox(f,textvariable=v,values=options,state='readonly') if options else ttk.Entry(f,textvariable=v)).pack(side='left')
        def submit():
            try:
                name=fields['Name'].get().strip();plane=core.plane_names(fields['Plane'].get());kind=fields['Type'].get()
                if not name or len(name)>80 or ' vs ' in name or any(r['name']==name for r in self.c19['regions']):raise ValueError('Choose a unique shape name without " vs ".')
                if ',' in plane:raise ValueError('Choose one plane or ALL.')
                rule=dict(name=name,plane=plane,role=fields['Checks'].get(),when='Motion',exclude=True)
                if kind=='Polygon (draw)':w.destroy();self.draw19(rule);return
                rule['points']=previous.shape_points(kind,[float(fields['Y centre'].get()),float(fields['Z centre'].get())],fields['Width mm'].get(),fields['Height mm'].get(),self.c19)
                def apply():
                    self.c19['regions'].append(rule);self.update_regions();self.show19.set(True);self.changed19()
                self.history_action('create shape',apply);w.destroy()
            except Exception as e:messagebox.showerror('Create shape',str(e),parent=w)
        ttk.Button(w,text='Create',command=submit).pack(pady=8)

    def click(self,e):
        if getattr(self,'_region_draw',None) is not None and e.button==3:
            return self.history_action('finish shape',super().click,e)
        return super().click(e)
    def set_boundary(self,*a,**k):return self.history_action('set boundary',super().set_boundary,*a,**k)
    def clear_boundary(self):return self.history_action('clear boundary',super().clear_boundary)
    def clear_exclusion(self):return self.history_action('clear exclusion',super().clear_exclusion)
    def load_boundary_preset(self):return self.history_action('load boundaries',super().load_boundary_preset)
    def undo_delete(self):return self.history_action('restore deleted curves',super().undo_delete)
    def finish_rib(self):return self.history_action('finish rib',super().finish_rib)
    def delete_rib(self):return self.history_action('delete rib',super().delete_rib)
    def clear_ribs(self):return self.history_action('clear ribs',super().clear_ribs)
    def toggle_rib(self):return self.history_action('toggle rib',super().toggle_rib)
    def scan_text(self,r):
        text=super().scan_text(r);p=(r or {}).get('opening_path')
        if p:
            margin=p['worst_margin'];text+='\nOpening path: '+('PASS' if p['passed'] else 'FAIL')+(' | minimum margin %.2f mm'%margin if margin is not None else '')+(' | first dip %.2f°'%p['first_angle'] if p['first_angle'] is not None else '')
        return text
    def update_scan_summary(self):
        old=getattr(self,'_summary_result',None);super().update_scan_summary()
        if self.scan_result is not old and hasattr(self,'scan_table') and self.scan_result:
            p=self.scan_result.get('opening_path');
            if p:self.scan_table.insert('','end',values=('Opening path','PASS' if p['passed'] else ('Dip at %.2f°'%p['first_angle'] if p['first_angle'] is not None else 'Incomplete')))
    def advice(self,r):
        text=super().advice(r)
        if r.get('path_failed'):text+='\nOpening path violates BAB upper envelope or closed seam height; inspect first dip.'
        return text
    def jump_failure(self):
        r=self.scan_result or {};p=r.get('opening_path',{});a=p.get('first_angle');coll=[b['first']['angle'] for b in r.get('branches',[]) if b.get('first')]
        if a is not None and (not coll or abs(a)<=min(map(abs,coll))) and r.get('settings')==self.settings_safe():
            self.stop_play();self.edit.set(False);self.drive.set('Mechanism');self.angle.set(a);self.refresh();return self.status.set(f'Opening path dip at TAB {a:.2f}°')
        return super().jump_failure()
    def start_compact(self):
        # Reuse the UI worker, but capture this search function for this release.
        return self.start_adaptive_compact()
    def start_adaptive_compact(self):
        if self._local_cancel is not None or self._opt is not None or self._refine_cancel is not None:return self.status.set('Another optimization is active.')
        if not self.mechanism:return self.status.set('Load a mechanism first.')
        budget=simpledialog.askinteger('Compact refinement','Trial budget (each candidate receives a fine scan)',initialvalue=48,minvalue=1,maxvalue=500,parent=self.root)
        if budget is None:return
        try:
            settings=copy.deepcopy(self.settings());geo=self.collision_geometry();m=core.Mechanism(self.mechanism.mode,self.mechanism.serial());step=float(self.refine_step.get());sig=self.signature();locks=copy.deepcopy(self.c19.get('locks',{}));seed=int(self.c19.get('seed',42))
            if not {'TAB','BAB'}<=set(geo):raise ValueError('Classify TAB and BAB first.')
        except Exception as e:return messagebox.showerror('Refinement',str(e),parent=self.root)
        q=queue.Queue();cancel=threading.Event();self._local_cancel=cancel;self.stop_play()
        def worker():
            try:q.put(('done',adaptive_search(m,settings,geo,budget,step,seed,locks,cancel,lambda n,k:q.put(('progress',(n,k))))))
            except Exception as e:q.put(('error',str(e)))
        def poll():
            try:
                while True:
                    kind,result=q.get_nowait()
                    if kind=='progress':self.status.set(f'Compact search {result[0]}/{result[1]}');continue
                    self._local_cancel=None
                    if kind=='error':raise ValueError(result)
                    best,r,rejected,count=result
                    if cancel.is_set():return self.status.set('Compact search cancelled; mechanism unchanged.')
                    if self.signature()!=sig or self.settings()!=settings or self.mechanism is None or self.mechanism.serial()!=m.serial():return self.status.set('Project changed during search; result discarded.')
                    if best is None:return self.status.set(f'No feasible candidate in {count} evaluations: '+str(rejected)[:160])
                    old=core.moving_link_length(m);new=core.moving_link_length(best)
                    if new>=old-1e-6:return self.status.set(f'No shorter feasible design in {count} evaluations.')
                    if messagebox.askyesno('Compact candidate',f'Length {old:.1f} → {new:.1f} mm. Fine scan passed. Apply?',parent=self.root):
                        self.install_mechanism(best);self.save_state();self.status.set('Compact candidate applied; save as new design.')
                    return
            except queue.Empty:self.root.after(100,poll)
            except Exception as e:self._local_cancel=None;messagebox.showerror('Refinement',str(e),parent=self.root)
        threading.Thread(target=worker,daemon=True).start();self.root.after(100,poll)

    def import_shared_project(self):
        archive=filedialog.askopenfilename(parent=self.root,filetypes=[('Project ZIP','*.zip')])
        if not archive:return
        parent=filedialog.askdirectory(parent=self.root,title='Choose parent folder for imported project')
        if not parent:return
        name=simpledialog.askstring('New project','New folder name',initialvalue='TAB_Hinge_Imported_'+datetime.now().strftime('%Y%m%d_%H%M%S'),parent=self.root)
        if not name:return
        try:
            if Path(name).name!=name or name in ('.','..') or '\\' in name or ':' in name:raise ValueError('Enter a simple new folder name.')
            dest=previous.import_project(archive,Path(parent)/name);subprocess.Popen([sys.executable,str(Path(__file__).resolve()),'--project',str(dest)]);self.status.set('Imported project opened separately: '+str(dest))
        except Exception as e:messagebox.showerror('Import failed',str(e),parent=self.root)
    def export_diagnostics(self):
        base=self.folder/'TAB_Hinge_Diagnostics';before=set(base.glob('*.zip'));opener=self.open_folder;self.open_folder=lambda p:None
        try:super().export_diagnostics()
        finally:self.open_folder=opener
        new=set(base.glob('*.zip'))-before
        if len(new)==1:
            path=new.pop();temp=path.with_suffix('.tmp')
            try:
                with zipfile.ZipFile(path) as old,zipfile.ZipFile(temp,'w',zipfile.ZIP_DEFLATED) as z:
                    for info in old.infolist():
                        data=old.read(info.filename)
                        if info.filename=='diagnostic.json':
                            d=json.loads(data);d['version']=VERSION;d['opening_path']=(self.scan_result or {}).get('opening_path');data=json.dumps(d,indent=2).encode()
                        z.writestr(info.filename,data)
                    z.write(Path(__file__),'TAB_Hinge_Viewer_V32_5.py')
                os.replace(temp,path);self.status.set('Diagnostic ZIP (V32.5) saved: '+str(path));opener(base)
            except Exception as e:self.status.set('Diagnostic saved; V32.5 append failed: '+str(e))
            finally:temp.unlink(missing_ok=True)

# Preserve V32.4 sharing and all existing saves; override only new application behavior.
if __name__=='__main__':
    parser=argparse.ArgumentParser();parser.add_argument('--project',type=Path,default=Path(__file__).resolve().parent);args=parser.parse_args();root=tk.Tk()
    try:app=ViewerV35(root,args.project)
    except Exception as e:messagebox.showerror('Viewer startup failed',str(e),parent=root);root.destroy();raise
    root.mainloop()
