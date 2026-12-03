"""V32.8: TAB-driven kinematic limit diagnostics and project-folder recovery."""
import argparse, copy, json, math, queue, threading, subprocess, sys, hashlib
from pathlib import Path
from types import SimpleNamespace
from datetime import datetime
import tkinter as tk
from tkinter import ttk, messagebox, filedialog
import numpy as np
try:
    import TAB_Hinge_Viewer_V32_6 as prev
except ModuleNotFoundError as exc:
    if __name__=='__main__':
        message=f"Missing dependency: {exc.name}. Extract the ENTIRE V32.8 patch into one folder; keep all included Python modules together. Install requirements.txt if a Python package is missing."
        try:
            root=tk.Tk();root.withdraw();messagebox.showerror('Missing dependency',message,parent=root);root.destroy()
        except tk.TclError:pass
        raise SystemExit(message)
    raise
core=prev.core
VERSION='V32.8'
# Label, comparator, result section/key, default target, unit.
GOALS={
 'access':('UCA access margin at 90°','min','v19_metrics','access',0.,'mm'),
 'gap':('Service gap','min','v19_metrics','gap',25.4,'mm'),
 'clearance':('Minimum clearance margin','min',None,'clearance_margin',0.,'mm'),
 'transmission':('Minimum safe transmission angle','min','best','quality',30.,'°'),
 'seam':('Minimum sampled seam gap (1/5/10°)','min','v19_metrics','seam',0.,'mm'),
 'sweep':('Swept hull area','max','v19_metrics','sweep',200000.,'mm²'),
 'length':('Total moving-link material length','max','v19_metrics','length',1200.,'mm'),
 'elevation':('TAB elevation margin at 90°','min','v19_metrics','elevation_margin',0.,'mm'),
 'change_point':('Minimum kinematic reach (lock-out)','min','kinematic_limit','reach',100.,'°'),
}

def goal_config(c):
    raw=(c or {}).get('goal_constraints',{})
    if not isinstance(raw,dict):raise ValueError('Goal constraints must be a dictionary.')
    out={}
    for k,value in raw.items():
        if k not in GOALS:raise ValueError('Unknown goal: '+str(k))
        v=float(value)
        if not math.isfinite(v):raise ValueError('Goal limit must be finite: '+k)
        if k in ('gap','transmission','seam','sweep','length') and v<0:raise ValueError('Negative goal limit: '+k)
        if k=='change_point' and not 0<=v<=180:raise ValueError('Kinematic reach must be 0–180°.')
        if k=='transmission' and v>90:raise ValueError('Transmission angle must be 0–90°.')
        out[k]=v
    return out

def kinematic_limit(m,s):
    """Conservative sampled extent of the closed-connected TAB-driven branch.
    Independent of collisions; no assembly-branch switching or exact singularity claim.
    The existing inverse solver samples AB in increments of 0.25 degrees.
    """
    branches=m.tab_branches(); details={}
    for sign in (-1,1):
        branch=branches.get(sign);key='CCW' if sign>0 else 'CW'
        if branch is None:
            details[key]=dict(reach=0.,input_angle=None,reason='No invertible branch from closed');continue
        tab,crank=branch;extent=min(180.,abs(float(tab[-1])));angle=float(crank[-1])
        if extent>=180.-1e-8:reason='180° solver horizon; limit not established beyond this'
        elif abs(angle)>=360.-1e-8:reason='360° input search horizon'
        else:
            next_pose=m.solve(angle+math.copysign(.25,angle))
            reason='Closure limit near next input sample' if next_pose is None else 'TAB rotation reversal or inverse-branch limit near next sample'
        details[key]=dict(reach=extent,input_angle=angle,reason=reason)
    active=[]
    if float(s.get('lo',0.))<0:active.append('CW')
    if float(s.get('hi',0.))>0:active.append('CCW')
    if not active:active=['CCW' if s.get('v19',{}).get('direction',1)>0 else 'CW']
    reach=min(details[k]['reach'] for k in active)
    return dict(reach=reach,branches=details,active=active,margin=reach-float(s.get('target',0.)))


def limit_text(info):
    lines=['Last verified reachable TAB angle (kinematic only):']
    for k,v in info['branches'].items():
        lines.append(f"{k}: {v['reach']:.2f}° — {v['reason']}")
    lines.append(f"Selected opening range: {info['reach']:.2f}°; margin to target: {info['margin']:+.2f}°.")
    lines.append('This is a sampled conservative reach, not the exact singular angle or collision-free opening. A closure limit or TAB-angle reversal can stop the branch; a classical Grashof change point is a special all-collinear configuration.')
    return '\n'.join(lines)


def goal_checks(r,c):
    out=[]
    for key,limit in goal_config(c).items():
        name,op,section,field,_,unit=GOALS[key];value=(r.get(section,{}) if section else r).get(field)
        if key=='seam':
            value=min(value.values()) if isinstance(value,dict) and all(k in value for k in ('1','5','10')) else None
        try:valid=value is not None and math.isfinite(float(value))
        except (TypeError,ValueError):valid=False
        passed=valid and (float(value)>=limit-1e-7 if op=='min' else float(value)<=limit+1e-7)
        out.append(dict(goal=key,label=name,op=op,limit=limit,value=float(value) if valid else None,unit=unit,passed=bool(passed)))
    return out

_old_evaluate=core.Engine19.evaluate
_old_feasible=core.full_range_feasible
_old_score=core.score19

def score(r,c):
    if r.get('settings',{}).get('goal_rule')!=VERSION:return _old_score(r,c)
    cfg=copy.deepcopy(c);weights=list(cfg['weights'])
    for i,key in enumerate(list(GOALS)[:8]):
        if key in goal_config(cfg):weights[i]=0.
    cfg['weights']=weights
    return _old_score(r,cfg) if sum(weights)>0 else 0.

def feasible(r):
    return _old_feasible(r) and not r.get('goal_constraint_failed',False) and not r.get('batch_error')

def evaluate(self,m,s):
    r=_old_evaluate(self,m,s)
    if s.get('goal_rule')!=VERSION:return r
    r['kinematic_limit']=kinematic_limit(m,r['settings']);checks=goal_checks(r,r['settings']['v19']);r['goal_checks']=checks
    fails=[f'{x["label"]}: {x["value"] if x["value"] is not None else "unavailable"} {x["unit"]}; requires {"≥" if x["op"]=="min" else "≤"} {x["limit"]:g} {x["unit"]}' for x in checks if not x['passed']]
    r['goal_constraint_failed']=bool(fails);r['extra_constraints']=list(r.get('extra_constraints',[]))+fails;r['extra_constraint_failed']=bool(r['extra_constraints']);r['full_range_feasible']=feasible(r)
    penalty=sum(20. if x['value'] is None else min(20.,10.*abs(x['value']-x['limit'])/max(1.,abs(x['limit']))) for x in checks if not x['passed'])
    r['score19']=max(0.,r['score19']-penalty)
    return r

core.score19=score;core.Engine19.evaluate=evaluate;core.full_range_feasible=feasible


def angle_point(point,anchor,angle,relative=True):
    p=np.asarray(point,float);a=np.asarray(anchor,float);delta=p-a;radius=float(np.linalg.norm(delta));angle=float(angle)
    if not np.isfinite(p).all() or not np.isfinite(a).all() or not math.isfinite(angle) or radius<=core.EPS:raise ValueError('Use distinct points and a finite angle.')
    theta=math.radians(angle)+(math.atan2(delta[1],delta[0]) if relative else 0.)
    return (a+radius*np.array([math.cos(theta),math.sin(theta)])).tolist()


def complete_metrics(d,default_settings):
    """Readable legacy rows without inventing metrics. Preserve existing fields."""
    r=d.get('metrics')
    if not isinstance(r,dict):r={};d['metrics']=r
    if not isinstance(r.get('settings'),dict):r['settings']={}
    saved=r['settings'];r['settings']={**copy.deepcopy(default_settings),**saved}
    if not isinstance(r.get('best'),dict):r['best']={}
    for k,v in dict(safe=0.,clear=None,quality=None,first=None,stopped=True,safe_input=0.,reach=0.,rot=0.).items():r['best'].setdefault(k,v)
    for k,v in dict(hits=0,total=0,branches=[],marks=[],pair_minima={},global_clear=None,global_clear_pair=None,max_rot=0.,clearance_margin=None).items():r.setdefault(k,v)
    d.setdefault('signature','UNSCANNED');return r


def scan_saved(d,current,snapshot,all_curves,geom_hash,planes,pairs):
    """Evaluate a frozen saved snapshot; never restore it into the running UI."""
    d=copy.deepcopy(d);mode=d['mode'];m=core.Mechanism(mode,d['points']);saved_snapshot=d.get('geometry_snapshot');p=saved_snapshot or snapshot
    if p.get('geometry_hash')!=geom_hash or p.get('scale')!=core.SCALE:raise ValueError('Different geometry CSV or scale.')
    assignments=p['assignments'];deleted=set(p.get('deleted',[]))
    if set(assignments)!=set(all_curves) or not deleted<=set(all_curves) or any(v not in core.COLORS for v in assignments.values()):raise ValueError('Saved curve IDs or classifications are invalid.')
    source=SimpleNamespace(curves={k:v for k,v in all_curves.items() if k not in deleted},assignment=assignments,collision_cache=None)
    geo=core.App.collision_geometry(source)
    if not {'TAB','BAB'}<=set(geo):raise ValueError('Classify TAB and BAB in saved geometry first.')
    stored=(d.get('metrics') or {}).get('settings',{}) or {};s={**copy.deepcopy(current),**copy.deepcopy(stored)}
    cfg=core.upgrade32(stored.get('v19'),base=current['v19']);cfg=core.upgrade32(p.get('v19_requirements') if saved_snapshot else None,base=cfg)
    cfg.update(prev.candidate_config(d));cfg['goal_constraints']=goal_config({**(stored.get('v19') or {}),**((p.get('v19_requirements') or {}) if saved_snapshot else {})})
    # Keep saved setup/geometry, use current release's validation rules. Fine scan.
    s.update(v19=cfg,mode19=mode,planes=core.normalized_planes(mode,stored.get('planes',planes[mode])),pair_clearances=core.normalize_clearances(mode,stored.get('pair_clearances',pairs[mode])),boundary=p.get('boundary') if p.get('restrict') else None,exclusion=p.get('exclusion') if p.get('restrict_exclusion') else None,release_rule=prev.RULE,opening_path_rule=prev.prev.PATH_RULE,goal_rule=VERSION,auto_upward_direction=False,step=min(.5,float(s.get('step',.5))))
    sig=hashlib.sha256(json.dumps([geom_hash,core.SCALE,assignments,sorted(deleted)],sort_keys=True).encode()).hexdigest()
    s['closed_groups']=list(p.get('closed_groups',[])) if p.get('closed_signature')==sig else []
    r=core.Engine19(geo).evaluate(m,s)
    r['batch_geometry_source']='saved snapshot' if saved_snapshot else 'current geometry fallback';d['metrics']=r;d['signature']=sig;return d


class ViewerV38(prev.ViewerV36):
    def __init__(self,root,folder=None):
        self._batch_cancel=None;self._allow_input=False
        super().__init__(root,folder);prev.prev.previous.VERSION=VERSION
        self.c19['goal_constraints']=goal_config(self.c19)
        root.title('Blue Sky Solar | TAB hinge V32.8 — optimizer workflow')
        self.tabs.add(self.opt_id,text='6 Optimize');self.tabs.tab(self.opt_id,state='normal')
        f=ttk.Frame(self.opt_tab,padding=(4,3));children=self.opt_tab.winfo_children();f.pack(fill='x',before=children[0] if children else None)
        ttk.Label(f,text='Search workflow',font=('Segoe UI',11,'bold')).pack(anchor='w')
        row=self.row(f)
        for label,fn in [('1 Rough search',self.rough_search),('2 Refine',lambda:self.local_stage(False)),('3 Fine polish',lambda:self.local_stage(True))]:ttk.Button(row,text=label,command=fn).pack(side='left',padx=2)
        row=self.row(f);ttk.Button(row,text='Goals / constraints',command=self.goal_window).pack(side='left');ttk.Button(row,text='Limits / search settings',command=self.options6).pack(side='left',padx=3)
        row=self.row(f);ttk.Button(row,text='How it works',command=self.optimizer_help).pack(side='left');ttk.Button(row,text='Cancel local search',command=self.cancel_compact).pack(side='left',padx=3)
        ttk.Label(f,text='Rough → load a verified result → refine → fine polish',wraplength=405).pack(anchor='w')
        row=self.row(self.mech);ttk.Button(row,text='Rotate joint about pivot…',command=self.point_angle).pack(side='left')
        row=self.row(self.library);ttk.Button(row,text='Scan everything',command=self.scan_everything).pack(side='left');ttk.Button(row,text='Cancel batch',command=self.cancel_batch).pack(side='left',padx=4)
        row=self.row(self.analysis);ttk.Button(row,text='Change point / lock-out angle',command=self.show_kinematic_limit).pack(side='left')
        row=self.row(self.opt_tab);ttk.Button(row,text='Change point / lock-out angle',command=self.show_kinematic_limit).pack(side='left')
        self.update_library();self.status.set('V32.8 | Optimize tab • batch scan • kinematic limit')
    def settings(self):
        s=super().settings();s['goal_rule']=VERSION;s['v19']['goal_constraints']=goal_config(s['v19']);return s
    def tab_changed(self,*args):
        super().tab_changed(*args)
        if hasattr(self,'opt_id') and self.tabs.tab(self.opt_id,'state')=='hidden':
            self.tabs.add(self.opt_id,text='6 Optimize',state='normal')
    def update_guide(self):
        super().update_guide()
        if hasattr(self,'opt_id') and self.tabs.select()==self.opt_id and hasattr(self,'guide_title'):
            self.guide_title.set('Optimize the mechanism');self.guide_text.set('Set limits, search broadly, then refine a verified candidate.');self.next_btn.configure(state='disabled')
    def validate_region(self,points,settings=None):
        # UI placement is intentionally permissive; Engine19 is never bypassed.
        if settings is None:return
        return super().validate_region(points,settings)
    def install_mechanism(self,m,repair_joint=None):
        result=super().install_mechanism(m,repair_joint)
        try:core.Engine19(self.collision_geometry()).validate_region(m.p,dict(self.settings(),mode19=m.mode))
        except (ValueError,KeyError,TypeError) as e:self.status.set('Geometry loaded as an unverified seed — mounting/length check: '+str(e))
        return result
    def load_design(self):
        i=self.chosen()
        if i is None:return super().load_design()
        d=self.designs[i];p=d.get('geometry_snapshot') or {};stored=(d.get('metrics') or {}).get('settings') or {}
        goals=goal_config({**(stored.get('v19') or {}),**(p.get('v19_requirements') or {})})
        def load():
            super(ViewerV38,self).load_design()
            if self._candidate_load_ok:
                self.c19['goal_constraints']=goals;self.save_state();self.refresh()
        return self.history_action('load candidate',load)
    def update_library(self):
        # Legacy metrics may have holes; display placeholders rather than crash.
        if not hasattr(self,'table'):return
        try:s=self.settings_safe() or {}
        except (AttributeError,TypeError,KeyError):s={}
        for d in self.designs:complete_metrics(d,s)
        self.table.delete(*self.table.get_children());sig=self.signature()
        def fmt(v):return '—' if v is None else f'{v:.1f}' if isinstance(v,(int,float)) else str(v)
        for i,d in enumerate(self.designs):
            r=d['metrics'];b=r['best'];known=bool(r.get('total')) and not r.get('batch_error');same=d.get('signature')==sig and {k:v for k,v in r['settings'].items() if k!='step'}=={k:v for k,v in s.items() if k!='step'}
            flag=('YES ' if d.get('shortlist') else '')+('ERROR' if r.get('batch_error') else 'UNSCANNED' if not known else ('PASS' if feasible(r) else 'FAIL')+(' *' if not same else ''))
            try:ratio=self.ratio_string(core.Mechanism(d['mode'],d['points']))
            except (ValueError,KeyError,TypeError):ratio='Invalid geometry'
            self.table.insert('','end',iid=str(i),values=(d.get('name','Unnamed'),d.get('mode','?'),fmt(b.get('safe')) if known else '—',fmt(b.get('clear')) if known else '—',fmt(b.get('quality')) if known else '—',r.get('hits') if known else '—',flag,ratio))
    def design_selected(self,event=None):
        i=self.chosen()
        if i is None:return
        r=self.designs[i]['metrics']
        if r.get('batch_error') or not r.get('total'):return self.guidance.set(r.get('batch_error','No complete scan. Use Scan everything.'))
        try:return super().design_selected(event)
        except (KeyError,TypeError,ValueError):self.guidance.set('Stored results incomplete. Use Scan everything.')
    def scan_text(self,r):
        text=super().scan_text(r)
        if r and r.get('goal_checks'):
            text+='\nGoal constraints: '+ '; '.join(f"{x['label']} {'PASS' if x['passed'] else 'FAIL'} ({x['value'] if x['value'] is not None else 'unavailable'} {x['unit']}; {'≥' if x['op']=='min' else '≤'} {x['limit']:g})" for x in r['goal_checks'])
        if r and r.get('kinematic_limit'):text+='\n'+limit_text(r['kinematic_limit'])
        return text
    def show_kinematic_limit(self):
        if self.mechanism is None:return self.status.set('Load a mechanism first.')
        try:self.text_window('Change point / lock-out angle',limit_text(kinematic_limit(self.mechanism,self.settings())))
        except (ValueError,KeyError,TypeError) as e:messagebox.showerror('Kinematic limit',str(e),parent=self.root)
    def point_angle(self):
        if self.mechanism is None:return self.status.set('Load a mechanism first.')
        m=self.mechanism;keys=list(m.p);w=tk.Toplevel(self.root);w.title('Rotate joint about pivot');w.transient(self.root)
        point=tk.StringVar(value=self.selected_joint.get() if self.selected_joint.get() in keys else keys[0]);anchor=tk.StringVar(value=next(k for k in keys if k!=point.get()));ang=tk.StringVar(value='5');relative=tk.BooleanVar(value=True)
        for label,v in [('Move joint',point),('Rotate about joint',anchor)]:
            f=self.row(w);ttk.Label(f,text=label,width=20).pack(side='left');ttk.Combobox(f,textvariable=v,values=keys,state='readonly',width=6).pack(side='left')
        f=self.row(w);ttk.Label(f,text='Angle (degrees)',width=20).pack(side='left');ttk.Entry(f,textvariable=ang,width=10).pack(side='left');ttk.Checkbutton(w,text='Relative rotation (off = absolute bearing from +Y)',variable=relative).pack(anchor='w');ttk.Label(w,text='Positive angle rotates toward +Z; pivot spacing stays constant.').pack(anchor='w')
        def apply():
            try:
                if self.mechanism is not m:raise ValueError('Mechanism changed; reopen editor.')
                k,a=point.get(),anchor.get();p=m.serial();v=angle_point(core.vehicle(p[k],self.c19),core.vehicle(p[a],self.c19),float(ang.get()),relative.get());p[k]=core.drawing(v,self.c19).tolist();self.install_mechanism(core.Mechanism(m.mode,p),repair_joint=k);self.save_state();w.destroy()
            except (ValueError,KeyError,TypeError) as e:messagebox.showerror('Point angle',str(e),parent=w)
        ttk.Button(w,text='Apply angle',command=apply).pack(pady=5)
    def goal_window(self):
        w=tk.Toplevel(self.root);w.title('Goals and hard constraints');w.transient(self.root);cfg=goal_config(self.c19);fields={}
        ttk.Label(w,text='Checked = hard requirement. Other goals are weighted; lock-out is constraint only.').pack(anchor='w',padx=6)
        for key,(label,op,_,__,default,unit) in GOALS.items():
            f=self.row(w);enabled=tk.BooleanVar(value=key in cfg);v=tk.StringVar(value=str(cfg.get(key,default)));ttk.Checkbutton(f,text=label,variable=enabled,width=35).pack(side='left');ttk.Label(f,text='≥' if op=='min' else '≤').pack(side='left');ttk.Entry(f,textvariable=v,width=10).pack(side='left');ttk.Label(f,text=unit).pack(side='left');fields[key]=(enabled,v)
        def apply():
            try:
                goals=goal_config({'goal_constraints':{k:v.get() for k,(b,v) in fields.items() if b.get()}})
                def save():self.c19['goal_constraints']=goals;self.changed19()
                self.history_action('goal constraints',save);w.destroy()
            except (ValueError,TypeError) as e:messagebox.showerror('Invalid goal',str(e),parent=w)
        ttk.Button(w,text='Apply',command=apply).pack(pady=5)
    def optimizer_help(self):
        self.text_window('Optimizer workflow','1. Rough search: differential evolution samples joint coordinates across selected topology mounting regions; 2° screening, top leaders verified at 0.5° or finer.\n2. Load a verified result, or manually place a rough seed. Refine: local proportional scaling, individual and combined perturbations, multiple centres; 10 mm initial step.\n3. Fine polish: same local search with 2 mm initial step and larger budget.\nHard constraints reject infeasible candidates. Weighted global objectives are normalized; constrained goals are removed from the weighted score. Local compact search minimizes material length, using score as a tie breaker. Near misses are advice only. Missing constraint metrics fail; scan sampling is not continuous verification. Coordinate locks apply to the active topology. No guarantee of a global optimum.')
    def busy(self):return self._batch_cancel is not None or self._local_cancel is not None or self._opt is not None or self._refine_cancel is not None
    def rough_search(self):
        if self.busy():return self.status.set('Another operation is active.')
        return self.start_opt()
    def local_stage(self,fine):
        if self.busy():return self.status.set('Another operation is active.')
        if self.mechanism is None:return self.status.set('Load a mechanism or rough result first.')
        step=2. if fine else 10.;budget=max(int(self.c19.get('compact_budget',64)),96 if fine else 48)
        if not messagebox.askyesno('Fine polish' if fine else 'Refine',f'Use {step:g} mm initial step and {budget} trials? Other limits and locks remain unchanged.',parent=self.root):return
        self.c19.update(compact_step=step,compact_budget=budget);return self.start_compact()
    def refine(self):
        if self._batch_cancel is not None:return self.status.set('Cancel batch scan first.')
        return super().refine()
    def start_opt(self):
        if self._batch_cancel is not None:return self.status.set('Cancel batch scan first.')
        return super().start_opt()
    def start_compact(self):
        if self._batch_cancel is not None:return self.status.set('Cancel batch scan first.')
        return super().start_compact()
    def scan_everything(self):
        if self.busy():return self.status.set('Another operation is active.')
        if not self.designs:return self.status.set('No saved designs.')
        if not messagebox.askyesno('Scan everything','Rescan all saved mechanisms with their own saved geometry and settings, using current validation rules and ≤0.5° steps? Original library will be backed up. Active mechanism will not change.',parent=self.root):return
        try:
            initial=copy.deepcopy(self.designs);s=copy.deepcopy(self.settings());p=self.snapshot();curves=copy.deepcopy(self.all_curves);h=self.geometry_hash;planes={m:self.active_planes(m) for m in core.JOINTS};pairs={m:self.active_pair_clearances(m) for m in core.JOINTS}
        except Exception as e:return messagebox.showerror('Batch scan',str(e),parent=self.root)
        cancel=threading.Event();self._batch_cancel=cancel;q=queue.Queue();self.status.set('Batch scan started…')
        def worker():
            updated=[]
            for i,d in enumerate(initial):
                if cancel.is_set():break
                try:out=scan_saved(d,s,p,curves,h,planes,pairs)
                except Exception as e:
                    out=copy.deepcopy(d);r=complete_metrics(out,s);r['batch_error']=str(e);r['full_range_feasible']=False;out['signature']='BATCH_RESCAN_FAILED'
                updated.append(out);q.put(('progress',i+1))
            q.put(('done',updated))
        def poll():
            try:
                while True:
                    kind,val=q.get_nowait()
                    if kind=='progress':self.status.set(f'Scanning saved designs {val}/{len(initial)}');continue
                    self._batch_cancel=None
                    if cancel.is_set():return self.status.set('Batch cancelled; library unchanged.')
                    if self.designs!=initial:return self.status.set('Library changed during batch; results discarded.')
                    backup=self.designfile.with_name(self.designfile.stem+'_before_batch_'+datetime.now().strftime('%Y%m%d_%H%M%S_%f')+'.json');self.write_json(backup,{'designs':initial});self.write_json(self.designfile,{'designs':val});self.designs=val;self.update_library();errors=sum(bool(d['metrics'].get('batch_error')) for d in val);passed=sum(feasible(d['metrics']) for d in val);self.status.set(f'Batch complete: {passed} pass, {len(val)-passed-errors} fail, {errors} errors. Backup saved.');self.text_window('Batch scan summary','\n'.join(f'{d.get("name")}: '+(d['metrics'].get('batch_error') or ('PASS' if feasible(d['metrics']) else 'FAIL')+' | '+d['metrics'].get('batch_geometry_source','')) for d in val));return
            except queue.Empty:self.root.after(100,poll)
            except Exception as e:self._batch_cancel=None;messagebox.showerror('Batch scan',str(e),parent=self.root)
        threading.Thread(target=worker,daemon=True).start();self.root.after(100,poll)
    def cancel_batch(self):
        if self._batch_cancel:self._batch_cancel.set();self.status.set('Cancelling batch after current scan…')
    def close_viewer(self):
        self.cancel_batch();super().close_viewer()
    def import_shared_project(self):
        # Parent launches its own module. Keep imported projects on this release.
        archive=filedialog.askopenfilename(parent=self.root,filetypes=[('Project ZIP','*.zip')]);
        if not archive:return
        parent=filedialog.askdirectory(parent=self.root,title='Choose parent folder for imported project')
        if not parent:return
        from tkinter import simpledialog
        name=simpledialog.askstring('New project','New folder name',initialvalue='TAB_Hinge_Imported_'+datetime.now().strftime('%Y%m%d_%H%M%S'),parent=self.root)
        if not name:return
        try:
            if Path(name).name!=name or name in ('.','..') or '\\' in name or ':' in name:raise ValueError('Enter a simple new folder name.')
            dest=prev.prev.previous.import_project(archive,Path(parent)/name);subprocess.Popen([sys.executable,str(Path(__file__).resolve()),'--project',str(dest)]);self.status.set('Imported project opened separately: '+str(dest))
        except Exception as e:messagebox.showerror('Import failed',str(e),parent=self.root)

def resolve_project(root, requested):
    """Never move or copy data implicitly. The selected folder owns all saves."""
    folder=Path(requested).expanduser().resolve()
    if (folder/'TAB_Hinge_Section.csv').is_file():return folder
    if (folder.parent/'TAB_Hinge_Section.csv').is_file():
        answer=messagebox.askyesnocancel('Project geometry missing',f'No TAB_Hinge_Section.csv in:\n{folder}\n\nOpen the existing project in the parent folder instead?\n{folder.parent}',parent=root)
        if answer is None:return None
        if answer:return folder.parent
    while True:
        chosen=filedialog.askdirectory(parent=root,title='Select existing TAB Hinge project folder containing TAB_Hinge_Section.csv',initialdir=str(folder if folder.is_dir() else folder.parent),mustexist=True)
        if not chosen:return None
        folder=Path(chosen).resolve()
        if (folder/'TAB_Hinge_Section.csv').is_file():return folder
        messagebox.showerror('Geometry CSV missing','Select the folder containing TAB_Hinge_Section.csv and your saved JSON files.',parent=root)


if __name__=='__main__':
    parser=argparse.ArgumentParser();parser.add_argument('--project',type=Path,default=Path(__file__).resolve().parent);args=parser.parse_args();root=tk.Tk();root.withdraw()
    folder=resolve_project(root,args.project)
    if folder is None:root.destroy();raise SystemExit(0)
    root.deiconify()
    try:app=ViewerV38(root,folder)
    except Exception as e:messagebox.showerror('Viewer startup failed',str(e),parent=root);root.destroy();raise
    root.mainloop()
