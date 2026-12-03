"""V32.6 — seam lift-off clearance, routed rigid links and search recommendations."""
import argparse, copy, json, math, queue, threading, subprocess, sys, os, zipfile
from pathlib import Path
from datetime import datetime
import tkinter as tk
from tkinter import ttk, messagebox, filedialog, simpledialog
import numpy as np
from shapely.geometry import LineString, Point, Polygon
import TAB_Hinge_Viewer_V32_5 as prev
core=prev.core
VERSION='V32.6'
RULE='routed-links-and-liftoff-v1'
DEFAULTS=dict(closed_grace_deg=5., max_material_link=0., max_total_material=0., min_transmission=0., compact_budget=64, compact_step=10., compact_max_move=0., link_routes={})


def config6(c):
    c=c or {}; out={**copy.deepcopy(DEFAULTS),**{k:copy.deepcopy(c[k]) for k in DEFAULTS if k in c}}
    for k in DEFAULTS:
        if k=='link_routes':continue
        v=float(out[k]);limit=20 if k=='closed_grace_deg' else 90 if k=='min_transmission' else 500 if k=='compact_budget' else math.inf
        if not math.isfinite(v) or v<0 or v>limit:raise ValueError(f'Invalid {k} (0–{limit:g}).')
        if k=='compact_budget' and (v<1 or v!=int(v)):raise ValueError('Compact budget must be an integer 1–500.')
        if k=='compact_step' and v<=0:raise ValueError('Compact step must be positive.')
        out[k]=int(v) if k=='compact_budget' else v
    if not isinstance(out['link_routes'],dict):raise ValueError('Invalid link routes.')
    for mode, routes in out['link_routes'].items():
        if mode not in core.JOINTS or not isinstance(routes,dict):raise ValueError('Unknown routed topology.')
        for name,coords in routes.items():
            if len(core.physical_link_segments(mode).get(name,()))!=1:raise ValueError('Drawn routing supports binary moving links only.')
            validate_route(coords)
    return out


def validate_route(coords):
    p=np.asarray(coords,float)
    if p.ndim!=2 or p.shape[1]!=2 or not 2<=len(p)<=32 or not np.isfinite(p).all() or np.max(np.abs(p))>100:raise ValueError('Route needs 2–32 finite local vertices (within 100 pin spans).')
    if not np.allclose(p[0],[0,0],atol=1e-10,rtol=0) or not np.allclose(p[-1],[1,0],atol=1e-10,rtol=0):raise ValueError('Route must start/end at its two pins.')
    if np.any(np.linalg.norm(np.diff(p,axis=0),axis=1)<1e-8) or not LineString(p).is_simple:raise ValueError('Route cannot double back, repeat vertices or cross itself.')
    p[0]=[0,0];p[-1]=[1,0]
    return p


def encode_route(a,b,waypoints):
    a,b=np.asarray(a,float),np.asarray(b,float);d=b-a;den=float(d@d)
    if den<=1e-12:raise ValueError('Pins coincide.')
    v=np.asarray([a,*waypoints,b],float)-a;n=np.array([-d[1],d[0]])
    return validate_route(np.column_stack([v@d/den,v@n/den])).tolist()


def route_points(a,b,route):
    a,b=np.asarray(a,float),np.asarray(b,float);d=b-a;p=validate_route(route)
    return a+p[:,0,None]*d+p[:,1,None]*np.array([-d[1],d[0]])


def route_for(mode,name,s):
    return s.get('v19',{}).get('link_routes',{}).get(mode,{}).get(name)


def member_lines(mode,name,points,s):
    edges=core.physical_link_segments(mode)[name];route=route_for(mode,name,s)
    if route is not None:
        if len(edges)!=1:raise ValueError('Only binary links can be routed.')
        a,b=edges[0];return [route_points(points[a],points[b],route)] if a in points and b in points else []
    return [np.asarray([points[a],points[b]],float) for a,b in edges if a in points and b in points]


def member_lengths(m,s):
    return {name:sum(float(LineString(p).length) for p in member_lines(m.mode,name,m.p,s)) for name in core.physical_link_segments(m.mode)}


def length_limits(m,s):
    lengths=member_lengths(m,s);c=config6(s.get('v19',{}));total=sum(lengths.values());fail=[]
    if c['max_material_link']:
        fail.extend(f'{k}: material length {v:.1f} > {c["max_material_link"]:g} mm' for k,v in lengths.items() if v>c['max_material_link']+1e-7)
    if c['max_total_material'] and total>c['max_total_material']+1e-7:fail.append(f'Total material length {total:.1f} > {c["max_total_material"]:g} mm')
    return lengths,total,fail


_old_geoms=core.App.moving_link_geometries
_old_pairs=core.Engine19.collision_pairs
_old_pin=core.tab_link_contact_shape
_old_check=core.check19
_old_branches=core.App.branches
_old_eval=core.Engine19.evaluate
_old_feasible=core.full_range_feasible
_old_report=core.pose_contact_report
_old_validate_snapshot=core.validate_candidate_snapshot
_old_validate_candidate=prev.previous.validate_candidate
_old_payload=prev.previous.check_project_payload


def moving_geometries(self,r,m,s):
    bodies=_old_geoms(self,r,m,s)
    if m is None:return bodies
    for name in core.physical_link_segments(m.mode):
        if route_for(m.mode,name,s) is None:continue
        key='Link '+name
        if key not in bodies:continue
        g=core.unary_union([LineString(p) for p in member_lines(m.mode,name,r[3],s)])
        width=float(s.get('link_half_width',0.))
        if width:g=g.buffer(width,quad_segs=16)
        bodies[key]=(bodies[key][0],g)
    return bodies


def routed_pin(name,shape,tab,r,m,s,skin,interior):
    route=route_for(m.mode,name.removeprefix('Link '),s)
    if route is None:return _old_pin(name,shape,tab,r,m,s,skin,interior)
    R,T,_,j,_=r;carrier=set(core.carrier_edge(m.mode));allowed=set()
    a,b=core.physical_link_segments(m.mode)[name.removeprefix('Link ')][0]
    points=route_points(j[a],j[b],route);p=(points-T)@R
    radius=max(core.PIN_NUMERICAL_CUT,float(s.get('link_half_width',0))+float(s.get('obstacle_half_width',0))+float(s.get('joint_relief_radius',0))+core.required_clearance(f'{name} vs TAB',s)+core.PIN_NUMERICAL_CUT)
    hits=LineString(p).intersection(skin);exact=[]
    for k,i,n in ((a,0,1),(b,-1,-2)):
        if k not in carrier:continue
        pin=Point(p[i]);dist=skin.distance(pin)
        if dist<=core.PIN_CONTACT_TOL:
            if not core.tab_pin_departure(p[i],p[n],skin,interior):return shape,'Routed link departs shared pin through TAB exterior'
            exact.append(pin);allowed.add(k)
        elif dist<=radius and interior is not None and interior.contains(pin) and not skin.covers(pin):allowed.add(k)
    if not hits.is_empty:
        if not exact or not hits.difference(core.unary_union([q.buffer(core.PIN_CONTACT_TOL) for q in exact])).is_empty:return shape,'Physical routed-link/TAB crossing beyond shared pin'
    if not allowed:return shape,'Mandatory routed TAB/link check (all planes)'
    effective=shape.difference(core.unary_union([Point(j[k]).buffer(radius,quad_segs=24) for k in allowed]))
    return (shape,'Routed link entirely inside pin footprint') if effective.is_empty else (effective,'Inward routed attachment footprint; remaining route checked')


def check_placement(points,mode,s,geo,partial=False):
    # Keep all previous mounting, pin, region and span checks; replace only
    # straight centreline interior checks for routed binary members.
    c=s.get('v19',{});routes=c.get('link_routes',{}).get(mode,{})
    if not routes:return _old_check(points,mode,s,geo,partial)
    config6(c);bands=core.role_regions(geo,s);ground=core.ground_joint_keys(mode);carrier=set(core.carrier_edge(mode));deck=core.canopy_deck(geo,c) if 'TAB' in geo else None
    for k,v in points.items():
        role='BAB' if k in ground else 'TAB' if k in carrier else 'Internal';p=Point(v)
        if deck is not None and core.vehicle(v,c)[1]>deck+1e-6:raise ValueError(f'{k}: above canopy mounting deck (Z={deck:.2f} mm)')
        if role in bands and not bands[role].covers(p):raise ValueError(f'{k}: outside {role} mounting region')
        if bands and not Polygon(c['interior']).buffer(1e-7).covers(p):raise ValueError(f'{k}: outside interior design space')
        for reg in c.get('regions',[]):
            if reg.get('when','Closed')!='Closed' or reg['role'] not in ('All joints',role):continue
            planes=core.joint_planes(mode,k,s)
            if reg['plane']!='ALL' and 'ALL' not in planes and reg['plane'] not in planes:continue
            if Polygon(reg['points']).covers(p)==reg['exclude']:raise ValueError(f'{k}: violates region {reg["name"]}')
    if bands:
        outer=core.below_deck(Polygon(c['interior']),geo,c).buffer(1e-7)
        for name in core.physical_link_segments(mode):
            for p in member_lines(mode,name,points,s):
                if not outer.covers(LineString(p)):raise ValueError(f'{name}: closed routed link leaves interior')
    for i,(k,p) in enumerate(points.items()):
        for l,q in list(points.items())[i+1:]:
            if np.linalg.norm(np.asarray(p)-q)<c.get('spacing',0.):raise ValueError(f'{k}/{l}: minimum joint spacing')
    for a,b in core.topology_edges(mode):
        if a not in points or b not in points or (a in ground and b in ground):continue
        d=np.linalg.norm(np.asarray(points[a])-points[b]);
        if d<c.get('min_link',0.) or (c.get('max_link',0.) and d>c['max_link']):raise ValueError(f'{a}{b}: link length limit')


def grace_active(r,theta,s,m):
    # Only actual linkage-driven poses, not arbitrary manual translations.
    g=float(s.get('v19',{}).get('closed_grace_deg',0.))
    return s.get('release_rule')==RULE and s.get('seam',False) and m is not None and bool(r[3]) and 0<abs(theta)<=g+1e-10


def collision_pairs(self,r,theta,s,m):
    pairs=_old_pairs(self,r,theta,s,m);key='TAB vs BAB'
    if key in pairs and grace_active(r,theta,s,m):
        a,b=pairs[key];gap=float(a.distance(b))
        # Only waive insufficient clearance for separated surfaces. Never waive
        # an actual overlap/contact at nonzero angle, even with buffer widths.
        if not a.intersects(b) and gap>1e-7 and gap+1e-9<core.required_clearance(key,s):pairs.pop(key)
    return pairs


def branches(self,m,s):
    if s.get('release_rule')!=RULE or not s.get('seam') or not s.get('v19',{}).get('closed_grace_deg'):return _old_branches(self,m,s)
    g=float(s['v19']['closed_grace_deg']);out=[]
    for end in (float(s['lo']),float(s['hi'])):
        extent=abs(end);n=math.ceil(extent/float(s['step']));angles=list(np.linspace(0,extent,n+1));edge=min(extent,g)
        if edge>0:angles.extend(np.linspace(0,edge,math.ceil(edge/.5)+1));angles.append(min(.1,edge))
        if extent>g:angles.append(min(extent,g+.001))
        branch=[]
        for a in sorted(set(float(x) for x in angles)):
            a=math.copysign(a,end);pose=m.solve_tab(a)
            if pose is None:break
            branch.append((a,pose[1]))
        out.append(branch)
    return out


def report(geo,r,theta,s,m):
    rows=_old_report(geo,r,theta,s,m)
    for row in rows:
        if row['pair']=='TAB vs BAB' and row['status']=='EXEMPT' and grace_active(r,theta,s,m) and not row['raw_contact']:
            row['reason']='Closed lift-off grace: separated TAB/BAB surfaces; clearance waived until grace angle'
    return rows


def candidate_config(d):
    """A legacy candidate must not inherit a different candidate's bent links."""
    saved=d.get('metrics',{}).get('settings',{}).get('v19') or {}
    snapshot=(d.get('geometry_snapshot') or {}).get('v19_requirements') or {}
    return config6({**saved,**snapshot})


def validate_snapshot(viewer,m,d,p):
    cfg=candidate_config(d);d=copy.deepcopy(d);p=copy.deepcopy(p)
    settings=d.setdefault('metrics',{}).setdefault('settings',{});settings['v19']={**(settings.get('v19') or {}),**cfg}
    p['v19_requirements']={**(p.get('v19_requirements') or {}),**cfg}
    return _old_validate_snapshot(viewer,m,d,p)


def validate_candidate(d):
    result=_old_validate_candidate(d);candidate_config(d);return result


def check_payload(files):
    result=_old_payload(files)
    if prev.previous.PROJECT_FILES[3] in files:config6(prev.previous.checked_json(files[prev.previous.PROJECT_FILES[3]]))
    return result


def feasible(r):
    return _old_feasible(r) and not r.get('extra_constraint_failed',False)


def evaluate(self,m,s):
    if s.get('release_rule')!=RULE:return _old_eval(self,m,s)
    config=config6(s.get('v19',{}));lengths,total,fail=length_limits(m,s)
    # Reject length-limited candidates before expensive motion evaluation in
    # the compact search; regular scans still give full diagnostics.
    r=_old_eval(self,m,s);v=r['v19_metrics'];v['pin_span_length']=v['length'];v['length']=total;v['min_link']=min(lengths.values());v['max_link']=max(lengths.values());v['member_material_lengths']=lengths
    mass=r['settings']['v19'].get('link_linear_mass_kg_m');v['estimated_link_mass_kg']=None if mass is None else total/1000*float(mass)
    q=r['best'].get('quality');minimum=config['min_transmission']
    if minimum and (q is None or q+1e-7<minimum):fail.append(f'Transmission angle {q if q is not None else "unavailable"} below {minimum:g}°')
    r['extra_constraints']=fail;r['extra_constraint_failed']=bool(fail);r['full_range_feasible']=feasible(r)
    score=core.score19(r,r['settings']['v19']);dip=max(0.,-((r.get('opening_path') or {}).get('worst_margin') or 0.))
    r['score19']=max(0.,score-min(100.,2*dip)-min(100.,10*len(fail)))
    return r

core.App.moving_link_geometries=moving_geometries;core.Engine19.moving_link_geometries=moving_geometries
core.tab_link_contact_shape=routed_pin;core.check19=check_placement;core.Engine19.collision_pairs=collision_pairs
core.validate_candidate_snapshot=validate_snapshot;prev.previous.validate_candidate=validate_candidate;prev.previous.check_project_payload=check_payload
core.App.branches=branches;core.Engine19.branches=branches;core.pose_contact_report=report;core.Engine19.evaluate=evaluate;core.full_range_feasible=feasible


def rejection(r):
    reasons=[]
    if r.get('path_failed'):reasons.append('Opening path dips')
    if r.get('direction_failed'):reasons.append('Initial opening direction')
    if r.get('target_failed'):reasons.append('Opening target')
    if r.get('access_failed'):reasons.append('Access')
    if r.get('hits'):reasons.append('Collision / clearance')
    if r.get('extra_constraint_failed'):reasons.extend(r.get('extra_constraints',[]))
    return reasons or (['Unreachable / incomplete'] if not feasible(r) else [])


def search6(m,s,geo,budget=64,step=10.,seed=42,locks=None,cancel=None,progress=lambda n,k:None):
    """Search around both feasible and promising infeasible designs; never apply a failure."""
    cfg=config6(s.get('v19',{}));s=copy.deepcopy(s);s.update(release_rule=RULE,opening_path_rule=prev.PATH_RULE,auto_upward_direction=False)
    if not 1<=int(budget)<=500 or not math.isfinite(step) or step<=0:raise ValueError('Budget 1–500, positive step required.')
    base=m.serial();free=[(k,i) for k in base for i in range(2) if not (locks or {}).get(k,[False,False])[i]];rng=np.random.default_rng(seed);engine=core.Engine19(geo)
    fine=dict(s,step=min(.5,float(s['step'])));coarse=dict(s,step=min(2.,max(.5,float(s['step']))));seen=set();stats={};best=None;near=None;baseline=None;n=0
    def cancelled():return cancel is not None and cancel.is_set()
    def count(reason):stats[reason]=stats.get(reason,0)+1
    def rank_near(item):
        candidate,r,total=item[:3];b=r['best'];path=r.get('opening_path',{})
        return (min(b['safe'],s['target']),-len(rejection(r)),-max(0.,-(path.get('worst_margin') or 0.)),-r['hits']/max(1,r.get('total',r['hits'])),r.get('clearance_margin') or 0.,r['score19'],-total)
    def trial(p,initial=False):
        nonlocal best,near,baseline,n
        if cancelled():return
        for k in base:
            for i in range(2):
                if (k,i) not in free:p[k][i]=base[k][i]
            maxmove=cfg['compact_max_move'];delta=np.asarray(p[k])-base[k];d=np.linalg.norm(delta)
            if maxmove and d>maxmove:p[k]=(np.asarray(base[k])+delta*(maxmove/d)).tolist()
        key=tuple(round(x,7) for k in base for x in p[k]);
        if key in seen:return
        seen.add(key);n+=1
        try:
            candidate=core.Mechanism(m.mode,p);lengths,total,limits=length_limits(candidate,s)
            if limits and not initial:
                for reason in limits:count(reason.split(':')[0]+' length limit')
                return
            r=engine.evaluate(candidate,fine if initial else coarse)
            if feasible(r) and not initial and coarse['step']!=fine['step']:
                if cancelled():return
                r=engine.evaluate(candidate,fine)
            item=(candidate,r,total)
            if initial:baseline=item
            if feasible(r):
                if best is None or (total,-r['score19'])<(best[2],-best[1]['score19']):best=item
            else:
                for why in rejection(r):count(why)
                rank=rank_near(item)
                if near is None or rank>near[3]:near=(*item,rank)
        except (ValueError,ArithmeticError,KeyError,TypeError) as e:count(str(e))
    trial(copy.deepcopy(base),True);attempts=0;cursor=0
    while free and n<budget+1 and attempts<budget*10 and not cancelled():
        i=attempts;attempts+=1;source=(best or near or (m,))[0] if i%7!=6 else m;p=source.serial();h=step*max(.125,.5**(i//max(12,4*len(free))))
        if i%7==0 and len(free)==2*len(base):
            end=s['hi'] or s['lo'];samples=core.scale_path_samples(source,end,count=11);anchor=core.path_fit_scale_centre(source,samples);factor=1-max(.005,.04*h/step)
            try:_,scaled,_=core.feasible_scale_centre(source,samples,factor,lambda c:engine.validate_region(c.p,dict(s,mode19=c.mode)));p=scaled.serial()
            except (ValueError,TypeError):p=core.scale_mechanism_points(m.mode,p,factor,anchor)
        elif i%7 in (4,5,6):
            for k,j in free:
                if rng.random()<.6:p[k][j]+=float(rng.uniform(-h,h))
        else:
            k,j=free[(cursor//2)%len(free)];p[k][j]+=h*(1 if cursor%2==0 else -1);cursor+=1
        trial(p);progress(min(budget,max(0,n-1)),budget)
    # Verify the near miss at the same resolution before offering coordinates.
    if near and not cancelled() and (near[1]['settings']['step']>fine['step']):
        try:
            r=engine.evaluate(near[0],fine);item=(near[0],r,near[2]);near=(*item,rank_near(item));
            if feasible(r) and (best is None or near[2]<best[2]):best=near[:3]
        except (ValueError,ArithmeticError,KeyError,TypeError):near=None
    if baseline and not feasible(baseline[1]) and (near is None or rank_near(baseline)>near[3]):near=(*baseline,rank_near(baseline))
    return dict(baseline=baseline,best=best,near=near,rejected=stats,evaluations=n,cancelled=cancelled())


def recommendation_text(m,result,s):
    lines=[f"Evaluations: {result['evaluations']} (baseline included). Fine rescans are additional."]
    base=result.get('baseline');best=result.get('best');near=result.get('near');chosen=best or near
    if base:
        b=base[1];lines.append(f"Original: {base[2]:.1f} mm material | safe {b['best']['safe']:.2f}° | {b['hits']} failing poses")
    if chosen:
        candidate,r,length=chosen[:3];b=r['best'];passed=feasible(r)
        lines.append(f"\n{'VERIFIED FEASIBLE' if passed else 'NEAR MISS — DO NOT APPLY AS FEASIBLE'}: {length:.1f} mm | safe {b['safe']:.2f}° | transmission {b.get('quality')}° | {r['hits']} failing poses")
        if b.get('first'):lines.append(f"First collision at {b['first']['angle']:.2f}°: "+', '.join(b['first']['groups']))
        path=r.get('opening_path',{});
        if path.get('first_angle') is not None:lines.append(f"First dip {path['first_angle']:.2f}°, worst margin {path.get('worst_margin')} mm")
        lines.extend(rejection(r));lines.append('\nRecommended coordinates (vehicle mm):\nJoint       Y          Z         ΔY         ΔZ')
        c=s['v19']
        for k,p in candidate.p.items():
            old=core.vehicle(m.p[k],c);new=core.vehicle(p,c);d=new-old;lines.append(f'{k:5} {new[0]:10.2f} {new[1]:10.2f} {d[0]:10.2f} {d[1]:10.2f}')
        lengths=r.get('v19_metrics',{}).get('member_material_lengths',{});lines.append('\nMember lengths: '+', '.join(f'{k} {v:.1f} mm' for k,v in lengths.items()))
        if not passed and candidate.serial()==m.serial():lines.append('No improvement over the original was verified. The coordinates above are the baseline, not a new design.')
        if not passed:lines.append('Inspect the named failing pair at its first angle. Adjust a route or an unlocked pivot, then rescan; this is not an accepted candidate.')
    else:lines.append('No evaluable candidate. Review mounting and length limits, and coordinate locks.')
    if result['rejected']:lines.append('\nMost common rejection reasons:');lines.extend(f'{k}: {v}' for k,v in sorted(result['rejected'].items(),key=lambda kv:-kv[1])[:8])
    return '\n'.join(lines)


class ViewerV36(prev.ViewerV35):
    def __init__(self,root,folder=None):
        self._route_draw=None
        super().__init__(root,folder);prev.previous.VERSION=VERSION
        self.c19.update(config6(self.c19));root.title('Blue Sky Solar | TAB hinge V32.6 — routed links and lift-off')
        menu=root.nametowidget(root.cget('menu'));tools=next((root.nametowidget(menu.entrycget(i,'menu')) for i in range(menu.index('end')+1) if menu.type(i)=='cascade' and menu.entrycget(i,'label')=='Tools'),None)
        if tools is not None:
            tools.add_separator();tools.add_command(label='Draw rigid link…',command=self.draw_link);tools.add_command(label='Straighten link…',command=self.straighten_link);tools.add_command(label='Lift-off / optimizer settings…',command=self.options6)
        f=self.row(self.opt_tab);ttk.Button(f,text='Search settings…',command=self.options6).pack(side='left');ttk.Button(f,text='Compact search',command=self.start_compact).pack(side='left',padx=4);ttk.Button(f,text='Recommendations',command=self.show_advice).pack(side='left')
        self.status.set('V32.6 | Draw rigid link and lift-off/search settings in Tools.');self.invalidate();self.update_library();self.refresh()
    def settings(self):
        s=super().settings();s['release_rule']=RULE;s['v19'].update(config6(s['v19']));return s
    def load_design(self):
        i=self.chosen()
        if i is None:return super().load_design()
        def load():
            old=copy.deepcopy(self.c19);cfg=candidate_config(self.designs[i]);self.c19.update(cfg)
            try:
                super(ViewerV36,self).load_design()
                if self._candidate_load_ok:self.c19.update(cfg);self.save_state();self.refresh()
                else:self.c19=old;self.sync_fields();self.refresh()
            except Exception:
                self.c19=old;self.sync_fields();self.refresh();raise
        return self.history_action('load candidate',load)

    def options6(self):
        w=tk.Toplevel(self.root);w.title('Lift-off and optimization constraints');w.transient(self.root);cfg=config6(self.c19);fields={}
        cfg.update({k:float(self.c19.get(k,0)) for k in ('min_link','max_link','spacing')})
        entries=[('Min pin-to-pin length (mm)','min_link'),('Max pin-to-pin length (mm)','max_link'),('Min joint spacing (mm)','spacing'),('TAB/BAB grace (°; 0 = off)','closed_grace_deg'),('Max member material length (mm)','max_material_link'),('Max total material length (mm)','max_total_material'),('Min transmission angle (°)','min_transmission'),('Compact trial budget','compact_budget'),('Initial search step (mm)','compact_step'),('Max pivot shift in compact search (mm)','compact_max_move')]
        for label,k in entries:
            f=ttk.Frame(w,padding=4);f.pack(fill='x');ttk.Label(f,text=label,width=42).pack(side='left');v=tk.StringVar(value=str(cfg[k]));fields[k]=v;ttk.Entry(f,textvariable=v,width=10).pack(side='left')
        ttk.Label(w,text='0 disables optional limits. Grace requires the TAB/BAB seam option.\nActual contact remains a failure; original pin-span limits still apply.',justify='left').pack(padx=8,pady=5)
        def apply():
            try:
                updated=config6(dict(cfg,**{k:v.get() for k,v in fields.items()}))
                for k in ('min_link','max_link','spacing'):
                    v=float(fields[k].get())
                    if not math.isfinite(v) or v<0:raise ValueError('Pin limits and spacing must be finite and nonnegative.')
                    updated[k]=v
                if updated['max_link'] and updated['min_link']>updated['max_link']:raise ValueError('Minimum span exceeds maximum span.')
                def save():self.c19.update(updated);self.sync_fields();self.changed19()
                self.history_action('lift-off/search settings',save);w.destroy()
            except (ValueError,TypeError) as e:messagebox.showerror('Invalid setting',str(e),parent=w)
        ttk.Button(w,text='Apply',command=apply).pack(pady=8)
    def select_member(self,title):
        if self.mechanism is None:self.status.set('Load a mechanism first.');return None
        names=[k for k,e in core.physical_link_segments(self.mechanism.mode).items() if len(e)==1]
        name=simpledialog.askstring(title,'Binary moving link: '+', '.join(names),parent=self.root)
        if name is None:return None
        name=name.strip().upper()
        if name not in names:messagebox.showerror(title,'Select one of '+', '.join(names),parent=self.root);return None
        return name
    def draw_link(self):
        name=self.select_member('Draw rigid link')
        if name is None:return
        self.stop_play();self.cancel_picking();self.reset();self.edit.set(False);self.drive.set('Mechanism');self.angle.set(0.)
        self._route_draw=(self.mechanism.mode,name,self.mechanism.serial(),[]);self.status.set(f'{name}: click waypoints between the pins; right-click to finish; Esc cancels.');self.refresh()
    def cancel_picking(self,*a,**k):
        self._route_draw=None;return super().cancel_picking(*a,**k)
    def click(self,e):
        draw=self._route_draw
        if draw is None:return super().click(e)
        if e.inaxes!=self.ax or self.toolbar.mode:return
        mode,name,points,way=draw
        if self.mechanism is None or self.mechanism.mode!=mode or self.mechanism.serial()!=points:self._route_draw=None;return self.status.set('Mechanism changed; route cancelled.')
        if e.button==1 and e.xdata is not None:
            if len(way)>=30:return self.status.set('Maximum 30 intermediate points. Right-click to finish.')
            way.append([float(e.xdata),float(e.ydata)]);self.refresh();return
        if e.button==3:
            a,b=core.physical_link_segments(mode)[name][0]
            try:
                route=encode_route(points[a],points[b],way);updated=copy.deepcopy(self.c19.get('link_routes',{}));updated.setdefault(mode,{})[name]=route
                config6(dict(self.c19,link_routes=updated));s=self.settings();s['v19']['link_routes']=updated;core.check19(self.mechanism.p,mode,s,self.collision_geometry())
                self._route_draw=None
                def save():self.c19['link_routes']=updated;self.changed19()
                self.history_action('draw rigid link',save);self.status.set(f'{name} routed. Pin geometry unchanged; run a fresh scan.')
            except (ValueError,TypeError) as ex:messagebox.showerror('Invalid link route',str(ex),parent=self.root)
    def straighten_link(self):
        name=self.select_member('Straighten link')
        if name is None:return
        def save():self.c19.get('link_routes',{}).get(self.mechanism.mode,{}).pop(name,None);self.changed19()
        self.history_action('straighten link',save)
    def draw_joints(self,j,m):
        super().draw_joints(j,m)
        if not m or not hasattr(self,'_ground_ref') or not hasattr(self,'c19'):return
        s={'v19':self.c19};ground=core.ground_joint_keys(m.mode);real=[];colors=[]
        for i,(a,b) in enumerate(m.links()):
            if a not in j or b not in j or (a in ground and b in ground):continue
            name=next((k for k,edges in core.physical_link_segments(m.mode).items() if edges==((a,b),) or edges==((b,a),)),None)
            route=route_for(m.mode,name,s) if name else None
            if route is not None:
                x,y=core.physical_link_segments(m.mode)[name][0];p=route_points(j[x],j[y],route);real.append(p)
                art=self.link_labels[i];art.xy=p[len(p)//2];art.set_text(f'{name} routed {LineString(p).length:.1f}')
            else:real.append([j[a],j[b]])
            colors.append(core.edge_color(m.mode,(a,b)))
        self.link_artist.set_segments(real);self.link_artist.set_color(colors)
        draw=self._route_draw
        if draw and self.mechanism and draw[0]==m.mode:
            a,b=core.physical_link_segments(m.mode)[draw[1]][0];p=np.array([draw[2][a],*draw[3],draw[2][b]]);self.link_artist.set_segments(real+[p]);self.link_artist.set_color(colors+['#e11d94']);self.link_artist.set_visible(True)
    def scan_text(self,r):
        text=super().scan_text(r)
        if r and r.get('settings',{}).get('release_rule')==RULE:
            text+='\nLift-off grace: %.2f° (TAB/BAB clearance only)'%r['settings']['v19'].get('closed_grace_deg',0.)
            text+=' | Material length %.1f mm'%r.get('v19_metrics',{}).get('length',0.)
            if r.get('extra_constraints'):text+='\nLimits: '+'; '.join(r['extra_constraints'])
        return text
    def advice(self,r):
        text=super().advice(r)
        if r.get('extra_constraints'):text+='\nConstraint failures: '+'; '.join(r['extra_constraints'])
        b=r['best'];f=b.get('first')
        if f and 'TAB vs BAB' in f['groups']:text+='\nCheck the actual seam lift-off. Increase grace only for positive separation, not physical overlap.'
        if f and any('Link ' in k for k in f['groups']):text+='\nTry a routed rigid member for the named link; its pins remain unchanged. Verify its entire sweep.'
        return text
    def show_advice(self):
        selected=self.opt_list.curselection() if hasattr(self,'opt_list') else ()
        if selected and selected[0]<len(self._results):
            mode,p,r=self._results[selected[0]];m=core.Mechanism(mode,p);cfg=r['settings']['v19'];origin=self.mechanism if self.mechanism and self.mechanism.mode==mode else m
            result=dict(evaluations=0,baseline=None,best=(m,r,r['v19_metrics']['length']),near=None,rejected={})
            text=recommendation_text(origin,result,r['settings']).replace('Evaluations: 0 (baseline included). Fine rescans are additional.','Selected global-search result; offsets relative to current same-topology mechanism (or zero if topology differs).')
            return self.text_window('Global search recommendation',text)
        r=self.scan_result
        if not r:return self.status.set('Run a scan or compact search first.')
        self.text_window('Mechanism recommendations',self.advice(r)+'\n\n'+self.scan_text(r))
    def text_window(self,title,text):
        w=tk.Toplevel(self.root);w.title(title);w.geometry('720x500');f=ttk.Frame(w);f.pack(fill='both',expand=True);t=tk.Text(f,wrap='word',font=('Consolas',10));bar=ttk.Scrollbar(f,command=t.yview);t.configure(yscrollcommand=bar.set);bar.pack(side='right',fill='y');t.pack(fill='both',expand=True);t.insert('1.0',text);t.configure(state='disabled');return w
    def start_adaptive_compact(self):
        if self._local_cancel is not None or self._opt is not None or self._refine_cancel is not None:return self.status.set('Another optimization is active.')
        if not self.mechanism:return self.status.set('Load a mechanism first.')
        if not self.save_opt_inputs():return
        try:
            cfg=config6(self.c19);s=copy.deepcopy(self.settings());geo=self.collision_geometry();m=core.Mechanism(self.mechanism.mode,self.mechanism.serial());sig=self.signature();locks=copy.deepcopy(self.c19.get('locks',{}));seed=int(self.c19.get('seed',42))
            if not {'TAB','BAB'}<=set(geo):raise ValueError('Classify TAB and BAB first.')
        except Exception as e:return messagebox.showerror('Compact search',str(e),parent=self.root)
        budget=cfg['compact_budget'];step=cfg['compact_step'];q=queue.Queue();cancel=threading.Event();self._local_cancel=cancel;self.stop_play()
        def worker():
            try:q.put(('done',search6(m,s,geo,budget,step,seed,locks,cancel,lambda n,k:q.put(('progress',(n,k))))))
            except Exception as e:q.put(('error',str(e)))
        def poll():
            try:
                while True:
                    kind,res=q.get_nowait()
                    if kind=='progress':self.status.set(f'Compact search {res[0]}/{res[1]}');continue
                    self._local_cancel=None
                    if kind=='error':raise ValueError(res)
                    if cancel.is_set():return self.status.set('Cancelled; design unchanged.')
                    if self.signature()!=sig or self.settings()!=s or self.mechanism is None or self.mechanism.serial()!=m.serial():return self.status.set('Project changed during search; result discarded.')
                    w=self.text_window('Compact search recommendations',recommendation_text(m,res,s));best=res['best']
                    if best and best[0].serial()!=m.serial() and (not res['baseline'] or not feasible(res['baseline'][1]) or best[2]<res['baseline'][2]-1e-6):
                        def apply():
                            if self.signature()!=sig or self.settings()!=s or self.mechanism is None or self.mechanism.serial()!=m.serial():return messagebox.showerror('Stale result','Project changed; rerun search.',parent=w)
                            self.install_mechanism(best[0]);self.save_state();w.destroy();self.status.set('Verified compact candidate applied; save as a new design.')
                        ttk.Button(w,text='Apply verified candidate',command=apply).pack(pady=5)
                    self.status.set(f'Compact search finished: {res["evaluations"]} evaluations.');return
            except queue.Empty:self.root.after(100,poll)
            except Exception as e:self._local_cancel=None;messagebox.showerror('Compact search',str(e),parent=self.root)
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
            dest=prev.previous.import_project(archive,Path(parent)/name);subprocess.Popen([sys.executable,str(Path(__file__).resolve()),'--project',str(dest)]);self.status.set('Imported project opened separately: '+str(dest))
        except Exception as e:messagebox.showerror('Import failed',str(e),parent=self.root)
    def export_diagnostics(self):
        base=self.folder/'TAB_Hinge_Diagnostics';before=set(base.glob('*.zip'));opener=self.open_folder;self.open_folder=lambda p:None
        try:super().export_diagnostics()
        finally:self.open_folder=opener
        new=set(base.glob('*.zip'))-before
        if len(new)==1:
            path=new.pop();tmp=path.with_suffix('.tmp')
            try:
                with zipfile.ZipFile(path) as old,zipfile.ZipFile(tmp,'w',zipfile.ZIP_DEFLATED) as z:
                    for info in old.infolist():
                        data=old.read(info.filename)
                        if info.filename=='diagnostic.json':
                            d=json.loads(data);d['version']=VERSION;d['release_settings']=config6(self.c19);data=json.dumps(d,indent=2).encode()
                        z.writestr(info.filename,data)
                    z.write(Path(__file__),'TAB_Hinge_Viewer_V32_6.py')
                os.replace(tmp,path);self.status.set('V32.6 diagnostic saved: '+str(path));opener(base)
            except Exception as e:self.status.set('Diagnostic saved; V32.6 append failed: '+str(e))
            finally:tmp.unlink(missing_ok=True)

if __name__=='__main__':
    parser=argparse.ArgumentParser();parser.add_argument('--project',type=Path,default=Path(__file__).resolve().parent);args=parser.parse_args();root=tk.Tk()
    try:app=ViewerV36(root,args.project)
    except Exception as e:messagebox.showerror('Viewer startup failed',str(e),parent=root);root.destroy();raise
    root.mainloop()
