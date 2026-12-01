"""Blue Sky Solar TAB hinge synthesis viewer. Python 3.10+; tkinter, numpy,
pandas, matplotlib, shapely. Run alongside TAB_Hinge_Section.csv.
All joint coordinates refer to the closed, recentered drawing in mm.
"""
import csv, json, hashlib, math
from pathlib import Path
import numpy as np
import pandas as pd
import tkinter as tk
from tkinter import ttk, messagebox, simpledialog
from matplotlib.figure import Figure
from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg, NavigationToolbar2Tk
from matplotlib.collections import LineCollection
from matplotlib.ticker import MultipleLocator
try:
    from shapely.geometry import LineString, MultiLineString, Point, Polygon
    from shapely.ops import polygonize, unary_union, nearest_points
    from shapely.affinity import affine_transform
except ImportError:
    MultiLineString = LineString = None

SCALE = 1.0  # Change only after verifying the CATIA dimension.
COLORS = {'Unassigned':'#a0a0a0','TAB':'#2563eb','BAB':'#008578',
          'Roll cage':'#d32239','Internal structure':'#b46a00','Chassis':'#64748b'}
JOINTS = {'4-bar': ('A','D','B','C'), 'Watt I': ('A','D','B','C','E','F','G'), 'Watt II': ('A','D','B','C','E','F','G'), 'Stephenson III': ('A','D','B','C','E','F','G')}

def role(mode,k):
    if mode=='Watt I':
        return {'A':'fixed input pivot','D':'fixed ternary rocker pivot','B':'input / ternary coupler joint',
                'C':'shared joint of both ternary links','E':'TAB pivot on ternary BCE',
                'F':'dyad pivot on ternary DCF','G':'TAB / connecting dyad joint'}[k]
    if k=='E' and mode=='Watt II': return 'point rigidly attached to rocker CD'
    return DESCRIPTIONS[k]
DESCRIPTIONS = {'A':'fixed input pivot','D':'fixed output pivot (first loop)',
    'B':'input / first coupler joint','C':'first coupler / rocker joint',
    'E':'point rigidly attached to first coupler BC',
    'F':'second dyad moving joint','G':'fixed second-loop pivot'}
def topology_edges(mode):
    base=[('A','D'),('A','B'),('B','C'),('C','D')]
    if mode=='4-bar': return base
    if mode=='Watt I':
        return base+[('B','E'),('C','E'),('D','F'),('C','F'),('E','G'),('F','G')]
    return base+[('A','G'),('D' if mode=='Watt II' else 'B','E'),('C','E'),('E','F'),('F','G')]

def carrier_edge(mode):
    return ('B','C') if mode=='4-bar' else ('E','G') if mode=='Watt I' else ('E','F')

def physical_link_segments(mode):
    """Each moving rigid body, including the TAB mounting member."""
    if mode=='4-bar':
        return {'AB':(('A','B'),), 'BC':(('B','C'),), 'CD':(('C','D'),)}
    if mode=='Watt I':
        return {'AB':(('A','B'),), 'BCE':(('B','C'),('B','E'),('C','E')),
                'DCF':(('D','C'),('D','F'),('C','F')), 'EG':(('E','G'),), 'FG':(('F','G'),)}
    if mode=='Watt II':
        return {'AB':(('A','B'),), 'BC':(('B','C'),),
                'DCE':(('D','C'),('D','E'),('C','E')), 'EF':(('E','F'),), 'FG':(('F','G'),)}
    return {'AB':(('A','B'),), 'BCE':(('B','C'),('B','E'),('C','E')),
            'CD':(('C','D'),), 'EF':(('E','F'),), 'FG':(('F','G'),)}

DEFAULT_PLANES={
    '4-bar': {'AB':'P1','BC':'P3','CD':'P2'},
    'Watt I': {'AB':'P1','BCE':'P2','DCF':'P1','EG':'P1','FG':'P2'},
    'Watt II': {'AB':'P1','BC':'P2','DCE':'P1','EF':'P2','FG':'P1'},
    'Stephenson III': {'AB':'P1','BCE':'P2','CD':'P1','EF':'P1','FG':'P2'},
}

def carrier_name(mode):
    return ''.join(carrier_edge(mode))

def plane_names(value):
    if not isinstance(value,str):raise ValueError('Enter plane names as text.')
    names={v.strip().upper() for v in value.split(',') if v.strip()}
    if not names:raise ValueError('Enter at least one plane, or ALL.')
    if any(len(v)>20 or not all(c.isalnum() or c in '_-' for c in v) for v in names):
        raise ValueError('Plane names must be letters, numbers, underscores or hyphens.')
    return 'ALL' if 'ALL' in names else ', '.join(sorted(names))

def default_planes(mode):
    return {**{g:'ALL' for g in COLORS},**{'Link '+k:v for k,v in DEFAULT_PLANES[mode].items()}}

def normalized_planes(mode,values=None):
    result=default_planes(mode)
    if isinstance(values,dict):
        for k,v in values.items():
            if k in result:result[k]=plane_names(v)
    return result

def share_plane(planes,a,b):
    p=set(plane_names(planes.get(a,'ALL')).split(', '))
    q=set(plane_names(planes.get(b,'ALL')).split(', '))
    return 'ALL' in p or 'ALL' in q or bool(p & q)

def crossing_key(a,b):
    return ' / '.join(sorted((a,b)))

def clearance_pair_key(a,b):
    return ' / '.join(sorted((a,b)))

def clearance_pairs_for_mode(mode):
    links=['Link '+name for name in physical_link_segments(mode)]
    fixed=[name for name in COLORS if name!='TAB']
    pairs=[('TAB',g) for g in fixed]
    pairs.extend((a,g) for a in links for g in COLORS if not (g=='TAB' and a=='Link '+carrier_name(mode)))
    pairs.extend((a,b) for i,a in enumerate(links) for b in links[i+1:])
    return sorted({clearance_pair_key(a,b) for a,b in pairs})

def normalize_clearances(mode,values=None):
    result={}
    valid=set(clearance_pairs_for_mode(mode))
    if values is None:return result
    if not isinstance(values,dict):raise ValueError('Invalid pair clearance settings.')
    for key,value in values.items():
        if key not in valid:continue
        number=float(value)
        if not math.isfinite(number) or number<0:raise ValueError('Pair clearances must be finite and nonnegative.')
        result[key]=number
    return result

def required_clearance(name,s):
    # Collision diagnostic names always use " vs "; saved rule keys are symmetric.
    key=clearance_pair_key(*name.split(' vs ',1))
    # Global minimum is a hard floor. Pair-specific rules may increase it.
    return max(float(s['threshold']),float(s.get('pair_clearances',{}).get(key,0.)))

def full_range_feasible(result):
    """Both requested directions must reach their endpoints with no sampled failures."""
    return bool(result and result.get('total',0)>0 and result.get('pair_minima')
                and result.get('hits',0)==0 and len(result.get('branches',[]))==2
                and all(not b['stopped'] and b['first'] is None for b in result['branches']))

def ground_joint_keys(mode):
    return {'A','D'} if mode in ('4-bar','Watt I') else {'A','D','G'}

def edge_color(mode,edge):
    if edge==('A','D') or (mode!='Watt I' and edge==('A','G')): return '#777777'
    if edge==('A','B'): return '#df7900'
    if mode=='Watt I':
        if edge in [('B','C'),('B','E'),('C','E')]: return '#0891b2'
        if edge in [('C','D'),('D','F'),('C','F')]: return '#9333ea'
        if edge==('E','G'): return '#2563eb'
        return '#db2777'
    return '#2563eb' if edge in [('B','C'),('B','E'),('C','E'),('E','F')] else '#16834a'

TRACE_COLORS = {'B':'#e07800','C':'#15803d','E':'#a16207','F':'#be185d','G':'#7c3aed',
                'Left':'#8b35b9','Right':'#008fc2'}
EPS = 1e-8

def contact_locations(moving, fixed, tolerance=1e-6):
    """Return representative collision points, or nearest points for clearance-only failures."""
    pts=[]
    def visit(g):
        if g.is_empty: return
        if g.geom_type == 'Point':
            pts.append(tuple(g.coords[0][:2]))
        elif g.geom_type in ('LineString','LinearRing'):
            pts.extend([tuple(g.coords[0][:2]),tuple(g.coords[-1][:2]),
                        tuple(g.interpolate(0.5, normalized=True).coords[0][:2])])
        elif g.geom_type == 'Polygon':
            q=g.representative_point()
            pts.append(tuple(q.coords[0][:2]))
        elif hasattr(g,'geoms'):
            for part in g.geoms: visit(part)
    visit(moving.intersection(fixed))
    exact=bool(pts)
    if not pts:
        pts.append(tuple(nearest_points(moving,fixed)[0].coords[0][:2]))
    unique=[]
    for p in pts:
        if not any(math.hypot(p[0]-q[0],p[1]-q[1])<=tolerance for q in unique):
            unique.append(p)
    return unique,exact

class Mechanism:
    """4-bar: TAB on BC; Watt I: TAB on EG, two moving ternaries BCE/DCF.
    Legacy six-bars: TAB on EF. Circle closures preserve assembly branches."""
    def __init__(self, mode, points):
        mode = 'Stephenson III' if mode == '6-bar' else mode  # migrate V6
        self.mode = mode
        self.p = {k:np.asarray(points[k],float) for k in JOINTS[mode]}
        if any(v.shape != (2,) or not np.isfinite(v).all() for v in self.p.values()):
            raise ValueError('All points must have finite X,Y coordinates.')
        for a,b in self.links():
            if np.linalg.norm(self.p[a]-self.p[b]) < 1e-5:
                raise ValueError(f'Coincident joints {a}, {b}.')
        self.side1 = self.side('B','D','C')
        if mode == 'Watt I':
            self.side2 = self.side('E','F','G')
        elif mode != '4-bar':
            self.side2 = self.side('E','G','F')
            if np.linalg.norm(self.p['G']-self.p['A']) < 1e-5 or np.linalg.norm(self.p['G']-self.p['D']) < 1e-5:
                raise ValueError('Use distinct fixed pivots A, D, G for this topology.')
    def links(self):
        return topology_edges(self.mode)
    def side(self,a,b,c):
        v=self.p[b]-self.p[a]; w=self.p[c]-self.p[a]
        cross=v[0]*w[1]-v[1]*w[0]
        if np.linalg.norm(v)<EPS or abs(cross)/(np.linalg.norm(v)*np.linalg.norm(w))<1e-6:
            raise ValueError(f'Closed geometry is singular at {a}-{c}-{b}; move a joint.')
        return 1 if cross>0 else -1
    @staticmethod
    def circle(a,b,r,s,side):
        v=b-a; d=np.linalg.norm(v)
        if d<EPS or d>r+s+EPS or d<abs(r-s)-EPS: return None
        u=v/d; x=(r*r-s*s+d*d)/(2*d); h2=r*r-x*x
        if h2<=EPS: return None  # stop at toggle; never jump assembly branch
        return a+x*u+side*np.sqrt(h2)*np.array([-u[1],u[0]])
    @staticmethod
    def rigid(a0,b0,a,b):
        v=b0-a0; w=b-a
        angle=np.arctan2(v[0]*w[1]-v[1]*w[0],np.dot(v,w))
        c,s=np.cos(angle),np.sin(angle)
        R=np.array([[c,-s],[s,c]])
        return R,a-R@a0,float(np.rad2deg(angle))
    @staticmethod
    def quality(a,b,c):
        u=a-b; v=c-b
        t=np.rad2deg(np.arccos(np.clip(np.dot(u,v)/np.linalg.norm(u)/np.linalg.norm(v),-1,1)))
        return min(t,180-t)
    def solve(self,theta):
        p=self.p; A,D,B0,C0=(p[k] for k in ('A','D','B','C'))
        t=np.deg2rad(theta); c,s=np.cos(t),np.sin(t)
        B=A+np.array([[c,-s],[s,c]])@(B0-A)
        C=self.circle(B,D,np.linalg.norm(C0-B0),np.linalg.norm(C0-D),self.side1)
        if C is None: return None
        R,T,rot=self.rigid(B0,C0,B,C)
        j={'A':A,'D':D,'B':B,'C':C}; quality=self.quality(B,C,D)
        if self.mode=='Watt I':
            # First four-bar closes at C; both ternary links are rigid.
            E=R@p['E']+T
            rocker_R,rocker_T,_=self.rigid(D,C0,D,C)
            F=rocker_R@p['F']+rocker_T
            # Second loop C-E-G-F closes on the moving TAB carrier EG.
            G=self.circle(E,F,np.linalg.norm(p['G']-p['E']),np.linalg.norm(p['G']-p['F']),self.side2)
            if G is None: return None
            R,T,rot=self.rigid(p['E'],p['G'],E,G)
            quality=min(quality,self.quality(E,G,F)); j.update(E=E,F=F,G=G)
        elif self.mode!='4-bar':
            if self.mode=='Watt II':
                rocker_R,rocker_T,_=self.rigid(p['D'],C0,D,C)
                E=rocker_R@p['E']+rocker_T
            else: E=R@p['E']+T
            G=p['G']
            F=self.circle(E,G,np.linalg.norm(p['F']-p['E']),np.linalg.norm(p['F']-G),self.side2)
            if F is None: return None
            R,T,rot=self.rigid(p['E'],p['F'],E,F)
            quality=min(quality,self.quality(E,F,G)); j.update(E=E,F=F,G=G)
        if abs(theta)<EPS: R=np.eye(2); T=np.zeros(2); rot=0.; j={k:v.copy() for k,v in p.items()}
        return R,T,rot,j,quality
    def tab_branches(self):
        """Cache monotonic, closed-connected inverse branches (TAB angle -> AB angle).
        A TAB-driven branch ends at a closure limit or first output reversal.
        Internal samples are 0.25 degrees; no assembly-branch switching.
        """
        cache=getattr(self,'_tab_branch_cache',None)
        if cache is not None:return cache
        branches={-1:None,1:None}
        for sense in (1,-1):
            tab=[0.]; crank=[0.]; direction=0; last_raw=0.; unwrapped=0.
            for i in range(1,1441):
                theta=sense*i*.25
                pose=self.solve(theta)
                if pose is None:break
                raw=pose[2]
                unwrapped+=(raw-last_raw+180.)%360.-180.;last_raw=raw
                if not direction:
                    if abs(unwrapped)<1e-7:break  # no locally invertible TAB motion (e.g. parallelogram)
                    direction=1 if unwrapped>0 else -1
                if direction*(unwrapped-tab[-1])<=1e-9:break
                tab.append(unwrapped);crank.append(theta)
                if abs(unwrapped)>=180.:break
            if direction and len(tab)>1:
                old=branches[direction]
                if old is None or abs(tab[-1])>abs(old[0][-1])+1e-7:
                    branches[direction]=(np.asarray(tab),np.asarray(crank))
        self._tab_branch_cache=branches
        return branches

    def solve_tab(self,phi):
        """Return (internal AB angle, pose) for a prescribed TAB rotation."""
        phi=float(phi)
        if not math.isfinite(phi) or abs(phi)>180.+1e-8:return None
        if abs(phi)<EPS:return 0.,self.solve(0.)
        direction=1 if phi>0 else -1
        branch=self.tab_branches()[direction]
        if branch is None:return None
        tab,crank=branch
        if direction*phi>direction*tab[-1]+1e-8:return None
        idx=int(np.searchsorted(direction*tab,direction*phi,side='left'))
        idx=max(1,min(idx,len(tab)-1))
        left,right=float(crank[idx-1]),float(crank[idx]); ref=float(tab[idx-1])
        for _ in range(42):
            mid=(left+right)/2.
            pose=self.solve(mid)
            if pose is None:return None
            actual=ref+(pose[2]-ref+180.)%360.-180.
            if abs(actual-phi)<1e-8:return mid,(pose[0],pose[1],actual,pose[3],pose[4])
            if direction*(actual-phi)<0:left=mid
            else:right=mid
        mid=(left+right)/2.;pose=self.solve(mid)
        if pose is None:return None
        actual=ref+(pose[2]-ref+180.)%360.-180.
        if abs(actual-phi)>1e-6:return None
        return mid,(pose[0],pose[1],actual,pose[3],pose[4])

    def serial(self): return {k:v.tolist() for k,v in self.p.items()}

def loop_info(m):
    edges=m.links()[:4]
    ranked=sorted(edges,key=lambda e:np.linalg.norm(m.p[e[0]]-m.p[e[1]]))
    labels=dict(zip(ranked,('s','p','q','l')))
    lengths={labels[e]:float(np.linalg.norm(m.p[e[0]]-m.p[e[1]])) for e in edges}
    g=lengths['p']+lengths['q']-lengths['s']-lengths['l']
    tol=1e-6*lengths['l']; shortest=ranked[0]
    tied=abs(lengths['p']-lengths['s'])<=tol
    kind=('Change-point (equal sums)' if abs(g)<=tol else 'Non-Grashof / triple rocker' if g<0 else 'Grashof / tied shortest' if tied else {('A','D'):'Grashof / double crank',('A','B'):'Grashof / crank-rocker',('B','C'):'Grashof / double rocker',('C','D'):'Grashof / rocker-crank'}[shortest])
    return labels,lengths,g,kind

def crossing_pairs(m,j):
    """Strict interior crossings between distinct rigid bodies, not drawing edges."""
    def cross(a,b,c):
        u=b-a; v=c-a; return float(u[0]*v[1]-u[1]*v[0])
    bodies=list(physical_link_segments(m.mode).items()); out=[]
    for i,(name_a,edges_a) in enumerate(bodies):
        for name_b,edges_b in bodies[i+1:]:
            crossed=False
            for a,b in edges_a:
                for c,d in edges_b:
                    if len({a,b,c,d})<4 or not all(k in j for k in (a,b,c,d)):continue
                    if cross(j[a],j[b],j[c])*cross(j[a],j[b],j[d])<0 and cross(j[c],j[d],j[a])*cross(j[c],j[d],j[b])<0:crossed=True
            if crossed:out.append(crossing_key(name_a,name_b))
    return out

def effort_at(m,angle,com=None,mass=None,handle=None):
    # Derivatives w.r.t. input radians. Central differences never cross a detected closure failure.
    h=.01; r=m.solve(angle); a=m.solve(angle-h); b=m.solve(angle+h)
    if r is None or a is None or b is None:return None
    dphi=math.atan2((b[0]@a[0].T)[1,0],(b[0]@a[0].T)[0,0])/math.radians(2*h)
    dy=None if com is None else float(((b[0]@com+b[1])-(a[0]@com+a[1]))[1]/1000/math.radians(2*h))
    torque=None if mass is None or dy is None else mass*9.80665*dy
    return dphi,dy,torque,None if torque is None or handle is None else torque/handle

EXAMPLES={
 'Crank-rocker':('4-bar',{'A':(0,0),'D':(4,0),'B':(0,1),'C':(3,2)}),
 'Double rocker (non-Grashof)':('4-bar',{'A':(0,0),'D':(4,0),'B':(.5,3),'C':(3.5,2.7)}),
 'Double crank':('4-bar',{'A':(0,0),'D':(1,0),'B':(-1,2.5),'C':(2,3)}),
 'Crossed four-bar':('4-bar',{'A':(0,0),'D':(4,0),'B':(3,2),'C':(1,2.5)}),
 'Parallelogram (lift)':('4-bar',{'A':(0,0),'D':(3,0),'B':(.7,2),'C':(3.7,2)}),
 'Watt I (concealed hinge)':('Watt I',{'A':(0,0),'D':(2,0),'B':(.5,-1),'C':(2.4,-.7),'E':(4,.1),'F':(4,-2),'G':(5,-.1)}),
 'Watt II':('Watt II',{'A':(0,0),'D':(2,0),'B':(.2,2),'C':(2.1,1.7),'E':(2.8,2.3),'F':(4,2.4),'G':(4.4,0)}),
 'Stephenson III':('Stephenson III',{'A':(0,0),'D':(2,0),'B':(.2,2),'C':(2.1,1.7),'E':(1.5,2.7),'F':(4,2.4),'G':(4.4,0)})}

class Tip:
    def __init__(self,w,text,status):
        self.w=w; self.text=text; self.status=status; self.job=None; self.win=None
        w.bind('<Enter>',self.enter,add='+'); w.bind('<Leave>',self.leave,add='+'); w.bind('<ButtonPress>',self.leave,add='+')
    def enter(self,e):
        self.status.set(self.text); self.job=self.w.after(650,self.show)
    def show(self):
        self.job=None
        if not self.w.winfo_exists(): return
        self.win=tk.Toplevel(self.w); self.win.wm_overrideredirect(True)
        x=min(self.w.winfo_pointerx()+12,self.w.winfo_screenwidth()-360); y=min(self.w.winfo_pointery()+20,self.w.winfo_screenheight()-120)
        self.win.wm_geometry(f'+{max(0,x)}+{max(0,y)}')
        tk.Label(self.win,text=self.text,background='#fff5d6',justify='left',wraplength=335,relief='solid',borderwidth=1,padx=8,pady=5).pack()
    def leave(self,e=None):
        if self.job is not None: self.w.after_cancel(self.job); self.job=None
        if self.win is not None: self.win.destroy(); self.win=None

class App:
    def __init__(self,root,folder=None):
        self.root=root; self.folder=Path(folder or Path(__file__).resolve().parent)
        self.statefile=self.folder/'TAB_Hinge_Groups_V18.json'; self.designfile=self.folder/'TAB_Hinge_Designs_V18.json'; self.manual_limits=(-180.,180.)
        df=pd.read_csv(self.folder/'TAB_Hinge_Section.csv'); xy=df[['X','Y']].to_numpy(float)*SCALE
        if len(xy)==0 or not np.isfinite(xy).all(): raise ValueError('CSV is empty or contains non-finite coordinates.')
        self.origin=np.array([(xy[:,0].min()+xy[:,0].max())/2,xy[:,1].min()]); df[['X','Y']]=xy-self.origin
        self.curves={str(k):g[['X','Y']].to_numpy(float) for k,g in df.groupby('CurveID',sort=False)}
        self.all_curves=self.curves.copy(); self.deleted=set(); self.undo_stack=[]; self.boundary=None; self.exclusion=None; self.exclusion_enabled=False; self.boundary_pending=None; self.boundary_kind="allow"; self.closed_groups=[]; self.closed_signature=None; self.constraints_enabled=False
        self.span=max(1.,float(np.ptp(xy,axis=0).max())); self.assignment=dict.fromkeys(self.curves,'Unassigned'); self.selected=set()
        self.geometry_hash=hashlib.sha256((self.folder/'TAB_Hinge_Section.csv').read_bytes()).hexdigest()
        self.pivot=np.zeros(2); self.track=None; self.mechanism=None; self.designs=[]; self.drag=None; self.pending=None; self.pick_track=None; self.pick_pivot=False
        self.plane_assignments={}; self.pair_clearances={}; self.pool=None; self.pool_mode=None; self.effort_inputs=["","","",""]; self.scan_result=None; self.collision_cache=None; self.last_valid=None; self.active_design=None; self.job=None
        self.load_initial()
        self.effort_vars=[tk.StringVar(value=v) for v in self.effort_inputs]
        self.show_labels=tk.BooleanVar(value=True); self.show_link_labels=self.show_labels; self.show_com=tk.BooleanVar(value=False); self.effort_manual=tk.BooleanVar(value=True)
        root.title('Blue Sky Solar | TAB hinge synthesis V18')
        sw,sh=root.winfo_screenwidth(),root.winfo_screenheight()
        root.geometry(f'{min(1450,max(800,sw-60))}x{min(860,max(570,sh-110))}')
        root.minsize(min(980,max(700,sw-60)),min(620,max(480,sh-110)))
        self.status=tk.StringVar(value='Classify the geometry, then configure a mechanism.'); self.help=tk.StringVar(value='Hover over controls for instructions.')
        self.mode=tk.StringVar(value=self.mechanism.mode if self.mechanism else '4-bar'); self.drive=tk.StringVar(value='Mechanism' if self.mechanism else 'Manual')
        self.snap=tk.BooleanVar(value=False); self.snap_refine=tk.BooleanVar(value=False); self.restrict=tk.BooleanVar(value=self.constraints_enabled); self.show_boundary=tk.BooleanVar(value=True); self.restrict_exclusion=tk.BooleanVar(value=self.exclusion_enabled); self.edit=tk.BooleanVar(value=False); self.show_links=tk.BooleanVar(value=True); self.vis={g:tk.BooleanVar(value=True) for g in COLORS}
        self.trace={k:tk.BooleanVar(value=False) for k in ['B','C','E','F','G','Left','Right','Sweep']}
        self.drive_lo=tk.StringVar(value=f'{self.manual_limits[0]:g}'); self.drive_hi=tk.StringVar(value=f'{self.manual_limits[1]:g}'); self.angle=tk.DoubleVar(value=0); self.manual=[tk.DoubleVar(value=0) for _ in range(3)]
        self.lo=tk.StringVar(value='-90'); self.hi=tk.StringVar(value='90'); self.step=tk.StringVar(value='1'); self.target=tk.StringVar(value='90'); self.threshold=tk.StringVar(value='0'); self.link_half_width=tk.StringVar(value='0'); self.obstacle_half_width=tk.StringVar(value='0'); self.joint_relief_radius=tk.StringVar(value='0'); self.unassigned=tk.BooleanVar(value=True); self.seam=tk.BooleanVar(value=True); self.live=tk.BooleanVar(value=True); self.show_fail_samples=tk.BooleanVar(value=False)
        self.selected_joint=tk.StringVar(value='A'); self.x_entry=tk.StringVar(); self.y_entry=tk.StringVar(); self.name=tk.StringVar(value='Candidate 01'); self.refine_step=tk.StringVar(value='10')
        self.quick_collision=tk.StringVar(value='No collision check yet.'); self.collision_label=tk.StringVar(value='No collision scan yet.'); self.guidance=tk.StringVar(value='Run a scan, then save a candidate to compare alternatives.')
        # Shared UI state must exist before any tab binds to it.
        self.pose_info=tk.StringVar(master=root,value='Closed pose')
        self.compact_pose=tk.StringVar(master=root,value='Closed pose')
        self.drive_limit_label=tk.StringVar(master=root,value=f'Active limits: {self.manual_limits[0]:g}° to {self.manual_limits[1]:g}°')
        self.manual_widgets=[];self.manual_window=None
        top=ttk.Frame(root,padding=(8,4)); top.grid(row=0,column=0,sticky='ew'); ttk.Label(top,textvariable=self.status,font=('Segoe UI',11,'bold'),wraplength=1250).pack(anchor='w'); ttk.Label(top,textvariable=self.help,foreground='#44546a',wraplength=1250).pack(anchor='w')
        main=ttk.Panedwindow(root,orient='horizontal'); main.grid(row=1,column=0,sticky='nsew',padx=6,pady=3); root.grid_rowconfigure(1,weight=1); root.grid_columnconfigure(0,weight=1)
        left=ttk.Frame(main); right=ttk.Frame(main,width=500); main.add(left,weight=3); main.add(right,weight=2); left.grid_columnconfigure(0,weight=1); left.grid_rowconfigure(0,weight=1,minsize=80)
        self.fig=Figure(figsize=(5.4,3.2),dpi=100); self.ax=self.fig.add_subplot(111); self.fig.subplots_adjust(left=.10,right=.97,bottom=.10,top=.94)
        self.ax.set_aspect('equal',adjustable='box'); self.ax.set_xlabel('X [mm]'); self.ax.set_ylabel('Y [mm]'); self.ax.grid(alpha=.23); self.ax.xaxis.set_major_locator(MultipleLocator(max(10,round(self.span/10/10)*10))); self.ax.yaxis.set_major_locator(MultipleLocator(max(10,round(self.span/10/10)*10)))
        self.ax.axhline(0,c='#bbbbbb',lw=.7); self.ax.axvline(0,c='#bbbbbb',lw=.7)
        self.lines={k:self.ax.plot(*p.T,lw=1.5)[0] for k,p in self.all_curves.items()}
        self.boundary_artist,=self.ax.plot([],[],color='#009b75',ls='-.',lw=1.5,zorder=3,label='Placement boundary')
        self.exclusion_artist,=self.ax.plot([],[],color='#c02669',ls='--',lw=1.8,zorder=3,label='Excluded mounting region')
        self.com_artist,=self.ax.plot([],[],marker='*',ls='none',color='#6d28d9',ms=12,zorder=13,label='TAB centre of mass')
        self.selected_artist,=self.ax.plot([],[],'o',mfc='none',mec='#b600d0',mew=2,ms=14,zorder=13)
        self.contact_artist,=self.ax.plot([],[],ls='none',marker='x',color='#e00020',ms=11,mew=2.5,zorder=20)
        self.link_artist=LineCollection([],linewidths=2.5,zorder=8); self.ax.add_collection(self.link_artist)
        self.joint_artist,=self.ax.plot([],[],'o',mfc='white',mec='#202020',ms=6,zorder=10); self.ground_artist,=self.ax.plot([],[],'s',mfc='#334155',mec='#f59e0b',mew=1.4,ms=8,zorder=11); self.tab_joint_artist,=self.ax.plot([],[],'^',mfc='#2563eb',mec='white',mew=1.1,ms=9,zorder=12); self.joint_labels={k:self.ax.annotate(k,(0,0),xytext=(5,5),textcoords='offset points',weight='bold',zorder=11,visible=False) for k in 'ABCDEFG'}
        self.link_labels=[self.ax.annotate('',(0,0),xytext=(0,-12),textcoords='offset points',ha='center',fontsize=8,color='#222222',bbox=dict(fc='white',ec='none',alpha=.8),zorder=12,visible=False) for _ in range(10)]
        self.pool_art,=self.ax.plot([],[],'o',mfc='white',mec='#9333ea',ms=7,zorder=13)
        self.pool_labels=[self.ax.annotate(str(i+1),(0,0),xytext=(6,6),textcoords='offset points',color='#9333ea',zorder=14,visible=False) for i in range(7)]
        self.trace_art={k:self.ax.plot([],[],ls='--',lw=1.8,color=c,zorder=6)[0] for k,c in TRACE_COLORS.items()}
        self.sweep=LineCollection([],colors=COLORS['TAB'],alpha=.17,lw=.7,zorder=1); self.ax.add_collection(self.sweep)
        self.hit_artist,=self.ax.plot([],[],ls='none',marker='x',c='#d32239',ms=4,mew=1,zorder=9)
        self.near_artist,=self.ax.plot([],[],ls='none',marker='x',color='#e07800',ms=9,mew=2,zorder=19)
        self.hit_outline=LineCollection([],colors='#e00020',linewidths=3,zorder=7); self.ax.add_collection(self.hit_outline)
        self.track_art=[self.ax.plot([],[],'D',c=TRACE_COLORS[k],ms=5,zorder=9)[0] for k in ('Left','Right')]
        from matplotlib.lines import Line2D
        self.ax.legend(handles=[Line2D([0],[0],color=c,lw=2,label=g) for g,c in COLORS.items()]+[Line2D([0],[0],marker='x',ls='none',color='#e00020',mew=2,label='Collision'),Line2D([0],[0],marker='x',ls='none',color='#e07800',mew=2,label='Low clearance'),Line2D([0],[0],marker='o',mfc='white',mec='#202020',ls='none',label='Moving joint'),Line2D([0],[0],marker='s',mfc='#334155',mec='#f59e0b',ls='none',label='Ground pivot'),Line2D([0],[0],marker='^',mfc='#2563eb',mec='white',ls='none',label='TAB attachment'),Line2D([0],[0],marker='o',mfc='none',mec='#b600d0',ls='none',label='Selected joint')],loc='upper center',bbox_to_anchor=(.5,1.14),ncol=4,fontsize=8,frameon=False)
        self.fig.subplots_adjust(left=.10,right=.97,bottom=.13,top=.82)
        self.canvas=FigureCanvasTkAgg(self.fig,master=left); self.canvas.get_tk_widget().grid(row=0,column=0,sticky='nsew'); self.toolbar=NavigationToolbar2Tk(self.canvas,left,pack_toolbar=False); self.toolbar.grid(row=1,column=0,sticky='ew')
        global_tools=ttk.Frame(left,padding=(4,1)); global_tools.grid(row=2,column=0,sticky='ew')
        self.label_button=self.button(global_tools,'Hide labels',self.toggle_labels,'Clear or restore all joint IDs, link lengths and picked-point numbers. Available on every tab.'); self.label_button.pack(side='left')
        self.drag_button=self.button(global_tools,'✥ Drag joints: OFF',self.toggle_drag,'Toggle click-and-drag joint editing from any tab. Automatically resets to the closed pose.'); self.drag_button.pack(side='left',padx=6)
        self.edit.trace_add('write',lambda *_:self.update_drag_button())
        self.global_plot_panel=ttk.Frame(left,padding=(4,1)); self.global_plot_panel.grid(row=3,column=0,sticky='ew')
        self.canvas.mpl_connect('button_press_event',self.click); self.canvas.mpl_connect('motion_notify_event',self.motion); self.canvas.mpl_connect('button_release_event',self.release)
        self.tabs=ttk.Notebook(right); self.tabs.pack(fill='both',expand=True)
        self.tab_ids={}
        for attr,n in [('geo','Geometry'),('mech','Mechanism'),('analysis','Paths / checks'),('library','Designs'),('effort','Effort')]:
            outer=ttk.Frame(self.tabs); self.tabs.add(outer,text=n)
            f=self.make_scroll_tab(outer)
            setattr(self,attr,f); self.tab_ids[attr]=str(outer)
        self.build_geometry(); self.build_mechanism(); self.build_analysis(); self.build_library(); self.build_effort(); self.build_global_drive(self.global_plot_panel); self.tabs.bind('<<NotebookTabChanged>>',self.tab_changed)
        self.root.bind('<Escape>',self.cancel_picking)
        bottom=ttk.Frame(root,padding=(8,5)); bottom.grid(row=2,column=0,sticky='ew'); self.button(bottom,'Fit visible geometry',self.fit,'Fit all currently visible geometry and overlays.').pack(side='left'); self.button(bottom,'Save project',self.save_state,'Save groups, joints and tracking points; candidates are saved separately.').pack(side='left'); ttk.Label(bottom,text=f'CSV: {len(self.curves)} curves | scale {SCALE:g} | width {np.ptp(xy[:,0]):.1f} mm').pack(side='right')
        self.update_joint_table(); self.update_library(); self.refresh(); self.fit()
        if self.mechanism: self.tabs.select(self.tab_ids['mech'])
    def make_scroll_tab(self,outer):
        outer.grid_rowconfigure(0,weight=1);outer.grid_columnconfigure(0,weight=1)
        c=tk.Canvas(outer,highlightthickness=0,background='#f0f0f0',width=420,height=300)
        v=ttk.Scrollbar(outer,orient='vertical',command=c.yview);h=ttk.Scrollbar(outer,orient='horizontal',command=c.xview)
        c.grid(row=0,column=0,sticky='nsew');v.grid(row=0,column=1,sticky='ns');h.grid(row=1,column=0,sticky='ew')
        c.configure(yscrollcommand=v.set,xscrollcommand=h.set)
        f=ttk.Frame(c,padding=7);win=c.create_window((0,0),window=f,anchor='nw')
        def resize(event=None):
            width=max(180,c.winfo_width()-18)
            def wrap(widget):
                for child in widget.winfo_children():
                    if isinstance(child,ttk.Label):
                        try:
                            if int(child.cget('wraplength'))>0 and int(child.cget('wraplength'))!=width:child.configure(wraplength=width)
                        except (ValueError,tk.TclError):pass
                    elif isinstance(child,ttk.Frame):wrap(child)
            wrap(f)
            desired=max(c.winfo_width(),f.winfo_reqwidth())
            if int(float(c.itemcget(win,'width') or 0))!=desired:c.itemconfigure(win,width=desired)
            c.configure(scrollregion=c.bbox('all'))
        f.bind('<Configure>',resize);c.bind('<Configure>',resize)
        def wheel(event):
            if getattr(event,'num',0)==4:delta=-1
            elif getattr(event,'num',0)==5:delta=1
            elif not event.delta:return
            else:delta=-int(event.delta/120) if abs(event.delta)>=120 else (-1 if event.delta>0 else 1)
            if event.state & 1:c.xview_scroll(delta,'units')
            else:c.yview_scroll(delta,'units')
            return 'break'
        def bind_wheel(widget):
            if not isinstance(widget,(ttk.Treeview,tk.Text,ttk.Combobox,ttk.Scale)):
                for ev in ('<MouseWheel>','<Button-4>','<Button-5>'):widget.bind(ev,wheel)
            for child in widget.winfo_children():bind_wheel(child)
        c.bind('<Map>',lambda e:bind_wheel(f),add='+')
        for ev in ('<MouseWheel>','<Button-4>','<Button-5>'):c.bind(ev,wheel)
        return f

    def button(self,parent,label,cmd,tip):
        b=ttk.Button(parent,text=label,command=cmd); Tip(b,tip,self.help); return b
    def check(self,parent,label,var,cmd,tip):
        b=ttk.Checkbutton(parent,text=label,variable=var,command=cmd); Tip(b,tip,self.help); return b
    def heading(self,parent,text): ttk.Label(parent,text=text,font=('Segoe UI',11,'bold')).pack(anchor='w',pady=(8,3))
    def note(self,parent,text): ttk.Label(parent,text=text,wraplength=445,justify='left').pack(anchor='w',pady=3)
    def row(self,parent): f=ttk.Frame(parent); f.pack(fill='x',pady=3); return f
    def build_geometry(self):
        self.heading(self.geo,'1. Assign curves / colour key'); self.note(self.geo,'Left-click a curve to select; right-click selects all nearby curves. Pink = selected. Assign at the closed pose.')
        self.group=tk.StringVar(value='TAB')
        for g,c in COLORS.items():
            f=self.row(self.geo); tk.Label(f,text='  ',bg=c,width=3).pack(side='left',padx=(0,6)); rb=ttk.Radiobutton(f,text=g,value=g,variable=self.group); rb.pack(side='left'); self.check(f,'Visible',self.vis[g],self.refresh,'Show or hide this component. Collision still uses its physical geometry.').pack(side='right')
        f=self.row(self.geo); self.button(f,'Assign selection',self.assign,'Assign all pink curves to the selected component.').pack(side='left'); self.button(f,'Clear selection',self.clear_selection,'Deselect without modifying classifications.').pack(side='left',padx=4)
        f=self.row(self.geo); self.button(f,'Show all',lambda:self.set_visibility(True),'Enable all component checkboxes.').pack(side='left'); self.button(f,'Hide all',lambda:self.set_visibility(False),'Disable all component checkboxes; linkage visibility is separate.').pack(side='left',padx=4)
        self.group_counts=tk.StringVar(); ttk.Label(self.geo,textvariable=self.group_counts,wraplength=440).pack(anchor='w',pady=5)
        f=self.row(self.geo); self.button(f,'Delete selected curves',self.delete_curves,'Exclude selected curves from plotting, snapping and collision; original CSV stays unchanged.').pack(side='left'); self.button(f,'Undo delete',self.undo_delete,'Restore the last deleted batch with its original assignments.').pack(side='left',padx=4); self.button(f,'Restore all',self.restore_curves,'Restore every excluded curve.').pack(side='left')
        self.button(self.geo,'Delete ALL unassigned curves',self.delete_unassigned,'Exclude every unassigned curve, even hidden ones. Undo restores the entire batch.').pack(anchor='w',pady=4)
        self.button(self.geo,'Mark as closed',self.mark_closed,'Accept existing contacts at the original closed pose only.').pack(anchor='w',pady=4)
        self.button(self.geo,'Configure collision planes',self.edit_planes,'Assign geometry groups and physical links to depth planes.').pack(anchor='w',pady=3)
        self.build_boundary_controls(self.geo,'2. Closed mounting region')
    def build_boundary_controls(self,parent,title):
        self.heading(parent,title); f=self.row(parent); self.button(f,'Auto outline',self.auto_boundary,'Build polygon from assigned TAB and BAB; if there are gaps use Draw boundary.').pack(side='left'); self.button(f,'Draw boundary',self.start_boundary,'Click polygon vertices around permissible region; right-click to finish.').pack(side='left',padx=3); self.button(f,'Clear boundary',self.clear_boundary,'Remove placement region and disable its restriction.').pack(side='left')
        f=self.row(parent); self.check(f,'Restrict joints inside',self.restrict,self.constraint_changed,'Enforce region for every closed-position joint and optimizer candidate. Moving joints can leave it while opening.').pack(side='left'); self.check(f,'Show both boundaries',self.show_boundary,self.refresh,'Show allowed (green) and excluded (magenta) placement polygons.').pack(side='left',padx=4)
        self.heading(parent,'Excluded mounting region (e.g. roll cage)')
        f=self.row(parent); self.button(f,'Draw exclusion',lambda:self.start_boundary('exclude'),'Click a forbidden polygon; right-click to finish.').pack(side='left'); self.button(f,'Auto roll cage',self.auto_exclusion,'Build a closed forbidden polygon from roll cage curves.').pack(side='left',padx=4); self.button(f,'Clear exclusion',self.clear_exclusion,'Remove the forbidden polygon.').pack(side='left')
        self.check(parent,'Exclude joints inside / on boundary',self.restrict_exclusion,self.constraint_changed,'Reject closed-position joint placement inside or on the forbidden polygon, including optimizer moves.').pack(anchor='w')
        if not hasattr(self,'region_status'): self.region_status=tk.StringVar()
        ttk.Label(parent,textvariable=self.region_status,wraplength=445,justify='left').pack(anchor='w')
    def slider(self,parent,name,var,lo,hi):
        f=self.row(parent)
        ttk.Label(f,text=name,width=18).pack(side='left')
        val=ttk.Label(f,width=8);val.pack(side='right')
        s=ttk.Scale(f,from_=lo,to=hi,variable=var,command=lambda _:self.refresh())
        s.pack(side='left',fill='x',expand=True)
        def update_value(*_):
            if val.winfo_exists():val.configure(text=f'{var.get():.1f}')
        trace_id=var.trace_add('write',update_value)
        def remove_trace(event):
            if event.widget is val:
                try:var.trace_remove('write',trace_id)
                except tk.TclError:pass
        val.bind('<Destroy>',remove_trace,add='+')
        update_value()
        Tip(s,name+'; move the slider to update the current pose.',self.help)
        return s
    def build_mechanism(self):
        self.heading(self.mech,'1. Choose topology'); f=self.row(self.mech)
        for m in JOINTS: ttk.Radiobutton(f,text=m,value=m,variable=self.mode,command=self.change_topology).pack(side='left',padx=3)
        self.note(self.mech,'Ground pivots are square markers; TAB mounting pivots are blue triangles; other moving joints are white circles. 4-bar: TAB on BC. Watt I: TAB on EG, moving ternaries BCE/DCF; A and D fixed. Watt II / Stephenson III: TAB on EF; A, D, G fixed.')
        f=self.row(self.mech); self.button(f,'Pick all joints',self.start_setup,'Click joints in the listed order at the closed pose.').pack(side='left'); self.button(f,'Edit by coordinates',self.start_numeric,'Open the coordinate table for a new or existing mechanism.').pack(side='left',padx=4)
        f=self.row(self.mech); self.button(f,'Clear all points',self.clear_points,'Remove current linkage and cancel picking; saved candidates and geometry remain.').pack(side='left'); self.check(f,'Snap to aerobody',self.snap,lambda:None,'Optional mouse snap within 12 pixels of assigned TAB/BAB curves; numeric coordinates remain exact.').pack(side='left',padx=4)
        self.check(self.mech,'Drag joints (closed pose only)',self.edit,self.set_edit,'Enable editing; drag a joint marker, release to validate and update traces.').pack(anchor='w'); self.check(self.mech,'Show links and joints',self.show_links,self.refresh,'Toggle linkage independently from body geometry.').pack(anchor='w')
        f=self.row(self.mech); self.button(f,'Mechanism examples',self.examples,'Preview standard configurations and optionally load a scaled seed.').pack(side='left'); self.button(f,'Pick points, then connect',self.start_pool,'Place unlabeled points in any order, then connect them into a supported topology.').pack(side='left',padx=4)
        self.heading(self.mech,'2. Joint coordinates [mm]'); self.joint_table=ttk.Treeview(self.mech,columns=('joint','x','y','role'),show='headings',height=7,selectmode='browse')
        for k,n,w in [('joint','Joint',42),('x','X',75),('y','Y',75),('role','Closed-position role',180)]: self.joint_table.heading(k,text=n); self.joint_table.column(k,width=w,stretch=k=='role')
        self.joint_table.pack(fill='x'); self.joint_table.bind('<<TreeviewSelect>>',self.select_joint)
        f=self.row(self.mech); ttk.Label(f,text='Joint').pack(side='left'); self.joint_combo=ttk.Combobox(f,textvariable=self.selected_joint,values=JOINTS[self.mode.get()],width=4,state='readonly'); self.joint_combo.pack(side='left'); self.joint_combo.bind('<<ComboboxSelected>>',lambda _:self.fill_joint()); ttk.Label(f,text='X').pack(side='left'); ttk.Entry(f,textvariable=self.x_entry,width=9).pack(side='left'); ttk.Label(f,text='Y').pack(side='left'); ttk.Entry(f,textvariable=self.y_entry,width=9).pack(side='left'); self.button(f,'Apply',self.apply_joint,'Change selected closed joint coordinate and recalculate link lengths.').pack(side='left',padx=3)
        self.lengths=tk.StringVar(); ttk.Label(self.mech,textvariable=self.lengths,wraplength=445).pack(anchor='w',pady=4)
        self.link_table=ttk.Treeview(self.mech,columns=('edge','rank','len','ratio'),show='headings',height=4)
        for k,n,w in [('edge','Segment',75),('rank','Rank',55),('len','Length mm',90),('ratio','Length / s',95)]:self.link_table.heading(k,text=n);self.link_table.column(k,width=w)
        self.link_table.pack(fill='x'); self.class_info=tk.StringVar(); ttk.Label(self.mech,textvariable=self.class_info,wraplength=445,justify='left').pack(anchor='w')
        self.button(self.mech,'Configure collision planes',self.edit_planes,'Assign the active mechanism links to depth planes.').pack(anchor='w',pady=3)
        self.build_boundary_controls(self.mech,'3. Closed mounting region')
    def build_global_drive(self,parent):
        f=self.row(parent)
        for label,cmd,tip in [('Mechanism',lambda:self.set_drive('Mechanism'),'Drive linkage.'),('Manual…',self.open_manual_axes,'Manual TAB translation and rotation.'),('Reset 0°',self.reset,'Return to closed pose.'),('Limits…',self.edit_drive_limits,'Set drive limits.'),('Safe range',self.use_safe_limits,'Use last sampled safe interval.')]:
            self.button(f,label,cmd,tip).pack(side='left',padx=1)
        self.wrap_control_row(f)
        self.input_widget=self.slider(parent,'TAB Δφ [deg]',self.angle,*self.manual_limits)
        f=self.row(parent)
        for label,cmd,tip in [('Edit XY',self.quick_edit_coordinates,'Edit joint coordinates.'),('Refine',self.refine,'Optimize selected joint.'),('Scan',self.run_scan,'Scan entire motion range.'),('First fail',self.jump_failure,'Inspect first failure.'),('Clearances',self.edit_pair_clearances,'Pair-specific clearance settings.'),('Scan range',self.edit_scan_range,'Configure full motion range.')]:
            self.button(f,label,cmd,tip).pack(side='left',padx=1)
        self.wrap_control_row(f)
        f=self.row(parent)
        for label,var,cmd in [('Live',self.live,self.refresh),('Links',self.show_links,self.refresh),('Snap',self.snap,lambda:None),('Bounds',self.show_boundary,self.refresh),('Fails',self.show_fail_samples,self.refresh)]:
            self.check(f,label,var,cmd,label).pack(side='left',padx=1)
        self.button(f,'Bodies…',self.open_body_visibility,'Toggle body groups and legend.').pack(side='left')
        self.wrap_control_row(f)
        f=self.row(parent);ttk.Label(f,text='Paths:').pack(side='left')
        for key in ('B','C','E','F','G','Left','Right','Sweep'):
            self.check(f,{'Left':'L','Right':'R'}.get(key,key),self.trace[key],self.update_traces,'Toggle '+key+' trajectory or sweep.').pack(side='left',padx=1)
        self.button(f,'Clear',self.hide_paths,'Hide paths without clearing scans.').pack(side='left')
        self.wrap_control_row(f)
        ttk.Label(parent,textvariable=self.compact_pose,width=1).pack(anchor='w',fill='x')
        ttk.Label(parent,textvariable=self.quick_collision,foreground='#8b2020',width=1).pack(anchor='w',fill='x')

    def wrap_control_row(self,row):
        children=list(row.winfo_children())
        for child in children:child.pack_forget()
        last=[None]
        def layout(event=None):
            width=max(100,row.winfo_width())
            sizes=tuple((child.winfo_reqwidth()+4,child.winfo_reqheight()+2) for child in children)
            signature=(width,sizes)
            if signature==last[0]:return
            last[0]=signature
            x=y=height=0
            for child,(cw,ch) in zip(children,sizes):
                if x and x+cw>width:y+=height;x=height=0
                child.place(x=x+2,y=y+1);x+=cw;height=max(height,ch)
            row.configure(height=max(1,y+height))
        row.bind('<Configure>',layout);row.after_idle(layout)

    def open_manual_axes(self):
        if self.drive.get()!='Manual':self.set_drive('Manual')
        if self.manual_window is not None and self.manual_window.winfo_exists():
            self.manual_window.lift();return
        w=tk.Toplevel(self.root);w.title('Manual TAB motion');w.transient(self.root);self.manual_window=w
        self.button(w,'Pick rotation pivot',self.start_pivot,'Select the closed-pose pivot.').pack(anchor='w',padx=6)
        self.manual_widgets=[]
        for name,var,limits in zip(['X shift [mm]','Y shift [mm]','Rotation [deg]'],self.manual,[(-self.span,self.span),(-self.span,self.span),(-180,180)]):
            self.manual_widgets.append(self.slider(w,name,var,*limits))
        def close():
            self.manual_widgets=[];self.manual_window=None;w.destroy()
        w.protocol('WM_DELETE_WINDOW',close)
        self.button(w,'Reset',self.reset,'Reset the closed pose.').pack(anchor='w',padx=6,pady=4)
        w.geometry('400x190')

    def edit_scan_range(self):
        w=tk.Toplevel(self.root);w.title('TAB rotation scan range');w.transient(self.root)
        for label,var in [('From [deg]',self.lo),('To [deg]',self.hi),('Step [deg]',self.step),('Target TAB [deg]',self.target)]:
            f=self.row(w);ttk.Label(f,text=label,width=20).pack(side='left');ttk.Entry(f,textvariable=var,width=9).pack(side='left')
        self.button(w,'Apply',self.settings_changed,'Validate and apply scan settings.').pack(side='left',padx=6,pady=5)
        self.button(w,'Done',w.destroy,'Close range controls.').pack(side='right',padx=6,pady=5)

    def open_body_visibility(self):
        w=tk.Toplevel(self.root);w.title('Body visibility');w.transient(self.root)
        for name,var in self.vis.items():
            self.check(w,name,var,self.refresh,'Visibility only; collision checks are unchanged.').pack(anchor='w',padx=8,pady=2)
        def toggle_legend():
            legend=self.ax.get_legend();legend.set_visible(not legend.get_visible());self.canvas.draw_idle()
        self.button(w,'Toggle legend',toggle_legend,'Toggle plot legend.').pack(anchor='w',padx=8,pady=4)
        self.button(w,'Done',w.destroy,'Close visibility panel.').pack(anchor='e',padx=8,pady=4)

    def quick_edit_coordinates(self):
        if self.mechanism:self.mode.set(self.mechanism.mode)
        self.start_numeric()

    def hide_paths(self):
        for v in self.trace.values():v.set(False)
        self.update_traces()

    def edit_drive_limits(self):
        w=tk.Toplevel(self.root); w.title('Drive limits'); w.transient(self.root)
        self.note(w,'TAB rotation slider limits are independent from the full-motion scan range. The reachable interval is calculated from the closed-connected linkage branches.')
        f=self.row(w)
        for title,var in [('Min °',self.drive_lo),('Max °',self.drive_hi)]:
            ttk.Label(f,text=title).pack(side='left'); ttk.Entry(f,textvariable=var,width=8).pack(side='left',padx=3)
        self.button(f,'Apply',self.apply_drive_limits,'Set manual drive limits.').pack(side='left')
        f=self.row(w)
        for label,cmd in [('Use scan range',self.use_scan_limits),('Use safe range',self.use_safe_limits),('Reset limits',self.reset_drive_limits),('Reachable range',self.use_reachable_limits)]:
            self.button(f,label,cmd,label).pack(side='left',padx=2)
        ttk.Label(w,textvariable=self.drive_limit_label).pack(anchor='w')
        ttk.Button(w,text='Done',command=w.destroy).pack(pady=6)

    def build_analysis(self):
        self.heading(self.analysis,'1. Trajectory overlays'); f=self.row(self.analysis)
        for k in ('B','C','E','F','G'): self.check(f,k,self.trace[k],self.update_traces,f'Trace moving joint {k}; E/F exist only in six-bar mode; G moves only in Watt I.').pack(side='left',padx=2)
        f=self.row(self.analysis)
        for k in ('Left','Right','Sweep'): self.check(f,'TAB '+k,self.trace[k],self.update_traces,'Toggle sampled TAB endpoint path or outline sweep.').pack(side='left',padx=2)
        f=self.row(self.analysis); self.button(f,'Pick TAB endpoints',self.start_track,'Click two points on the closed TAB; they will be snapped to its curves.').pack(side='left'); self.button(f,'Auto endpoints',self.auto_track,'Use leftmost and rightmost assigned TAB coordinates.').pack(side='left',padx=4)
        self.heading(self.analysis,'2. TAB rotation range / evaluation settings'); f=self.row(self.analysis)
        for title,var in [('TAB from °',self.lo),('To °',self.hi),('Step °',self.step)]: ttk.Label(f,text=title).pack(side='left'); ttk.Entry(f,textvariable=var,width=6).pack(side='left',padx=(2,6))
        f=self.row(self.analysis)
        for title,var in [('Target TAB °',self.target),('Clearance mm',self.threshold)]: ttk.Label(f,text=title).pack(side='left'); ttk.Entry(f,textvariable=var,width=8).pack(side='left',padx=3)
        f=self.row(self.analysis)
        for title,var in [('Link half-width mm',self.link_half_width),('Obstacle half-width mm',self.obstacle_half_width)]: ttk.Label(f,text=title).pack(side='left'); ttk.Entry(f,textvariable=var,width=7).pack(side='left',padx=3)
        f=self.row(self.analysis)
        for title,var in [('Joint relief radius mm',self.joint_relief_radius)]: ttk.Label(f,text=title).pack(side='left'); ttk.Entry(f,textvariable=var,width=7).pack(side='left',padx=3)
        self.note(self.analysis,'Rigid ternary links are grouped as one body. Objects sharing any plane are checked; disjoint planes assume adequate out-of-plane separation. TAB, BAB, roll cage, chassis and other obstacle groups default to ALL. Link and obstacle half-widths buffer their respective curves; set them to half the physical member thickness where CAD lines represent centre-lines. Joint relief radius masks only intentional pin zones. Clearance applies outside those zones. Closed TAB/BAB contours are filled as 2D obstacles; roll-cage and other structure curves remain members.')
        self.button(self.analysis,'Pair-specific clearances…',self.edit_pair_clearances,'Set additional minimum distances for physical object pairs.').pack(anchor='w',pady=3)
        self.button(self.analysis,'Apply range / settings',self.settings_changed,'Validate settings and refresh overlays. A new scan is required.').pack(anchor='w')
        self.button(self.analysis,'Configure collision planes',self.edit_planes,'Assign physical links and body groups to one or multiple depth planes. ALL means every plane.').pack(anchor='w',pady=3)
        self.heading(self.analysis,'3. Collision diagnostics'); ttk.Label(self.analysis,textvariable=self.pose_info,wraplength=445,justify='left').pack(anchor='w'); self.check(self.analysis,'Live check at current pose',self.live,self.refresh,'Show actual current TAB clearance and contacting components.').pack(anchor='w'); self.check(self.analysis,'Include unassigned geometry',self.unassigned,self.settings_changed,'Treat unassigned curves as stationary; duplicates may cause false hits.').pack(anchor='w'); self.check(self.analysis,'Permit TAB/BAB seam at exactly 0°',self.seam,self.settings_changed,'Allow the TAB body to touch BAB at the closed reference only. Moving linkage bars are still checked against BAB at 0° and throughout motion.').pack(anchor='w')
        self.note(self.analysis,'Scan and drive angles are TAB rotation relative to the closed pose. The solver follows the monotonic branch with the greatest reachable TAB travel for each direction. Separate AB angles are internal kinematic coordinates.')
        self.note(self.analysis,'Trace key: B orange, C green, E ochre, F magenta, G violet, TAB left purple, TAB right cyan; sweep blue.')
        f=self.row(self.analysis); self.button(f,'Mark as closed',self.mark_closed,'Reset to original pose and explicitly accept existing contact groups at exactly zero input only.').pack(side='left'); self.button(f,'Clear closed allowance',self.clear_closed,'Remove explicitly accepted closed contacts.').pack(side='left',padx=4)
        self.check(self.analysis,'Show failed TAB samples',self.show_fail_samples,self.refresh,'Optional small red crosses along the B trajectory; off by default to avoid clutter.').pack(anchor='w')
        self.note(self.analysis,'Red X = physical overlap; orange X = clearance violation without intersection. Checks include TAB vs stationary geometry, every moving link vs TAB and every stationary group, and distinct rigid-link pairs that share planes. Ground-reference segments are excluded; the TAB carrier is checked against everything except its attached TAB. Intentional pin zones use the joint relief radius. Hidden components are still checked.'); self.button(self.analysis,'RUN COLLISION SCAN',self.run_scan,'Scan from closed pose in both directions, stop at a singularity, report first violation and safe rotation.').pack(fill='x',pady=4)
        self.button(self.analysis,'Go to first failure',self.jump_failure,'Move the TAB slider to the earliest sampled failure.').pack(anchor='w'); self.button(self.analysis,'Clear overlays / scan markers',self.clear_overlays,'Hide all trajectories and clear scan results.').pack(anchor='w'); ttk.Label(self.analysis,textvariable=self.collision_label,wraplength=445,justify='left',foreground='#8b2020').pack(anchor='w',pady=6)
    def build_library(self):
        self.heading(self.library,'Candidate comparison'); self.note(self.library,'Save promising designs, select one to load, adjust its joints, and save a new version. Rank current-setting full-motion-feasible designs first, then by safe opening, clearance and transmission angle. * = different settings or geometry; FAIL = current settings but full range fails. Mark three alternatives yourself.')
        f=self.row(self.library); ttk.Entry(f,textvariable=self.name).pack(side='left',fill='x',expand=True); self.button(f,'Save candidate',self.add_design,'Evaluate current mechanism and save its coordinates, settings and metrics.').pack(side='left',padx=3)
        columns=('name','type','safe','clear','quality','hits','flag','ratios'); frame=ttk.Frame(self.library,width=200,height=190); frame.pack(fill='x'); frame.pack_propagate(False)
        self.table=ttk.Treeview(frame,columns=columns,show='headings',height=7,selectmode='browse')
        for k,n,w in [('name','Name',115),('type','Type',50),('safe','Safe °',56),('clear','Min mm',62),('quality','Trans °',58),('hits','Fail',45),('flag','Pick',42),('ratios','s:p:q:l',150)]: self.table.heading(k,text=n); self.table.column(k,width=w,minwidth=95 if k=='name' else min(w,40),stretch=False)
        scroll=ttk.Scrollbar(frame,orient='horizontal',command=self.table.xview); scroll.pack(side='bottom',fill='x'); vscroll=ttk.Scrollbar(frame,orient='vertical',command=self.table.yview); vscroll.pack(side='right',fill='y'); self.table.pack(side='left',fill='both',expand=True); self.table.configure(xscrollcommand=scroll.set,yscrollcommand=vscroll.set); self.table.bind('<<TreeviewSelect>>',self.design_selected)
        f=self.row(self.library)
        for label,cmd,tip in [('Load',self.load_design,'Load selected candidate with its saved settings.'),('Shortlist',self.shortlist,'Toggle shortlist mark (up to three).'),('Delete',self.delete_design,'Delete selected candidate after confirmation.'),('Export CSV',self.export_designs,'Export the comparison table and coordinates.')]: self.button(f,label,cmd,tip).pack(side='left',padx=2)
        f=self.row(self.library); ttk.Label(f,text='Refine joint').pack(side='left'); self.refine_combo=ttk.Combobox(f,textvariable=self.selected_joint,values=JOINTS[self.mode.get()],width=4,state='readonly'); self.refine_combo.pack(side='left',padx=2); self.refine_combo.bind('<<ComboboxSelected>>',lambda _:self.fill_joint()); ttk.Label(f,text='Step mm').pack(side='left'); ttk.Entry(f,textvariable=self.refine_step,width=6).pack(side='left',padx=3); self.button(f,'Try 8 neighbours',self.refine,'Test eight offsets and reject any trial failing the entire sampled motion. Optionally snap each trial to TAB/BAB.').pack(side='left')
        self.note(self.library,'Refinement rejects every trial that intersects, violates any clearance, or cannot complete the entire configured TAB rotation range in both directions. Set From=0 or To=0 for one-direction operation. The global minimum below also controls scan/live checks; pair rules can increase it.')
        f=self.row(self.library); ttk.Label(f,text='Minimum clearance [mm]').pack(side='left'); ttk.Entry(f,textvariable=self.threshold,width=8).pack(side='left',padx=4); self.button(f,'Specific pairs…',self.edit_pair_clearances,'Set a larger clearance for a link/object pair.').pack(side='left')
        self.check(self.library,'Snap optimized point to nearest TAB/BAB curve',self.snap_refine,lambda:None,'Project each trial coordinate onto the nearest point on assigned, non-deleted TAB or BAB polylines before evaluating it.').pack(anchor='w')
        self.refine_info=tk.StringVar(value='Joint A'); ttk.Label(self.library,textvariable=self.refine_info,foreground='#8b009a',wraplength=445).pack(anchor='w'); self.heading(self.library,'Optimization guidance'); ttk.Label(self.library,textvariable=self.guidance,wraplength=445,justify='left').pack(anchor='w',pady=4)
        self.note(self.library,'Ranking is screening only: compare designs under identical scan settings; transmission angle is the acute angle at each circle-closure joint. A good numerical rank is not a validated hinge.')
    def load_initial(self):
        state_path=next((p for p in (self.statefile,self.folder/'TAB_Hinge_Groups_V17.json',self.folder/'TAB_Hinge_Groups_V16.json',self.folder/'TAB_Hinge_Groups_V15.json',self.folder/'TAB_Hinge_Groups_V14.json',self.folder/'TAB_Hinge_Groups_V13.json',self.folder/'TAB_Hinge_Groups_V12.json',self.folder/'TAB_Hinge_Groups_V11.json',self.folder/'TAB_Hinge_Groups_V10.json',self.folder/'TAB_Hinge_Groups_V9.json',self.folder/'TAB_Hinge_Groups_V8.json',self.folder/'TAB_Hinge_Groups_V7_1.json',self.folder/'TAB_Hinge_Groups_V7.json',self.folder/'TAB_Hinge_Groups.json') if p.exists()),self.statefile)
        if state_path.exists():
            try:
                s=json.loads(state_path.read_text());
                if s.get('geometry_hash') not in (None,self.geometry_hash) or s.get('scale',SCALE)!=SCALE: raise ValueError('Saved project belongs to different geometry or scale; not loaded.')
                self.assignment.update({str(k):v for k,v in s.get('assignments',{}).items() if str(k) in self.curves and v in COLORS})
                if s.get('scale')==SCALE:
                    if s.get('geometry_hash')==self.geometry_hash:
                        self.deleted={str(k) for k in s.get('deleted',[]) if str(k) in self.all_curves}; self.curves={k:v for k,v in self.all_curves.items() if k not in self.deleted}
                        self.effort_inputs=s.get('effort_inputs',["","","",""]); self.boundary=s.get('boundary'); self.constraints_enabled=bool(s.get('restrict',False) and self.boundary); self.exclusion=s.get('exclusion'); self.exclusion_enabled=bool(s.get('restrict_exclusion',False) and self.exclusion); self.closed_groups=s.get('closed_groups',[]); self.closed_signature=s.get('closed_signature')
                        bounds=s.get('tab_drive_limits',[-180,180])
                        if len(bounds)==2 and -180<=bounds[0]<=0<=bounds[1]<=180 and bounds[0]<bounds[1]: self.manual_limits=tuple(map(float,bounds))
                    p=np.asarray(s.get('pivot',[0,0]),float)
                    if p.shape==(2,) and np.isfinite(p).all(): self.pivot=p
                    p=np.asarray(s.get('track_points'),float)
                    if p.shape==(2,2) and np.isfinite(p).all(): self.track=p
                    if s.get('mechanism'): self.mechanism=Mechanism(s['mechanism']['mode'],s['mechanism']['points'])
                    elif s.get('fourbar') is not None: self.mechanism=Mechanism('4-bar',dict(zip(JOINTS['4-bar'],s['fourbar'])))
            except (ValueError,TypeError,KeyError,OSError) as e: print('Project load warning:',e)
        design_path=next((p for p in (self.designfile,self.folder/'TAB_Hinge_Designs_V17.json',self.folder/'TAB_Hinge_Designs_V16.json',self.folder/'TAB_Hinge_Designs_V15.json',self.folder/'TAB_Hinge_Designs_V14.json',self.folder/'TAB_Hinge_Designs_V13.json',self.folder/'TAB_Hinge_Designs_V12.json',self.folder/'TAB_Hinge_Designs_V11.json',self.folder/'TAB_Hinge_Designs_V10.json',self.folder/'TAB_Hinge_Designs_V9.json',self.folder/'TAB_Hinge_Designs_V8.json',self.folder/'TAB_Hinge_Designs_V7_1.json',self.folder/'TAB_Hinge_Designs_V7.json',self.folder/'TAB_Hinge_Designs_V6.json') if p.exists()),self.designfile)
        if design_path.exists():
            try:
                self.designs=json.loads(design_path.read_text()).get('designs',[])
                for d in self.designs:
                    if d['mode']=='6-bar': d['mode']='Stephenson III'
                    d.get('metrics',{}).get('settings',{}).setdefault('exclusion',None)
            except (ValueError,OSError): print('Candidate file could not be loaded.')
    def save_state(self):
        s={'scale':SCALE,'origin_csv_mm':self.origin.tolist(),'assignments':self.assignment,'pivot':self.pivot.tolist(),'track_points':None if self.track is None else self.track.tolist(),'mechanism':None if not self.mechanism else {'mode':self.mechanism.mode,'points':self.mechanism.serial()},'fourbar':None if not self.mechanism or self.mechanism.mode!='4-bar' else [self.mechanism.p[k].tolist() for k in JOINTS['4-bar']]}
        s.update(effort_inputs=[v.get() for v in self.effort_vars],tab_drive_limits=list(self.manual_limits),drive_coordinate='TAB',geometry_hash=self.geometry_hash,deleted=sorted(self.deleted),boundary=self.boundary,restrict=self.restrict.get(),exclusion=self.exclusion,restrict_exclusion=self.restrict_exclusion.get(),closed_groups=self.closed_groups,closed_signature=self.closed_signature)
        self.write_json(self.statefile,s); self.status.set('Project saved: '+self.statefile.name)
    @staticmethod
    def write_json(path,obj):
        tmp=path.with_suffix(path.suffix+'.tmp'); tmp.write_text(json.dumps(obj,indent=2,allow_nan=False)); tmp.replace(path)
    def signature(self): return hashlib.sha256(json.dumps([self.geometry_hash,SCALE,self.assignment,sorted(self.deleted)],sort_keys=True).encode()).hexdigest()
    def tab_changed(self,_=None):
        tab=self.tabs.select()
        if tab!=self.tab_ids['geo']: self.selected.clear(); self.pick_pivot=False
        if tab!=self.tab_ids['mech']: self.pending=None; self.pool=None
        if tab not in (self.tab_ids['geo'],self.tab_ids['mech']): self.boundary_pending=None
        self.drag=None
        if tab!=self.tab_ids['analysis']: self.pick_track=None
        self.refresh()
    def cancel_picking(self,_=None):
        self.pending=None; self.pool=None; self.drag=None; self.pick_track=None; self.pick_pivot=False; self.boundary_pending=None; self.refresh(); self.status.set('Picking cancelled.')
    def clear_points(self):
        self.mechanism=None; self.pending=None; self.pool=None; self.drag=None; self.boundary_pending=None; self.pick_track=None; self.pick_pivot=False; self.edit.set(False); self.active_design=None; self.drive.set('Manual'); self.reset(); self.invalidate(); self.update_joint_table(); self.update_traces(); self.status.set('All linkage points cleared. Saved candidates retained.')
    def geometry_changed(self):
        self.selected.clear(); self.track=None; self.closed_groups=[]; self.closed_signature=None; self.collision_cache=None; self.invalidate(); self.update_library(); self.update_traces(); self.refresh()
    def delete_curves(self):
        keys=self.selected.intersection(self.curves)
        if not keys:return self.status.set('Select curves in Geometry first.')
        self.exclude_curves(keys,'selected')
    def delete_unassigned(self):
        keys={k for k in self.curves if self.assignment[k]=='Unassigned'}
        if not keys:return self.status.set('No unassigned curves remain.')
        self.exclude_curves(keys,'unassigned (including hidden)')
    def exclude_curves(self,keys,label):
        if not messagebox.askyesno('Exclude curves',f'Exclude {len(keys)} {label} curves? Original CSV is untouched. Undo restores this batch.',parent=self.root):return
        self.undo_stack.append(set(keys)); self.deleted.update(keys)
        for k in keys:self.curves.pop(k,None)
        self.geometry_changed(); self.status.set(f'Excluded {len(keys)} curves. Geometry auto-saved in V18.')
    def undo_delete(self):
        if not self.undo_stack:return self.status.set('No deletion to undo this session. Use Restore all if needed.')
        keys=self.undo_stack.pop(); self.deleted.difference_update(keys); self.curves={k:v for k,v in self.all_curves.items() if k not in self.deleted}; self.geometry_changed(); self.status.set(f'Restored {len(keys)} curves.')
    def restore_curves(self):
        self.deleted.clear(); self.undo_stack.clear(); self.curves=self.all_curves.copy(); self.geometry_changed(); self.status.set('All source curves restored.')
    def nearest_aerobody_point(self,p):
        """Project p onto the nearest segment of any assigned, non-deleted TAB/BAB curve."""
        p=np.asarray(p,float); best_d2=float('inf'); best=None
        for key,curve in self.curves.items():
            if self.assignment.get(key) not in ('TAB','BAB') or len(curve)==0: continue
            if len(curve)==1:
                q=curve[0]; d2=float(np.dot(q-p,q-p))
                if d2<best_d2: best_d2=d2; best=q.copy()
                continue
            a=curve[:-1]; v=curve[1:]-a; den=np.einsum('ij,ij->i',v,v)
            t=np.divide(np.einsum('ij,ij->i',p-a,v),den,out=np.zeros_like(den),where=den>EPS)
            t=np.clip(t,0.,1.); q=a+t[:,None]*v
            d2=np.einsum('ij,ij->i',q-p,q-p); i=int(np.argmin(d2))
            if float(d2[i])<best_d2: best_d2=float(d2[i]); best=q[i].copy()
        if best is None: raise ValueError('Snap-to-aerobody optimization requires assigned TAB or BAB curves.')
        return best
    def snap_point(self,p,e):
        if not self.snap.get():return p
        hits=[self.closest(a,e) for k,a in self.curves.items() if self.assignment[k] in ('TAB','BAB') and self.vis[self.assignment[k]].get()]
        if hits:
            d,q=min(hits,key=lambda h:h[0]);
            if d<=12:return q
        return p
    def validate_region(self,points,settings=None):
        # Explicit snapshots must never fall back to a different checkbox state.
        if settings is None:
            allowed=self.boundary if self.restrict.get() else None
            excluded=self.exclusion if self.restrict_exclusion.get() else None
            if self.restrict.get() and not allowed:raise ValueError('Define an allowed polygon first.')
            if self.restrict_exclusion.get() and not excluded:raise ValueError('Define an excluded polygon first.')
        else:
            allowed=settings.get('boundary'); excluded=settings.get('exclusion')
        if not allowed and not excluded:return
        if MultiLineString is None:raise ValueError('Install shapely to enforce placement constraints.')
        outer=Polygon(allowed) if allowed else None; hole=Polygon(excluded) if excluded else None
        if any(not poly.is_valid or poly.area<=EPS for poly in (outer,hole) if poly is not None):raise ValueError('Invalid placement polygon.')
        for k,v in points.items():
            pt=Point(v)
            if outer is not None and not outer.buffer(1e-6).covers(pt):raise ValueError(f'Joint {k} is outside the allowed closed-position region.')
            if hole is not None and hole.buffer(1e-6).covers(pt):raise ValueError(f'Joint {k} is inside/on the excluded closed-position region.')
    def set_boundary(self,vertices,kind='allow'):
        if MultiLineString is None:raise ValueError('Install shapely to define the mounting region.')
        poly=Polygon(vertices)
        if not poly.is_valid or poly.area<=EPS:raise ValueError('Boundary must be a non-self-intersecting polygon with positive area.')
        v=[list(x) for x in list(poly.exterior.coords)[:-1]]
        if kind=='exclude':self.exclusion=v; self.restrict_exclusion.set(True)
        else:self.boundary=v; self.restrict.set(True)
        self.boundary_pending=None; self.show_boundary.set(True); self.constraint_changed()
    def auto_exclusion(self):
        try:
            if MultiLineString is None:raise ValueError('Install shapely first.')
            self.reset(); parts=[p for k,p in self.curves.items() if self.assignment[k]=='Roll cage' and len(p)>1]
            if not parts:raise ValueError('Assign roll cage curves first.')
            # Roll cage section is typically open at the bottom: use convex hull,
            # not an invented closure path. Explicitly label conservative shape.
            poly=unary_union(MultiLineString(parts)).convex_hull
            if poly.geom_type!='Polygon':raise ValueError('Roll cage does not enclose an area; draw exclusion manually.')
            self.set_boundary(list(poly.exterior.coords)[:-1],'exclude')
            self.status.set('Roll cage convex hull exclusion enabled. Inspect it; draw manually for a tighter region.')
        except ValueError as e:self.status.set(str(e))
    def auto_boundary(self):
        try:
            if MultiLineString is None:raise ValueError('Install shapely first.')
            self.reset(); parts=[p for k,p in self.curves.items() if self.assignment[k] in ('TAB','BAB') and len(p)>1]
            polys=list(polygonize(unary_union(MultiLineString(parts)))) if parts else []
            if not polys:raise ValueError('TAB/BAB do not form a closed outline. Use Draw boundary.')
            self.set_boundary(list(max(polys,key=lambda p:p.area).exterior.coords)[:-1])
            self.status.set('Largest closed TAB/BAB polygon enabled. Inspect outline and placement status.')
        except ValueError as e:self.status.set(str(e))
    def start_boundary(self,kind='allow'):
        self.edit.set(False); self.cancel_picking(); self.reset(); self.boundary_kind=kind; self.boundary_pending=[]; self.status.set('Click '+kind+' polygon vertices in order; right-click to finish; Esc cancels.')
    def finish_boundary(self):
        if len(self.boundary_pending)<3:return self.status.set('Need at least three boundary vertices.')
        try:self.set_boundary(self.boundary_pending,self.boundary_kind)
        except ValueError as e:self.status.set(str(e)+' Press Esc to cancel.')
    def clear_boundary(self):
        self.boundary=None; self.boundary_pending=None; self.restrict.set(False); self.constraint_changed()
    def clear_exclusion(self):
        self.exclusion=None; self.boundary_pending=None; self.restrict_exclusion.set(False); self.constraint_changed()
    def region_violations(self,points):
        bad=[]
        for k,v in points.items():
            try:self.validate_region({k:v})
            except ValueError as e:bad.append(str(e))
        return bad
    def constraint_changed(self):
        # Do not silently disable enforcement when the existing mechanism violates it.
        if self.restrict.get() and not self.boundary:self.restrict.set(False);self.status.set('Draw an allowed polygon first.')
        if self.restrict_exclusion.get() and not self.exclusion:self.restrict_exclusion.set(False);self.status.set('Draw an excluded polygon first.')
        self.invalidate(); self.update_library(); self.refresh()
        bad=self.region_violations(self.mechanism.p if self.mechanism else {})
        if bad:self.status.set('Constraint remains enabled. Correct invalid joints before scanning: '+'; '.join(bad))
        elif self.restrict.get() or self.restrict_exclusion.get():self.status.set('Placement constraints enabled. All current joints valid.')
    def mark_closed(self):
        self.reset()
        try:
            geo=self.collision_geometry()
            if 'TAB' not in geo:raise ValueError('Assign TAB first.')
            groups=[g for g,a in geo.items() if g!='TAB' and (g!='Unassigned' or self.unassigned.get()) and geo['TAB'].distance(a)<=1e-7]
            if groups and not messagebox.askyesno('Accept closed reference','Accept existing zero-position contact with '+', '.join(groups)+'? This does not permit contact once opening begins.',parent=self.root):return
            self.closed_groups=groups; self.closed_signature=self.signature(); self.settings_changed(); self.status.set('Closed contact allowance: '+(', '.join(groups) if groups else 'none needed')+'. Only at zero pose.')
        except ValueError as e:self.status.set(str(e))
    def clear_closed(self):
        self.closed_groups=[]; self.closed_signature=None; self.settings_changed(); self.status.set('Explicit closed allowance cleared. BAB seam checkbox remains independent.')
    def clear_selection(self): self.selected.clear(); self.refresh()
    def set_visibility(self,value):
        for v in self.vis.values(): v.set(value)
        self.refresh()
    def assign(self):
        if abs(self.angle.get())>EPS or any(abs(v.get())>EPS for v in self.manual): self.status.set('Reset to closed pose before assigning.'); return
        n=len(self.selected)
        self.closed_groups=[]; self.closed_signature=None
        for k in self.selected: self.assignment[k]=self.group.get()
        self.selected.clear(); self.track=None; self.collision_cache=None; self.invalidate(); self.update_library(); self.update_traces(); self.refresh(); self.status.set(f'Assigned {n} curves to {self.group.get()}.')
    def set_drive(self,mode):
        if mode=='Mechanism' and not self.mechanism: self.status.set('Configure joints first.'); return
        self.edit.set(False); self.pending=None; self.pick_track=None; self.pick_pivot=False; self.drive.set(mode); self.reset(); self.update_traces()
    def apply_drive_limits(self):
        try:
            lo,hi=float(self.drive_lo.get()),float(self.drive_hi.get())
            if not (math.isfinite(lo) and math.isfinite(hi) and -180<=lo<=0<=hi<=180 and lo<hi):
                raise ValueError('Manual limits must contain 0°, be distinct, and stay within ±180°.')
        except ValueError as e:
            self.status.set(str(e)); return False
        self.manual_limits=(lo,hi); self.input_widget.configure(from_=lo,to=hi)
        self.angle.set(min(hi,max(lo,self.angle.get())))
        self.drive_limit_label.set(f'Active limits: {lo:g}° to {hi:g}°'); self.refresh(); self.status.set('TAB drive limits applied; scan settings unchanged.'); return True
    def set_drive_limits(self,lo,hi):
        self.drive_lo.set(f'{lo:.12g}'); self.drive_hi.set(f'{hi:.12g}'); return self.apply_drive_limits()
    def reset_drive_limits(self): self.set_drive_limits(-180,180)
    def use_reachable_limits(self):
        if not self.mechanism:return self.status.set('Configure a mechanism first.')
        branches=self.mechanism.tab_branches()
        ends={k:(0. if v is None else max(-180.,min(180.,float(v[0][-1])))) for k,v in branches.items()}
        if ends[-1]>=ends[1]:return self.status.set('No nonzero TAB rotation on the closed-connected branches.')
        self.set_drive_limits(ends[-1],ends[1])
        self.status.set('Drive limited to sampled kinematic TAB range; collision scan is still required.')

    def use_scan_limits(self):
        try:s=self.settings()
        except ValueError as e:return self.status.set(str(e))
        self.set_drive_limits(s['lo'],s['hi'])
    def use_safe_limits(self):
        if not self.scan_result:return self.status.set('Run a fresh collision scan first.')
        if self.scan_result['settings']!=self.settings_safe():return self.status.set('Scan settings changed; run a fresh scan first.')
        b=self.scan_result['branches']; lo,hi=b[0]['safe_reach'],b[1]['safe_reach']
        if lo==hi:return self.status.set('No nonzero collision-free sampled TAB range. Refine mechanism or closed contacts.')
        self.set_drive_limits(lo,hi)
        self.status.set('Manual limits set to last safe samples. Sampled clearance is not a continuous safety guarantee.')
    def reset(self):
        self.angle.set(0)
        for v in self.manual: v.set(0)
        self.refresh()
    def update_drag_button(self):
        if hasattr(self,'drag_button'):
            self.drag_button.configure(text='✥ Drag joints: '+('ON' if self.edit.get() else 'OFF'))

    def toggle_drag(self):
        self.edit.set(not self.edit.get()); self.set_edit()

    def set_edit(self):
        if self.edit.get():
            if not self.mechanism:
                self.edit.set(False); self.status.set('Configure a mechanism before dragging.'); return
            self.cancel_picking()
            if self.toolbar.mode:
                if 'pan' in str(self.toolbar.mode).lower(): self.toolbar.pan()
                elif 'zoom' in str(self.toolbar.mode).lower(): self.toolbar.zoom()
            self.drive.set('Mechanism'); self.show_links.set(True); self.reset()
            self.status.set('Drag a joint marker at the closed pose; release to validate.')
        else:
            self.drag=None; self.status.set('Joint dragging off.')
        self.refresh()
    def change_topology(self):
        if self.mechanism and self.mode.get()!=self.mechanism.mode:
            self.status.set('Choose Pick all joints or Edit by coordinates to configure the new topology. Existing mechanism remains active until applied.')
        self.joint_combo.configure(values=JOINTS[self.mode.get()]); self.update_joint_table()
    def start_setup(self):
        self.reset(); self.pool=None; self.pending={}; self.pick_track=None; self.pick_pivot=False; self.edit.set(False); self.show_links.set(True); self.status.set('Click A — '+DESCRIPTIONS['A']); self.refresh()
    def start_numeric(self):
        self.reset(); self.pool=None; mode=self.mode.get(); w=tk.Toplevel(self.root); w.title(mode+' | Closed joint coordinates'); w.transient(self.root); fields={}
        ttk.Label(w,text='Coordinates in mm relative to the plotted origin.').grid(row=0,column=0,columnspan=4,padx=8,pady=8)
        for i,k in enumerate(JOINTS[mode],1):
            p=self.mechanism.p.get(k) if self.mechanism else None; xv=tk.StringVar(value='' if p is None else f'{p[0]:.6g}'); yv=tk.StringVar(value='' if p is None else f'{p[1]:.6g}'); fields[k]=(xv,yv)
            ttk.Label(w,text=k+' — '+role(mode,k)).grid(row=i,column=0,sticky='w',padx=8,pady=3); ttk.Entry(w,textvariable=xv,width=12).grid(row=i,column=1); ttk.Entry(w,textvariable=yv,width=12).grid(row=i,column=2,padx=5)
        def apply():
            try: m=Mechanism(mode,{k:[float(x.get()),float(y.get())] for k,(x,y) in fields.items()}); self.install_mechanism(m); w.destroy()
            except ValueError as e: messagebox.showerror('Invalid geometry',str(e),parent=w)
        ttk.Button(w,text='Apply mechanism',command=apply).grid(row=len(fields)+1,column=0,columnspan=3,pady=9); w.grab_set()
    def install_mechanism(self,m,repair_joint=None):
        self.validate_region(m.p if repair_joint is None else {repair_joint:m.p[repair_joint]}); self.mechanism=m; self.pool=None; self.mode.set(m.mode); self.drive.set('Mechanism'); self.pending=None; self.drag=None; self.pick_track=None; self.pick_pivot=False; self.last_valid=None; self.reset(); self.invalidate(); self.update_joint_table(); self.update_traces(); self.refresh(); self.status.set(m.mode+' configured. Drive TAB rotation or run a collision scan.')
    def update_joint_table(self):
        if not hasattr(self,'joint_table'): return
        self.joint_combo.configure(values=JOINTS[self.mode.get()]); self.joint_table.delete(*self.joint_table.get_children())
        p=self.mechanism.p if self.mechanism and self.mechanism.mode==self.mode.get() else {}
        for k in JOINTS[self.mode.get()]:
            v=p.get(k); self.joint_table.insert('', 'end',iid=k,values=(k,'—' if v is None else f'{v[0]:.2f}','—' if v is None else f'{v[1]:.2f}',role(self.mode.get(),k)))
        if self.selected_joint.get() not in JOINTS[self.mode.get()]: self.selected_joint.set('A')
        if hasattr(self,'refine_combo'): self.refine_combo.configure(values=JOINTS[self.mode.get()])
        self.joint_table.selection_set(self.selected_joint.get()); self.fill_joint(); self.update_link_table(); self.lengths.set('Link dimensions [mm]: '+(' | '.join(f'{a}{b} {np.linalg.norm(p[a]-p[b]):.1f}' for a,b in self.mechanism.links()) if p else 'not configured'))
    def select_joint(self,_):
        s=self.joint_table.selection()
        if s: self.selected_joint.set(s[0]); self.fill_joint()
    def fill_joint(self):
        p=self.mechanism.p.get(self.selected_joint.get()) if self.mechanism else None
        self.x_entry.set('' if p is None else f'{p[0]:.6g}'); self.y_entry.set('' if p is None else f'{p[1]:.6g}')
        if hasattr(self,'refine_info'): self.refine_info.set('Selected joint: '+self.selected_joint.get()+(' | not configured' if p is None else f' | X {p[0]:.2f}, Y {p[1]:.2f} mm'))
        if hasattr(self,'joint_table') and self.joint_table.exists(self.selected_joint.get()) and self.joint_table.selection()!=(self.selected_joint.get(),): self.joint_table.selection_set(self.selected_joint.get())
        self.refresh()
    def apply_joint(self):
        if not self.mechanism or self.mode.get()!=self.mechanism.mode: self.start_numeric(); return
        try:
            p=self.mechanism.serial(); p[self.selected_joint.get()]=[float(self.x_entry.get()),float(self.y_entry.get())]; self.install_mechanism(Mechanism(self.mechanism.mode,p),repair_joint=self.selected_joint.get())
        except ValueError as e: self.status.set(str(e))
    def start_pivot(self): self.set_drive('Manual'); self.pick_pivot=True; self.status.set('Click manual rotation pivot.')
    def start_track(self): self.reset(); self.pending=None; self.pick_pivot=False; self.pick_track=[]; self.status.set('Click left TAB tracking point, then right.'); self.vis['TAB'].set(True); self.refresh()
    def auto_track(self): self.track=None; self.pick_track=None; self.update_traces()
    def tracking(self):
        if self.track is not None: return self.track
        pp=[p for k,p in self.curves.items() if self.assignment[k]=='TAB']
        if not pp: return None
        p=np.vstack(pp); return np.array([p[np.argmin(p[:,0])],p[np.argmax(p[:,0])]])
    def closest(self,p,event):
        pix=self.ax.transData.transform(p); q=np.array([event.x,event.y]); a=pix[:-1]; v=pix[1:]-a
        if len(pix)==1: return np.linalg.norm(pix[0]-q),p[0]
        den=np.sum(v*v,axis=1); t=np.divide(np.sum((q-a)*v,axis=1),den,out=np.zeros_like(den),where=den>0); candidates=a+np.clip(t,0,1)[:,None]*v; d=np.linalg.norm(candidates-q,axis=1); i=np.argmin(d); return d[i],self.ax.transData.inverted().transform(candidates[i])
    def click(self,e):
        if e.inaxes!=self.ax or e.button not in (1,3) or self.toolbar.mode: return
        p=np.array([e.xdata,e.ydata])
        if self.boundary_pending is not None:
            if e.button==3: self.finish_boundary()
            else: self.boundary_pending.append(p.tolist()); self.refresh(); self.status.set(f'{len(self.boundary_pending)} boundary vertices. Right-click to finish.')
            return
        if self.pool is not None:
            if e.button==3:
                if self.pool:self.pool.pop(); self.refresh()
                return
            p=self.snap_point(p,e)
            try:self.validate_region({'point':p})
            except ValueError as ex:return self.status.set(str(ex))
            if any(np.linalg.norm(p-v)<1e-5 for v in self.pool):return self.status.set('Choose a distinct point.')
            self.pool.append(p); self.refresh()
            if len(self.pool)==len(JOINTS[self.pool_mode]): self.connect_pool()
            else:self.status.set(f'Point {len(self.pool)} placed. Place {len(JOINTS[self.pool_mode])-len(self.pool)} more; right-click undoes last.')
            return
        if self.pending is not None and e.button==1:
            keys=JOINTS[self.mode.get()]; k=keys[len(self.pending)]; p=self.snap_point(p,e)
            try:self.validate_region({k:p})
            except ValueError as ex:self.status.set(str(ex));return
            self.pending[k]=p
            if len(self.pending)==len(keys):
                try: self.install_mechanism(Mechanism(self.mode.get(),self.pending))
                except ValueError as ex: self.pending=None; self.status.set(str(ex)+' Restart setup.'); self.refresh()
            else: k=keys[len(self.pending)]; self.status.set('Click '+k+' — '+role(self.mode.get(),k)); self.refresh()
            return
        if self.pick_pivot: self.pivot=p; self.pick_pivot=False; self.status.set(f'Pivot: {p[0]:.2f}, {p[1]:.2f}'); self.refresh(); return
        if self.pick_track is not None:
            hits=[self.closest(a,e) for k,a in self.curves.items() if self.assignment[k]=='TAB']
            if not hits or min(x[0] for x in hits)>10: self.status.set('Click closer to an assigned TAB curve.'); return
            self.pick_track.append(min(hits,key=lambda x:x[0])[1]); self.status.set('Click right tracking point.')
            if len(self.pick_track)==2: self.track=np.array(self.pick_track); self.pick_track=None; self.update_traces(); self.status.set('Custom tracking points set.')
            return
        if self.edit.get() and self.mechanism and e.button==1:
            if abs(self.angle.get())>EPS or any(abs(v.get())>EPS for v in self.manual): self.status.set('Reset to closed pose before dragging.'); return
            pairs=[(np.linalg.norm(self.ax.transData.transform(v)-[e.x,e.y]),k) for k,v in self.mechanism.p.items()]; d,k=min(pairs)
            if d<=12: self.selected_joint.set(k); self.fill_joint(); self.drag=(k,self.mechanism.serial()); self.status.set('Dragging '+k+'; release to apply.'); return
        if self.tabs.select()!=self.tab_ids['geo']:
            if self.mechanism and e.button==1:
                r=self.current(); j=r[3] if r is not None else {}
                if j:
                    d,k=min((np.linalg.norm(self.ax.transData.transform(v)-[e.x,e.y]),k) for k,v in j.items())
                    if d<=12:self.selected_joint.set(k);self.fill_joint();self.status.set('Selected joint '+k+' for editing/refinement.')
            return
        hits=sorted((self.closest(np.column_stack(l.get_data()),e)[0],k) for k,l in self.lines.items() if l.get_visible())
        if not hits or hits[0][0]>9:return
        if e.button==3: keys={k for d,k in hits if d<=9}
        else: keys={min((h for h in hits if h[0]<=hits[0][0]+.5),key=lambda h:(self.assignment[h[1]]!='Unassigned',h[0]))[1]}
        if keys<=self.selected:self.selected-=keys
        else:self.selected|=keys
        self.status.set(f'{len(self.selected)} curves selected.'); self.refresh()
    def motion(self,e):
        if e.inaxes!=self.ax or e.xdata is None:return
        if self.drag:
            k,p=self.drag; p[k]=self.snap_point(np.array([e.xdata,e.ydata]),e).tolist(); self.draw_joints({a:np.array(b) for a,b in p.items()},self.mechanism); self.canvas.draw_idle()
        else:self.help.set(f'Cursor X {e.xdata:.2f} mm | Y {e.ydata:.2f} mm. '+('Left click selects curves; right click selects overlaps.' if self.tabs.select()==self.tab_ids['geo'] else 'Click a joint to select it; geometry selection is locked.'))
    def release(self,e):
        if not self.drag:return
        k,p=self.drag; self.drag=None
        if e.inaxes!=self.ax: self.refresh(); return
        try:self.install_mechanism(Mechanism(self.mechanism.mode,p),repair_joint=k); self.selected_joint.set(k); self.fill_joint()
        except ValueError as ex:self.status.set('Drag rejected: '+str(ex)); self.refresh()
    def current(self):
        if self.drive.get()=='Mechanism' and self.mechanism:
            solved=self.mechanism.solve_tab(self.angle.get()); return None if solved is None else solved[1]
        x,y,a=[v.get() for v in self.manual]; t=np.deg2rad(a); R=np.array([[np.cos(t),-np.sin(t)],[np.sin(t),np.cos(t)]]); return R,self.pivot-R@self.pivot+np.array([x,y]),a,{},None
    def draw_joints(self,j,m):
        show=self.show_links.get() and bool(j)
        mode=self.mode.get() if self.pending is not None else (m.mode if m is not None else self.mode.get())
        ground=ground_joint_keys(mode); tab=set(carrier_edge(mode))
        def marker_data(artist,keys):
            pts=np.asarray([j[k] for k in keys if k in j],float)
            artist.set_data(pts[:,0],pts[:,1]) if len(pts) else artist.set_data([],[])
            artist.set_visible(show and bool(len(pts)))
        marker_data(self.ground_artist,ground)
        marker_data(self.tab_joint_artist,tab)
        marker_data(self.joint_artist,set(j)-ground-tab)
        links=[]; cs=[]
        for a,b in (m.links() if m else []):
            if a in j and b in j: links.append([j[a],j[b]]); cs.append(edge_color(mode,(a,b)))
        for i,art in enumerate(self.link_labels):
            art.set_visible(False)
            if m and i<len(m.links()):
                a,b=m.links()[i]
                if a in j and b in j and show and self.show_labels.get():
                    ranks,_,_,_=loop_info(m); rank=ranks.get((a,b),''); length=np.linalg.norm(j[a]-j[b]); art.xy=(j[a]+j[b])/2; art.set_text(f'{a}{b} {rank} {length:.1f}'); art.set_visible(True)
        self.link_artist.set_segments(links); self.link_artist.set_color(cs); self.link_artist.set_visible(show)
        for k,l in self.joint_labels.items():
            l.set_visible(show and self.show_labels.get() and k in j)
            if k in j:l.xy=j[k]; l.set_text(k)
        k=self.selected_joint.get(); self.selected_artist.set_visible(show and k in j)
        if k in j:self.selected_artist.set_data([j[k][0]],[j[k][1]])
    def toggle_labels(self):
        self.show_labels.set(not self.show_labels.get())
        self.label_button.configure(text='Hide labels' if self.show_labels.get() else 'Show labels')
        self.refresh()
    def refresh(self,*_):
        if not hasattr(self,'input_widget'): return
        mech=self.drive.get()=='Mechanism' and self.mechanism is not None
        self.input_widget.configure(state='normal' if mech and not self.edit.get() else 'disabled')
        for w in self.manual_widgets:
            if w.winfo_exists():w.configure(state='disabled' if mech else 'normal')
        r=self.current(); valid=r is not None
        if r is None: r=(np.eye(2),np.zeros(2),0,{},None)
        R,T,rot,j,q=r
        ab=''
        if valid and mech:
            solved=self.mechanism.solve_tab(self.angle.get())
            if solved is not None:ab=f' | AB {solved[0]:.2f}°'
        self.pose_info.set(f'{self.drive.get()} | TAB rotation {rot:.2f}°'+ab+(f' | Transmission {q:.1f}°' if q is not None else '') if valid else 'TAB angle unreachable on selected closed-connected branch.')
        self.compact_pose.set(self.pose_info.get().split('\n')[0])
        for k in self.deleted:self.lines[k].set_visible(False)
        for k,p in self.curves.items():
            g=self.assignment[k]; l=self.lines[k]; l.set_data(*(p@R.T+T if g=='TAB' else p).T); l.set_visible(self.vis[g].get()); l.set_color('#e11d94' if k in self.selected else COLORS[g]); l.set_linewidth(3 if k in self.selected else 1.6); l.set_zorder(7 if k in self.selected else 4 if g!='Unassigned' else 2)
        self.group_counts.set(' | '.join(f'{g}: {sum(self.assignment[k]==g for k in self.curves)}' for g in COLORS))
        self.pool_art.set_data(*np.array(self.pool).T if self.pool else ([],[]))
        for i,art in enumerate(self.pool_labels):
            art.set_visible(self.show_labels.get() and self.pool is not None and i<len(self.pool));
            if self.pool is not None and i<len(self.pool):art.xy=self.pool[i]
        self.draw_joints(self.pending if self.pending is not None else j if j else (self.mechanism.p if self.edit.get() and self.mechanism else {}),self.mechanism)
        self.update_effort_live(r if valid else None)
        pts=self.tracking()
        for i,k in enumerate(('Left','Right')):
            a=self.track_art[i]; a.set_visible(valid and self.vis['TAB'].get() and pts is not None and self.trace[k].get());
            if pts is not None:a.set_data(*np.array([R@pts[i]+T]).T)
        for k,a in self.trace_art.items():a.set_visible(self.trace[k].get() and mech and (self.vis['TAB'].get() if k in ('Left','Right') else self.show_links.get()))
        self.sweep.set_visible(self.trace['Sweep'].get() and mech and self.vis['TAB'].get()); self.hit_artist.set_visible(self.show_fail_samples.get() and mech and self.scan_result is not None and self.vis['TAB'].get())
        for kind,vertices,artist in [('allow',self.boundary,self.boundary_artist),('exclude',self.exclusion,self.exclusion_artist)]:
            pending=self.boundary_pending is not None and self.boundary_kind==kind
            b=self.boundary_pending if pending else vertices
            artist.set_data(*np.array(b+([] if pending else [b[0]])).T if b else ([],[]))
            artist.set_visible(bool(b) and (self.show_boundary.get() or pending))
        bad=self.region_violations(self.mechanism.p if self.mechanism else {})
        self.region_status.set(f'Allowed (green): {"ON" if self.restrict.get() else "OFF"} | Exclusion (magenta): {"ON" if self.restrict_exclusion.get() else "OFF"}'+('\n'+'\n'.join(bad) if bad else '\nAll configured joints valid.'))
        self.com_artist.set_visible(False)
        if valid and self.show_com.get():
            try:
                com,_,_=self.effort_parameters()
                if com is not None:self.com_artist.set_data(*np.array([R@com+T]).T);self.com_artist.set_visible(True)
            except ValueError:pass
        self.live_check(r if valid else None); self.canvas.draw_idle()
    def fit(self):
        pts=[np.column_stack(l.get_data()) for l in [*self.lines.values(),*self.trace_art.values(),self.joint_artist,self.ground_artist,self.tab_joint_artist,self.hit_artist,self.boundary_artist,self.exclusion_artist,self.com_artist] if l.get_visible() and len(l.get_xdata())];
        if self.sweep.get_visible():pts.extend(self.sweep.get_segments())
        if not pts:return
        a=np.vstack(pts); m=.08*self.span; self.ax.set_xlim(a[:,0].min()-m,a[:,0].max()+m); self.ax.set_ylim(a[:,1].min()-m,a[:,1].max()+m); self.canvas.draw_idle()
    def settings(self):
        lo,hi,step,target,threshold=map(float,[self.lo.get(),self.hi.get(),self.step.get(),self.target.get(),self.threshold.get()])
        link_half_width=float(self.link_half_width.get()); obstacle_half_width=float(self.obstacle_half_width.get()); joint_relief_radius=float(self.joint_relief_radius.get())
        values=[lo,hi,step,target,threshold,link_half_width,obstacle_half_width,joint_relief_radius]
        if not all(map(math.isfinite,values)) or not (-180<=lo<=0<=hi<=180) or not (.1<=step<=10) or not (0<target<=180) or threshold<0 or link_half_width<0 or obstacle_half_width<0 or joint_relief_radius<0:
            raise ValueError('Range must contain 0°, stay within ±180°; step 0.1–10°, target 0–180°, clearance, link and obstacle half-widths, and joint relief radius must be ≥0.')
        return dict(lo=lo,hi=hi,step=step,target=target,threshold=threshold,
                    link_half_width=link_half_width,obstacle_half_width=obstacle_half_width,joint_relief_radius=joint_relief_radius,
                    collision_model='planes-v16',drive_coordinate='TAB',
                    planes=self.active_planes(),
                    pair_clearances=self.active_pair_clearances(),
                    unassigned=self.unassigned.get(),seam=self.seam.get(),
                    closed_groups=self.closed_groups if self.closed_signature==self.signature() else [],
                    boundary=self.boundary if self.restrict.get() else None,
                    exclusion=self.exclusion if self.restrict_exclusion.get() else None)
    def active_pair_clearances(self,mode=None):
        mode=mode or (self.mechanism.mode if self.mechanism else self.mode.get())
        return normalize_clearances(mode,self.pair_clearances.get(mode))

    def edit_pair_clearances(self):
        mode=self.mechanism.mode if self.mechanism else self.mode.get()
        w=tk.Toplevel(self.root); w.title(mode+' | Specific minimum clearances'); w.transient(self.root)
        self.note(w,'Minimum clearance is a global floor. A pair rule can increase it, not reduce it. Rules apply to full scans, live checks and optimization. Separate planes and the intentional TAB-carrier connection remain excluded.')
        f=self.row(w); ttk.Label(f,text='Global minimum mm').pack(side='left')
        global_value=tk.StringVar(value=self.threshold.get()); ttk.Entry(f,textvariable=global_value,width=10).pack(side='left',padx=4)
        keys=clearance_pairs_for_mode(mode)
        values=dict(self.active_pair_clearances(mode))
        key_var=tk.StringVar(value=keys[0]); value_var=tk.StringVar()
        f=self.row(w); combo=ttk.Combobox(f,textvariable=key_var,values=keys,state='readonly',width=37); combo.pack(side='left',fill='x',expand=True)
        ttk.Entry(f,textvariable=value_var,width=9).pack(side='left',padx=4)
        tree=ttk.Treeview(w,columns=('pair','mm'),show='headings',height=8,selectmode='browse')
        tree.heading('pair',text='Specific object pair');tree.column('pair',width=300)
        tree.heading('mm',text='Minimum mm');tree.column('mm',width=90);tree.pack(fill='both',expand=True,padx=8,pady=4)
        def redraw():
            tree.delete(*tree.get_children())
            for key,value in sorted(values.items()):tree.insert('','end',iid=key,values=(key,f'{value:g}'))
        def load_value(*_):
            v=values.get(key_var.get());value_var.set('' if v is None else f'{v:g}')
        def selected(_):
            item=tree.selection()
            if item:key_var.set(item[0]);load_value()
        combo.bind('<<ComboboxSelected>>',load_value);tree.bind('<<TreeviewSelect>>',selected);load_value()
        def set_pair():
            try:
                value=float(value_var.get())
                if not math.isfinite(value) or value<0:raise ValueError('Enter a finite nonnegative distance.')
                values[key_var.get()]=value;redraw()
            except ValueError as e:messagebox.showerror('Invalid clearance',str(e),parent=w)
        def remove_pair():
            values.pop(key_var.get(),None);load_value();redraw()
        def apply():
            try:
                minimum=float(global_value.get())
                if not math.isfinite(minimum) or minimum<0:raise ValueError('Global minimum must be finite and nonnegative.')
                saved=normalize_clearances(mode,values)
            except ValueError as e:messagebox.showerror('Invalid clearance',str(e),parent=w);return
            self.threshold.set(f'{minimum:g}'); self.pair_clearances[mode]=saved
            self.settings_changed()
            try:self.save_state()
            except (OSError,ValueError):pass
            w.destroy()
        f=self.row(w)
        ttk.Button(f,text='Set / update pair',command=set_pair).pack(side='left')
        ttk.Button(f,text='Remove rule',command=remove_pair).pack(side='left',padx=4)
        ttk.Button(f,text='Apply clearances',command=apply).pack(side='right')
        redraw();w.grab_set()

    def active_planes(self,mode=None):
        mode=mode or (self.mechanism.mode if self.mechanism else self.mode.get())
        return normalized_planes(mode,self.plane_assignments.get(mode))

    def edit_planes(self):
        mode=self.mechanism.mode if self.mechanism else self.mode.get()
        w=tk.Toplevel(self.root); w.title(mode+' | Collision planes'); w.transient(self.root)
        ttk.Label(w,text='Enter one plane (P1), multiple planes (P1, P2), or ALL. Custom names are supported. Disjoint planes assume enough physical depth separation; this is not measured 3D clearance.',wraplength=520,justify='left').pack(padx=12,pady=8)
        table=ttk.Frame(w,padding=8); table.pack(fill='x')
        ttk.Label(table,text='Physical object').grid(row=0,column=0,sticky='w')
        ttk.Label(table,text='Occupied planes').grid(row=0,column=1,sticky='w')
        vars={}
        for i,(name,value) in enumerate(self.active_planes(mode).items(),1):
            v=tk.StringVar(value=value); vars[name]=v
            ttk.Label(table,text=name+(' (TAB carrier)' if name=='Link '+carrier_name(mode) else '')).grid(row=i,column=0,sticky='w',padx=4,pady=2)
            ttk.Entry(table,textvariable=v,width=24).grid(row=i,column=1,sticky='ew',padx=4)
        def reset_layout(flat=False):
            for name,value in default_planes(mode).items():vars[name].set('P1' if flat and name.startswith('Link ') else value)
        def apply():
            try: layout=normalized_planes(mode,{name:v.get() for name,v in vars.items()})
            except ValueError as e:messagebox.showerror('Invalid plane',str(e),parent=w);return
            self.plane_assignments[mode]=layout
            self.settings_changed()
            try:self.save_state()
            except (OSError,ValueError):pass
            w.destroy()
        f=ttk.Frame(w,padding=8); f.pack(fill='x')
        ttk.Button(f,text='Suggested layout',command=reset_layout).pack(side='left')
        ttk.Button(f,text='All links same plane',command=lambda:reset_layout(True)).pack(side='left',padx=5)
        ttk.Button(f,text='Apply planes',command=apply).pack(side='right')
        w.grab_set()
    def invalidate(self):
        self.scan_result=None; self.hit_artist.set_data([],[]); self.collision_label.set('Scan outdated. Run collision scan again.')
    def settings_changed(self):
        try:self.settings()
        except ValueError as e:self.status.set(str(e));return
        self.invalidate(); self.update_traces(); self.update_library()
    def branches(self,m,s):
        out=[]
        for end in (s['lo'],s['hi']):
            samples=[]; n=int(np.ceil(abs(end)/s['step'])); angles=np.linspace(0,end,n+1)
            for a in angles:
                solved=m.solve_tab(float(a))
                if solved is None:break
                samples.append((float(a),solved[1]))
            out.append(samples)
        return out
    def update_traces(self):
        if not self.mechanism or not any(v.get() for v in self.trace.values()):
            for a in self.trace_art.values():a.set_data([],[])
            self.sweep.set_segments([]); self.refresh(); return
        try:s=self.settings()
        except ValueError as e:self.status.set(str(e));return
        neg,pos=self.branches(self.mechanism,s); samples=neg[:0:-1]+pos; pts=self.tracking()
        for k,a in self.trace_art.items():
            data=[]
            if self.trace[k].get():
                for _,(R,T,rot,j,q) in samples:
                    if k in j:data.append(j[k])
                    elif k in ('Left','Right') and pts is not None:data.append(R@pts[0 if k=='Left' else 1]+T)
            a.set_data(*np.array(data).T if data else ([],[]))
        segments=[]
        if self.trace['Sweep'].get():
            stride=max(1,math.ceil(len(samples)/70)); chosen=samples[::stride]
            if samples and chosen[-1][0]!=samples[-1][0]:chosen.append(samples[-1])
            for _,(R,T,*_) in chosen:segments.extend(p@R.T+T for k,p in self.curves.items() if self.assignment[k]=='TAB')
        self.sweep.set_segments(segments); self.refresh()
    def collision_geometry(self):
        """Build linework and fill any closed contours so enclosed areas are obstacles too."""
        if MultiLineString is None or LineString is None:
            raise ValueError('Shapely unavailable. Install it: python -m pip install shapely')
        if self.collision_cache is None:
            geo={}
            for group in COLORS:
                parts=[p for k,p in self.curves.items()
                       if self.assignment[k]==group and len(p)>1
                       and np.any(np.linalg.norm(np.diff(p,axis=0),axis=1)>EPS)]
                if parts:
                    linework=unary_union(MultiLineString(parts))
                    faces=list(polygonize(linework)) if group in ('TAB','BAB') else []
                    geo[group]=unary_union([linework,*faces]) if faces else linework
            self.collision_cache=geo
        return self.collision_cache
    @staticmethod
    def trim_joint_zones(shape,points,radius):
        """Remove only the local pin/joint footprint where two members are intentionally connected."""
        if shape is None or shape.is_empty or not points:return shape
        masks=[Point(p).buffer(max(float(radius),1e-4),resolution=24) for p in points]
        return shape.difference(unary_union(masks))
    def moving_link_geometries(self,r,m,s):
        """One union of member envelopes per physical rigid body, not per drawn edge."""
        if m is None or not r[3]:return {}
        j=r[3]; width=float(s.get('link_half_width',0.))
        bodies={}
        for name,segments in physical_link_segments(m.mode).items():
            keys=frozenset(k for edge in segments for k in edge)
            if not keys.issubset(j):continue
            shape=unary_union([LineString([j[a],j[b]]) for a,b in segments])
            if width>0:shape=shape.buffer(width,resolution=16)
            if not shape.is_empty:bodies[f'Link {name}']=(keys,shape)
        return bodies
    def collision_pairs(self,r,theta,s,m):
        """All TAB, linkage-bar, fixed-geometry and link-pair checks."""
        geo=self.collision_geometry()
        if 'TAB' not in geo:
            raise ValueError('Assign the TAB curves before collision checking.')
        R,T,*_=r
        obstacle_width=float(s.get('obstacle_half_width',0.))
        tab=affine_transform(geo['TAB'],[R[0,0],R[0,1],R[1,0],R[1,1],T[0],T[1]])
        if obstacle_width>0:tab=tab.buffer(obstacle_width,resolution=16)
        fixed={g:(a.buffer(obstacle_width,resolution=16) if obstacle_width>0 else a) for g,a in geo.items()
               if g!='TAB' and (g!='Unassigned' or s['unassigned'])}
        closed=abs(theta)<EPS
        mode=m.mode if m else (self.mechanism.mode if self.mechanism else self.mode.get())
        planes=normalized_planes(mode,s.get('planes'))
        pairs={}
        # Closed-pose allowances apply only to the TAB/body seam, never to linkage bars.
        for group,obstacle in fixed.items():
            if not share_plane(planes,'TAB',group):continue
            if closed and ((group=='BAB' and s['seam']) or group in s.get('closed_groups',[])):
                continue
            pairs[f'TAB vs {group}']=(tab,obstacle)
        links=self.moving_link_geometries(r,m,s)
        width=float(s.get('link_half_width',0.))
        relief=float(s.get('joint_relief_radius',0.))
        joint_radius=max(width+relief+0.01,1e-3)
        if m is not None:
            ground_joints=ground_joint_keys(m.mode)
            tab_joints=set(carrier_edge(m.mode))
            # Every moving bar against each fixed group and the moving TAB.
            for name,(edge,shape) in links.items():
                ground_points=[r[3][k] for k in edge if k in ground_joints]
                for group,obstacle in fixed.items():
                    if not share_plane(planes,name,group):continue
                    # Ground hardpoints only belong to BAB, not arbitrary obstacles.
                    fixed_shape=self.trim_joint_zones(shape,ground_points,joint_radius) if group=='BAB' else shape
                    if not fixed_shape.is_empty:
                        pairs[f'{name} vs {group}']=(fixed_shape,obstacle)
                tab_points=[r[3][k] for k in edge if k in tab_joints]
                tab_link=self.trim_joint_zones(shape,tab_points,joint_radius)
                if name!='Link '+carrier_name(m.mode) and share_plane(planes,name,'TAB') and not tab_link.is_empty:
                    pairs[f'{name} vs TAB']=(tab_link,tab)
            # Check all link pairs, removing only each shared pin region.
            items=list(links.items())
            for i,(name_a,(edge_a,shape_a)) in enumerate(items):
                for name_b,(edge_b,shape_b) in items[i+1:]:
                    if not share_plane(planes,name_a,name_b):continue
                    shared=set(edge_a)&set(edge_b)
                    shared_points=[r[3][k] for k in shared]
                    a_test=self.trim_joint_zones(shape_a,shared_points,joint_radius)
                    b_test=self.trim_joint_zones(shape_b,shared_points,joint_radius)
                    if not a_test.is_empty and not b_test.is_empty:
                        pairs[f'{name_a} vs {name_b}']=(a_test,b_test)
        return pairs
    def collision_measure(self,r,theta,s,m=None):
        pairs=self.collision_pairs(r,theta,s,m if m is not None else self.mechanism)
        values={name:float(a.distance(b)) for name,(a,b) in pairs.items()}
        if not values:return None,[],values,pairs
        minimum=min(values.values())
        hits=[name for name,value in values.items()
              if value<=1e-7 or value+1e-9<required_clearance(name,s)]
        return minimum,hits,values,pairs
    def distances(self,r,theta,s,m=None):
        minimum,hits,_,_=self.collision_measure(r,theta,s,m)
        return minimum,hits
    def live_check(self,r):
        self.hit_outline.set_visible(False); self.contact_artist.set_visible(False); self.near_artist.set_visible(False)
        if not self.live.get():
            self.quick_collision.set('Live collision check off.'); self.collision_label.set('Live check off.\n'+(self.scan_text(self.scan_result) if self.scan_result else 'Run collision scan to evaluate the full range.')); return
        tail='\n'+self.scan_text(self.scan_result) if self.scan_result else '\nRun collision scan to evaluate the full range.'
        if r is None:self.quick_collision.set('TAB angle unreachable.');self.collision_label.set('Current pose: no valid assembly.'+tail);return
        try:
            s=self.settings(); theta=self.angle.get() if self.drive.get()=='Mechanism' else (0 if all(abs(v.get())<EPS for v in self.manual) else 1)
            d,hit,values,pairs=self.collision_measure(r,theta,s,self.mechanism)
            nearest_pair=min(values,key=values.get) if values else None
            text='Current: '+('FAIL — '+', '.join(hit) if hit else 'clear' if values else 'no eligible collision pairs')+(f' | minimum {d:.2f} mm ({nearest_pair})' if d is not None else '')
            self.quick_collision.set(('FAIL: '+hit[0]+(f' (+{len(hit)-1} more)' if len(hit)>1 else '')+f' | {values[hit[0]]:.2f} / {required_clearance(hit[0],s):g} mm' if hit else (f'Current clear: min {d:.2f} mm ({nearest_pair})' if d is not None else 'No eligible collision pairs')))
            self.collision_label.set(text+tail)
            if hit:
                contacts=[]; near=[]; counts=[]
                for name in hit:
                    moving,obstacle=pairs[name]
                    pts,exact=contact_locations(moving,obstacle)
                    counts.append(f'{name}: {values[name]:.2f} / {required_clearance(name,s):g} mm ('+('overlap' if exact else 'clearance violation')+')')
                    (contacts if exact else near).extend(pts)
                for artist,pts in ((self.contact_artist,contacts),(self.near_artist,near)):
                    artist.set_data(*np.array(pts).T if pts else ([],[])); artist.set_visible(bool(pts))
                self.collision_label.set(text+'\n'+ '; '.join(counts)+tail)
        except ValueError as e:self.quick_collision.set(str(e));self.collision_label.set(str(e))
    def evaluate(self,m,s):
        self.validate_region(m.p,s); branches=self.branches(m,s); results=[]; all_hits=[]; total=0; all_d=[]; pair_minima={}; max_rot=0
        for branch,end,direction in zip(branches,(s['lo'],s['hi']),('CW','CCW')):
            safe=0.; safe_input=0.; safe_reach=0.; safe_d=[]; qualities=[]; first=None; failed=False; count=0; last=0.; last_rot=0.; prev=0.
            for theta,r in branch:
                d,hit,pair_values,_=self.collision_measure(r,theta,s,m); total+=1; last=theta
                for pair_name_value,pair_distance in pair_values.items():
                    pair_minima[pair_name_value]=min(pair_minima.get(pair_name_value,float('inf')),pair_distance)
                pair_name=min(pair_values,key=pair_values.get) if pair_values else None
                rot=r[2]; prev=rot; last_rot=rot; max_rot=max(max_rot,abs(rot))
                if d is not None:all_d.append((d,pair_name))
                if hit:
                    count+=1; all_hits.append((theta,r[3]['B'].tolist(),hit))
                    if not failed:first={'angle':theta,'groups':hit}
                    failed=True
                if not failed:
                    safe_reach=theta
                    qualities.append(r[4])
                    if d is not None:safe_d.append((d,pair_name))
                    if abs(rot)>=safe:safe=abs(rot); safe_input=theta
            safe_clear=min(safe_d,key=lambda item:item[0]) if safe_d else (None,None)
            results.append(dict(direction=direction,safe=safe,safe_input=safe_input,safe_reach=safe_reach,
                                clear=safe_clear[0],clear_pair=safe_clear[1],
                                quality=min(qualities) if qualities else None,first=first,
                                reach=last,rot=last_rot,stopped=not branch or abs(last-end)>1e-6,hits=count))
        # Closed pose appears in both branches; count it only once.
        if len(branches[0]) and len(branches[1]):
            total-=1
            if len(all_hits)>1 and all_hits[0][0]==0:
                for i in range(1,len(all_hits)):
                    if all_hits[i][0]==0:all_hits.pop(i);break
        best=max(results,key=lambda b:(b['safe'],b['clear'] if b['clear'] is not None else -1,b['quality'] if b['quality'] is not None else -1))
        global_item=min(all_d,key=lambda item:item[0]) if all_d else (None,None)
        result=dict(best=best,branches=results,hits=len(all_hits),total=total,
                    global_clear=global_item[0],global_clear_pair=global_item[1],pair_minima=pair_minima,
                    max_rot=max_rot,marks=all_hits,settings=s)
        result['full_range_feasible']=full_range_feasible(result)
        result['clearance_margin']=min((distance-required_clearance(name,s) for name,distance in pair_minima.items()),default=None)
        return result
    def scan_text(self,r):
        if not r:return 'No scan.'
        b=r['best']; fmt=lambda n:'n/a' if n is None else f'{n:.2f}'
        safe_pair=f" ({b['clear_pair']})" if b.get('clear_pair') else ''
        global_pair=f" ({r['global_clear_pair']})" if r.get('global_clear_pair') else ''
        lines=[f"Best safe opening: {b['safe']:.1f}° ({b['direction']}, TAB {b['safe_input']:.1f}°) | {r['hits']}/{r['total']} failing samples",
               f"Best branch minimum safe clearance: {fmt(b['clear'])} mm{safe_pair} | transmission: {fmt(b['quality'])}°",
               f"Full scan minimum clearance: {fmt(r['global_clear'])} mm{global_pair}"]
        if 'full_range_feasible' in r:lines.append('Full requested motion: '+('PASS (sampled)' if r['full_range_feasible'] else 'FAIL or incomplete'))
        if r.get('clearance_margin') is not None:lines.append(f"Worst clearance margin: {r['clearance_margin']:.2f} mm")
        for a in r['branches']:
            first=a['first']; lines.append(f"{a['direction']}: reaches TAB {a['reach']:.1f}°"+(' (unreachable / reversal / closure limit)' if a['stopped'] else '')+(f"; first fail {first['angle']:.1f}°: {', '.join(first['groups'])}" if first else '; no sampled violation'))
        layout=r.get('settings',{}).get('planes',{})
        if layout:lines.append('Plane layout: '+ ' | '.join(f'{name}: {plane}' for name,plane in layout.items())+' (disjoint planes assumed clear)')
        tightest=sorted(r.get('pair_minima',{}).items(),key=lambda item:item[1])[:6]
        if tightest:
            lines.append('Tightest pair clearances (full scan): '+' | '.join(f'{name}: {value:.2f} / {required_clearance(name,r["settings"]):g} mm' for name,value in tightest))
        return '\n'.join(lines)
    def run_scan(self):
        if not self.mechanism:self.status.set('Configure a mechanism first.');return None
        try:
            s=self.settings(); self.status.set('Evaluating sampled configurations…'); self.root.update_idletasks(); r=self.evaluate(self.mechanism,s); self.scan_result=r; self.hit_artist.set_data(*np.array([x[1] for x in r['marks']]).T if r['marks'] else ([],[])); self.collision_label.set(self.scan_text(r)); self.guidance.set(self.advice(r)); self.refresh(); self.status.set('Collision scan complete. Enable failed samples or use Go to first failure to inspect.'); return r
        except ValueError as e:self.status.set(str(e));self.collision_label.set(str(e));return None
    def jump_failure(self):
        if not self.scan_result:return self.status.set('Run collision scan first.')
        if self.scan_result['settings']!=self.settings_safe():return self.status.set('Scan settings changed; run a fresh scan first.')
        failures=[b['first'] for b in self.scan_result['branches'] if b['first']]
        first=min(failures,key=lambda item:abs(item['angle'])) if failures else None
        if not first:return self.status.set('No sampled collision/clearance failure in either direction.')
        if not self.manual_limits[0]<=first['angle']<=self.manual_limits[1]:return self.status.set(f"First failure {first['angle']:.2f}° is outside manual limits; widen limits to inspect it.")
        self.drive.set('Mechanism'); self.edit.set(False); self.angle.set(first['angle']); self.refresh(); self.status.set(f"First failure at {first['angle']:.2f}°: "+', '.join(first['groups']))
    def clear_overlays(self):
        for v in self.trace.values():v.set(False)
        self.invalidate(); self.update_traces(); self.refresh()
    def advice(self,r):
        b=r['best']; target=r['settings']['target']; out=[f"Best direction: {b['direction']}; safe opening {b['safe']:.1f}° / target {target:g}°."]
        coordinate=r['settings'].get('drive_coordinate','AB')
        if b['first']:out.append('First restriction: '+', '.join(b['first']['groups'])+f" at {coordinate} {b['first']['angle']:.1f}°. Inspect the named link/body pair, then reposition joints or revise link routing to increase separation.")
        if b['stopped']:out.append('Requested range is unreachable on the selected branch: possible linkage closure limit or TAB rotation reversal.')
        if b['quality'] is not None and b['quality']<30:out.append('Transmission angle below 30°: try different rocker/coupler geometry. 30° is a screening heuristic, not a requirement.')
        if r.get('full_range_feasible') is False:out.append('Full requested range fails or is incomplete; refinement will not accept this geometry.')
        if b['safe']>=target:out.append('Target reached in sampled curve model. Check clearances, link packaging and 3D geometry before shortlisting.')
        else:out.append('Save this version, modify one or two pivots by a small increment, rescan and compare under the same settings.')
        if r['settings']['unassigned'] and any(self.assignment[k]=='Unassigned' for k in self.curves):out.append('Unassigned curves are included; classify duplicates before trusting collision results.')
        return '\n'.join(out)
    def refine(self):
        if not self.mechanism:return self.status.set('Configure or load a mechanism first.')
        k=self.selected_joint.get()
        if k not in self.mechanism.p:return self.status.set('Select an existing joint in the Mechanism tab.')
        try:
            step=float(self.refine_step.get()); s=self.settings()
            if not math.isfinite(step) or step<=0:raise ValueError('Refinement step must be positive.')
            base=self.mechanism; target=s['target']; snap_to_body=self.snap_refine.get()
            # Finer than a coarse user scan, without changing the UI until a trial is accepted.
            s=dict(s); s['step']=min(s['step'],0.5)
            if s['lo']==s['hi']:raise ValueError('Specify a nonzero optimization motion range.')
            if snap_to_body and not any(self.assignment.get(k) in ('TAB','BAB') for k in self.curves):raise ValueError('Assign TAB or BAB curves before enabling snap-to-aerobody optimization.')
            try:original=self.evaluate(base,s)
            except ValueError:
                if not self.region_violations(base.p):raise
                original=None
            # Prefer target attainment, then safe clearance and transmission;
            # before target, prioritize additional safe rotation. No global optimum claim.
            def score(r):
                b=r['best'];return (min(target,b['safe']),r['clearance_margin'] if r['clearance_margin'] is not None else -1.,
                                    b['quality'] if b['quality'] is not None else -1.,r['global_clear'] if r['global_clear'] is not None else -1.)
            winner=base; result=original if full_range_feasible(original) else None
            tried=0; rejected=0; snapped=0; seen=set(); reasons=[]
            for dx,dy in [(-1,0),(1,0),(0,-1),(0,1),(-1,-1),(-1,1),(1,-1),(1,1)]:
                self.status.set(f'Refining joint {k}: testing {tried+1}/8 neighbours…'); self.root.update_idletasks(); tried+=1
                p=base.serial(); candidate=base.p[k]+step*np.array([dx,dy])
                if snap_to_body:
                    candidate=self.nearest_aerobody_point(candidate); snapped+=1
                    token=tuple(np.round(candidate,8))
                    if token in seen:continue
                    seen.add(token)
                p[k]=candidate.tolist()
                try:m=Mechanism(base.mode,p); self.validate_region(m.p,s); r=self.evaluate(m,s)
                except ValueError as e:rejected+=1;reasons.append(str(e));continue
                if not full_range_feasible(r):
                    rejected+=1
                    fail=[b['first'] for b in r['branches'] if b['first']]
                    if fail:
                        first=min(fail,key=lambda item:abs(item['angle']))
                        reasons.append(f"{first['angle']:.1f}°: "+', '.join(first['groups']))
                    elif any(b['stopped'] for b in r['branches']):reasons.append('Closure limit before requested endpoint')
                    else:reasons.append('No eligible collision measurements')
                    continue
                if result is None or score(r)>score(result):winner,result=m,r
            if winner is base:
                self.status.set(f'No feasible improvement for {k}; {rejected}/8 trials rejected. Current geometry unchanged.')
                self.guidance.set((self.advice(original)+'\n' if original else '')+'Full-motion rejection examples: '+('; '.join(dict.fromkeys(reasons)) if reasons else 'No trial improved the feasible baseline.'))
                return
            self.step.set(f"{s['step']:g}"); self.install_mechanism(winner); self.scan_result=result; self.hit_artist.set_data(*np.array([x[1] for x in result['marks']]).T if result['marks'] else ([],[])); self.guidance.set(self.advice(result)); self.refresh()
            self.status.set(f'Refined {k}: {result["best"]["safe"]:.1f}° safe opening; FULL RANGE PASS at {s["step"]:g}° step; {rejected}/8 rejected'+(f'; {snapped} trials projected onto TAB/BAB' if snap_to_body else '')+'. Save as a new candidate if useful.')
        except ValueError as e:self.status.set(str(e))
    def add_design(self):
        if not self.mechanism:return self.status.set('Configure a mechanism before saving a candidate.')
        name=self.name.get().strip()
        if not name:return self.status.set('Enter a candidate name.')
        if any(d['name']==name for d in self.designs):return self.status.set('Use a new name to preserve the previous candidate.')
        r=self.run_scan()
        if r is None:return
        self.designs.append(dict(name=name,mode=self.mechanism.mode,points=self.mechanism.serial(),metrics=r,signature=self.signature(),shortlist=False,parent=self.active_design)); self.active_design=name; self.save_designs(); self.update_library(); self.name.set(f'Candidate {len(self.designs)+1:02d}'); self.status.set('Candidate saved: '+name)
    def save_designs(self):self.write_json(self.designfile,{'designs':self.designs})
    def update_library(self):
        if not hasattr(self,'table'):return
        self.table.delete(*self.table.get_children()); sig=self.signature()
        try:settings=self.settings()
        except ValueError:settings=None
        def rank(i):
            d=self.designs[i]; b=d['metrics']['best']; return (d['signature']==sig and d['metrics']['settings']==settings,full_range_feasible(d['metrics']),b['safe'],b['clear'] if b['clear'] is not None else -1,b['quality'] if b['quality'] is not None else -1)
        for i in sorted(range(len(self.designs)),key=rank,reverse=True):
            d=self.designs[i]; r=d['metrics']; b=r['best']; same=d['signature']==sig and r['settings']==settings; flag=('YES' if d.get('shortlist') else '')+(' *' if not same else '')+(' FAIL' if same and not full_range_feasible(r) else ''); fmt=lambda v:'—' if v is None else f'{v:.1f}'
            self.table.insert('','end',iid=str(i),values=(d['name'],d['mode'],fmt(b['safe']),fmt(b['clear']),fmt(b['quality']),r['hits'],flag,self.ratio_string(Mechanism(d['mode'],d['points']))))
    def chosen(self):
        s=self.table.selection(); return int(s[0]) if s else None
    def design_selected(self,_):
        i=self.chosen()
        if i is None:return
        d=self.designs[i]; self.guidance.set(('Stored metrics from different geometry/settings; rescan before comparing.\n' if d['signature']!=self.signature() or d['metrics']['settings']!=self.settings_safe() else '')+self.advice(d['metrics'])+'\n'+self.describe_links(Mechanism(d['mode'],d['points'])))
    def settings_safe(self):
        try:return self.settings()
        except ValueError:return None
    def load_design(self):
        i=self.chosen()
        if i is None:return self.status.set('Select a candidate row first.')
        d=self.designs[i]; s=d['metrics']['settings']; self.lo.set(str(s['lo'] if s.get('drive_coordinate')=='TAB' else -90));self.hi.set(str(s['hi'] if s.get('drive_coordinate')=='TAB' else 90));self.step.set(str(s['step'] if s.get('drive_coordinate')=='TAB' else 1));self.target.set(str(s['target']));self.threshold.set(str(s['threshold']));self.link_half_width.set(str(s.get('link_half_width',0.)));self.obstacle_half_width.set(str(s.get('obstacle_half_width',0.)));self.joint_relief_radius.set(str(s.get('joint_relief_radius',0.)));self.unassigned.set(s['unassigned']);self.seam.set(s['seam']);
        self.plane_assignments[d['mode']]=normalized_planes(d['mode'],s.get('planes'))
        self.pair_clearances[d['mode']]=normalize_clearances(d['mode'],s.get('pair_clearances'))
        try:self.install_mechanism(Mechanism(d['mode'],d['points']))
        except ValueError as e:return self.status.set('Candidate not loaded: '+str(e))
        self.closed_groups=s.get('closed_groups',[]) if d['signature']==self.signature() else []; self.closed_signature=self.signature() if self.closed_groups else None; self.invalidate(); self.refresh(); self.active_design=d['name']; self.name.set(d['name']+' revision'); self.update_library(); self.status.set('Loaded '+d['name']+' — edit joints, then save as new candidate.'); self.tabs.select(self.tab_ids['mech'])
    def shortlist(self):
        i=self.chosen()
        if i is None:return self.status.set('Select a candidate first.')
        d=self.designs[i]
        if not d.get('shortlist') and sum(x.get('shortlist',False) for x in self.designs)>=3:return self.status.set('Three shortlisted already; unmark one first.')
        d['shortlist']=not d.get('shortlist',False); self.save_designs(); self.update_library(); self.table.selection_set(str(i))
    def delete_design(self):
        i=self.chosen()
        if i is not None and messagebox.askyesno('Delete candidate','Delete '+self.designs[i]['name']+'?',parent=self.root):self.designs.pop(i);self.save_designs();self.update_library()
    def ratio_string(self,m):
        _,v,_,_=loop_info(m)
        return '1:'+':'.join(f'{v[k]/v["s"]:.2f}' for k in 'pql')
    def describe_links(self,m):
        _,v,g,kind=loop_info(m)
        return f"First loop: {kind}; p+q−s−l = {g:.2f} mm. Ratios s:p:q:l = 1:{v['p']/v['s']:.3f}:{v['q']/v['s']:.3f}:{v['l']/v['s']:.3f}." + (' Six-bar overall motion is not classified by this first-loop test.' if m.mode!='4-bar' else '')
    def export_link_info(self,d):
        _,v,_,kind=loop_info(Mechanism(d['mode'],d['points']))
        return [kind,*[v[k] for k in 'spql'],*[v[k]/v['s'] for k in 'pql']]
    def update_link_table(self):
        if not hasattr(self,'link_table'):return
        self.link_table.delete(*self.link_table.get_children())
        m=self.mechanism
        if not m:self.class_info.set('No mechanism configured.');return
        ranks,v,g,kind=loop_info(m)
        for e in m.links():
            n=np.linalg.norm(m.p[e[0]]-m.p[e[1]])
            self.link_table.insert('','end',values=(''.join(e),ranks.get(e,'—'),f'{n:.2f}',f'{n/v["s"]:.3f}'))
        self.link_table.configure(height=min(10,len(m.links())))
        self.class_info.set(self.describe_links(m))
    def examples(self):
        w=tk.Toplevel(self.root); w.title('Mechanism example library'); w.geometry('670x650'); choice=tk.StringVar(value='Crank-rocker');
        ttk.Label(w,text='Select a configuration. Examples are normalized seeds, not collision-checked designs.',wraplength=620).pack(pady=6)
        box=ttk.Combobox(w,textvariable=choice,values=list(EXAMPLES),state='readonly');box.pack(fill='x',padx=10)
        fig=Figure(figsize=(6,4),dpi=100);ax=fig.add_subplot(111); canvas=FigureCanvasTkAgg(fig,master=w);canvas.get_tk_widget().pack(fill='both',expand=True)
        info=tk.StringVar();ttk.Label(w,textvariable=info,wraplength=620,justify='left').pack(padx=10,pady=6)
        animation={'job':None,'frames':[],'i':0,'playing':False,'m':None,'bounds':None}
        playtext=tk.StringVar(value='Play motion'); angletext=tk.StringVar(value='TAB: 0°')
        def stop():
            if animation['job'] is not None:w.after_cancel(animation['job']);animation['job']=None
            animation['playing']=False;playtext.set('Play motion')
        def render(a,r):
            m=animation['m']; j=r[3]; ax.clear();ax.set_aspect('equal');ax.grid(alpha=.2)
            for u,v in m.links():
                pts=np.array([j[u],j[v]]); carrier=(u,v)==carrier_edge(m.mode)
                ax.plot(*pts.T,'o-',lw=4 if carrier else 2,color=edge_color(m.mode,(u,v)))
            for k,v in j.items():ax.annotate(k,v,xytext=(5,5),textcoords='offset points')
            lo,hi=animation['bounds'];ax.set_xlim(lo[0],hi[0]);ax.set_ylim(lo[1],hi[1]);angletext.set(f'TAB rotation: {a:.1f}°');canvas.draw_idle()
        def tick():
            if not animation['playing']:return
            frames=animation['frames']; i=animation['i'];render(*frames[i]);animation['i']=(i+1)%len(frames);animation['job']=w.after(60,tick)
        def toggle():
            if animation['playing']:stop()
            else:animation['playing']=True;playtext.set('Pause motion');tick()
        def preview(*_):
            stop(); mode,p=EXAMPLES[choice.get()];m=Mechanism(mode,p);animation['m']=m
            neg,pos=self.branches(m,{'lo':-180,'hi':180,'step':3});frames=neg[:0:-1]+pos
            pts=np.array([v for _,r in frames for v in r[3].values()]);lo=pts.min(axis=0);hi=pts.max(axis=0);pad=max(hi-lo)*.15+.1;animation['bounds']=(lo-pad,hi+pad)
            animation['frames']=frames+frames[-2:0:-1];animation['i']=len(neg)-1;render(0,m.solve(0))
            info.set(self.describe_links(m)+'\nClosed projected crossing pairs (not a collision verdict): '+(', '.join(crossing_pairs(m,m.p)) or 'none')+'\nTAB carrier: '+''.join(carrier_edge(mode))+'. Preview follows connected sampled range; not a vehicle collision check.')
        f=ttk.Frame(w);f.pack(fill='x',padx=10);ttk.Button(f,textvariable=playtext,command=toggle).pack(side='left');ttk.Button(f,text='Reset preview',command=preview).pack(side='left',padx=5);ttk.Label(f,textvariable=angletext).pack(side='left')
        def close():stop();w.destroy()
        w.protocol('WM_DELETE_WINDOW',close)
        def load():
            mode,p=EXAMPLES[choice.get()]; width=self.span; scale=width*.045; origin=np.array([-width*.32,width*.16]); q={k:(origin+scale*np.array(v)).tolist() for k,v in p.items()}
            if not messagebox.askyesno('Load seed','Replace the active mechanism with this illustrative seed? Saved candidates are retained.',parent=w):return
            try:self.install_mechanism(Mechanism(mode,q));close()
            except ValueError as e:messagebox.showerror('Seed rejected',str(e),parent=w)
        box.bind('<<ComboboxSelected>>',preview);ttk.Button(w,text='Load scaled seed into viewer',command=load).pack(pady=8);preview()
    def start_pool(self):
        self.reset();self.pending=None;self.pick_track=None;self.pick_pivot=False;self.boundary_pending=None;self.edit.set(False);self.pool=[];self.pool_mode=self.mode.get();self.status.set(f'Place {len(JOINTS[self.pool_mode])} unlabeled points in any order. Right-click undoes last; Escape cancels.');self.refresh()
    def connect_pool(self):
        if self.pool is None:return
        mode=self.pool_mode; points=np.array(self.pool);w=tk.Toplevel(self.root);w.title('Connect picked points');w.transient(self.root);w.grab_set()
        ttk.Label(w,text='Choose the two point numbers for each segment. Shared joints must use the same point number. Grey segments are fixed ground references; Watt I has only AD fixed.',wraplength=520).grid(row=0,column=0,columnspan=4,padx=8,pady=8)
        edges=topology_edges(mode); fields=[]
        values=[str(i+1) for i in range(len(points))]; roles={}
        # Shared role variables ensure edges remain consistent; the user connects named segments using arbitrary picked points.
        for k in JOINTS[mode]:roles[k]=tk.StringVar()
        for i,(a,b) in enumerate(edges,1):
            ttk.Label(w,text=a+b).grid(row=i,column=0,padx=5,pady=3);ttk.Combobox(w,textvariable=roles[a],values=values,state='readonly',width=5).grid(row=i,column=1);ttk.Label(w,text='→').grid(row=i,column=2);ttk.Combobox(w,textvariable=roles[b],values=values,state='readonly',width=5).grid(row=i,column=3,padx=5)
        def apply():
            try:
                ids={k:int(v.get())-1 for k,v in roles.items()}
                if len(set(ids.values()))!=len(ids):raise ValueError('Each joint must use a different picked point.')
                self.install_mechanism(Mechanism(mode,{k:points[i] for k,i in ids.items()}));w.destroy()
            except (ValueError,IndexError) as e:messagebox.showerror('Invalid connections',str(e),parent=w)
        def cancel():
            self.pool=None;self.refresh();w.destroy()
        ttk.Button(w,text='Build mechanism',command=apply).grid(row=len(edges)+1,column=0,columnspan=2,pady=8);ttk.Button(w,text='Cancel',command=cancel).grid(row=len(edges)+1,column=2,columnspan=2);w.protocol('WM_DELETE_WINDOW',cancel)
    def build_effort(self):
        self.heading(self.effort,'Ideal quasi-static lifting effort');self.note(self.effort,'Enter actual TAB mass, closed-pose centre of mass (plot coordinates), and perpendicular operating handle length. Leave unknown values blank. Positive torque acts CCW; negative acts CW.')
        for name,var in zip(['TAB mass [kg]','COM X [mm]','COM Y [mm]','Handle length [mm]'],self.effort_vars):
            f=self.row(self.effort);ttk.Label(f,text=name,width=22).pack(side='left');ttk.Entry(f,textvariable=var,width=13).pack(side='left')
        self.check(self.effort,'Show centre of mass on plot',self.show_com,self.refresh,'Plot the moving COM in the vehicle frame.').pack(anchor='w')
        self.check(self.effort,'Use manual slider limits for effort plot',self.effort_manual,lambda:None,'Restrict the effort graph to the manually allowed angle range.').pack(anchor='w')
        self.effort_live=tk.StringVar(value='Configure a mechanism.'); ttk.Label(self.effort,textvariable=self.effort_live,wraplength=445,justify='left').pack(anchor='w',pady=5)
        self.button(self.effort,'Apply inputs',self.refresh,'Update current ideal angular ratio and gravitational torque.').pack(anchor='w');self.button(self.effort,'Plot AB effort vs TAB angle',self.effort_plot,'Calculate angular speed ratio and gravity torque across connected scan branches.').pack(anchor='w',pady=4)
        self.note(self.effort,'The effort plot uses TAB angle on the horizontal axis; derivatives and torque/handle force remain referenced to the internal AB crank. It is not collision-filtered. Handle length is a lever rigidly attached to input AB, not TAB width. Angular torque ratio applies to a pure output couple, not to a person lifting a TAB edge. Gravity calculation ignores friction, springs, inertia, linkage weight and unequal load sharing. A near-zero angular velocity ratio does not imply zero lifting force.')
    def effort_parameters(self):
        v=[None if not x.get().strip() else float(x.get()) for x in self.effort_vars]
        if any(a is not None and not math.isfinite(a) for a in v) or any(v[i] is not None and v[i]<=0 for i in (0,3)):raise ValueError('Use finite values and positive mass / handle length.')
        return (None if None in v[1:3] else np.array(v[1:3]),v[0],None if v[3] is None else v[3]/1000)
    def update_effort_live(self,r):
        if not hasattr(self,'effort_live'):return
        if not self.mechanism or self.drive.get()!='Mechanism' or r is None:self.effort_live.set('Drive a valid mechanism pose.');return
        m=self.mechanism; j=r[3]; layout=self.active_planes(m.mode)
        crossings=[pair+(' [same plane]' if share_plane(layout,*['Link '+name for name in pair.split(' / ')]) else ' [separate planes]') for pair in crossing_pairs(m,j)]
        ground=m.p['D']-m.p['A']; alpha=math.degrees(math.atan2(ground[1],ground[0]));
        base=f'Ground orientation: {alpha:.1f}° | first-loop branch: {m.side1:+d}'+(f' | second-loop branch: {m.side2:+d}' if m.mode!='4-bar' else '')+'\nProjected crossings: '+(', '.join(crossings) or 'none')
        self.pose_info.set(self.pose_info.get()+'\n'+base)
        try:
            solved=m.solve_tab(self.angle.get())
            out=None if solved is None else effort_at(m,solved[0],*self.effort_parameters())
        except ValueError as e:self.effort_live.set(str(e));return
        if out is None:self.effort_live.set('Derivative unavailable near closure limit.');return
        d,dy,t,f=out; ma='near-zero output rotation' if abs(d)<1e-5 else f'{1/abs(d):.3f}'
        self.effort_live.set(f'TAB / AB angular ratio dφ/dθ: {d:.4f}\nIdeal pure-couple torque ratio: {ma}'+('\nCOM vertical derivative: %.4f m/rad'%dy if dy is not None else '')+('\nGravity torque at AB: %.3f N·m'%t if t is not None else '')+('\nEquivalent AB handle force: %.2f N (signed)'%f if f is not None else ''))
    def effort_plot(self):
        if not self.mechanism:return self.status.set('Configure a mechanism first.')
        try:params=self.effort_parameters();s=self.settings()
        except ValueError as e:return self.status.set(str(e))
        if self.effort_manual.get():s=dict(s,lo=self.manual_limits[0],hi=self.manual_limits[1])
        neg,pos=self.branches(self.mechanism,s); data=[]
        for a,_ in neg[:0:-1]+pos:
            solved=self.mechanism.solve_tab(a)
            r=None if solved is None else effort_at(self.mechanism,solved[0],*params);data.append([a,*([np.nan]*4 if r is None else [np.nan if x is None else x for x in r])])
        if not data:return self.status.set('No connected samples.')
        data=np.array(data);w=tk.Toplevel(self.root);w.title('Ideal lifting effort (not collision-filtered)');w.geometry('730x700');fig=Figure(figsize=(7,6),dpi=100)
        series=[(1,'dφ / dθ')]+[(i,n) for i,n in [(2,'COM dy/dθ [m/rad]'),(3,'AB gravity torque [N·m]'),(4,'AB handle force [N]')] if np.isfinite(data[:,i]).any()]
        for k,(i,n) in enumerate(series,1):
            ax=fig.add_subplot(len(series),1,k);ax.plot(data[:,0],data[:,i]);ax.set_ylabel(n);ax.grid(alpha=.3);ax.axhline(0,color='grey',lw=.6)
            if k==len(series):ax.set_xlabel('TAB rotation Δφ [deg]')
        fig.tight_layout();canvas=FigureCanvasTkAgg(fig,master=w);canvas.get_tk_widget().pack(fill='both',expand=True);canvas.draw();ttk.Label(w,text='Connected scan range; may include collisions. Force is signed; magnitude is effort.').pack();
        if np.isfinite(data[:,4]).any():ttk.Label(w,text=f'Peak sampled absolute handle force: {np.nanmax(np.abs(data[:,4])):.2f} N (includes any colliding poses)').pack()

    def export_designs(self):
        path=self.folder/'TAB_Hinge_Design_Comparison_V18.csv'
        with path.open('w',newline='',encoding='utf-8') as f:
            w=csv.writer(f); w.writerow(['Name','Type','Parent','Shortlist','Safe opening deg','Direction','Scan coordinate','Safe endpoint deg','Safe min clearance mm','Safe clearance pair','Full scan minimum clearance mm','Full scan minimum pair','Pair minimum clearances mm','Transmission deg','Fail samples','Total samples','Settings','Geometry signature','Closed joints mm','First loop classification','s mm','p mm','q mm','l mm','p/s','q/s','l/s'])
            for d in self.designs:
                r=d['metrics'];b=r['best'];w.writerow([d['name'],d['mode'],d.get('parent'),d.get('shortlist'),b['safe'],b['direction'],r['settings'].get('drive_coordinate','AB'),b['safe_input'],b['clear'],b.get('clear_pair'),r.get('global_clear'),r.get('global_clear_pair'),json.dumps(r.get('pair_minima',{}),sort_keys=True),b['quality'],r['hits'],r['total'],json.dumps(r['settings']),d['signature'],json.dumps(d['points']),*self.export_link_info(d)])
        self.status.set('Exported '+str(path.resolve()))


# V10: named geometry presets, candidate snapshots, and recording.
import os, sys, time, subprocess, shutil
from datetime import datetime
from tkinter import filedialog

class ViewerV18(App):
    def __init__(self, root, folder=None):
        self._ready=False
        self._restoring=False
        self._recording=False
        self._timer=None
        self._frames=[]
        self._samples=[]
        super().__init__(root,folder)
        self.folder=self.folder.resolve()
        self.statefile=self.statefile.resolve()
        self.designfile=self.designfile.resolve()
        self.presets_file=self.folder/'TAB_Hinge_Geometry_Presets.json'
        self.boundary_presets_file=self.folder/'TAB_Hinge_Boundary_Presets.json'
        self.boundary_presets={}
        if self.boundary_presets_file.exists():
            try:
                self.boundary_presets=json.loads(self.boundary_presets_file.read_text(encoding='utf-8')).get('presets',{})
                if not isinstance(self.boundary_presets,dict):raise ValueError('Invalid boundary presets')
            except (OSError,ValueError,TypeError) as e:
                self.boundary_presets={}; messagebox.showwarning('Boundary presets',str(e),parent=root)
        self.boundary_name=tk.StringVar()
        self.boundary_combos=[]
        self.build_boundary_preset_controls(self.geo)
        self.build_boundary_preset_controls(self.mech)
        self.record_dir=self.folder/'TAB_Hinge_Recordings'
        self.export_file=self.folder/'TAB_Hinge_Design_Comparison_V18.csv'
        self.presets={}
        if self.presets_file.exists():
            try:
                self.presets=json.loads(self.presets_file.read_text(encoding='utf-8')).get('presets',{})
                if not isinstance(self.presets,dict): raise ValueError('Invalid preset file')
            except (OSError,ValueError,TypeError) as e:
                self.presets={}
                messagebox.showwarning('Preset file',str(e),parent=root)
        self.preset_name=tk.StringVar()
        self.heading(self.geo,'3. Reusable geometry presets')
        self.note(self.geo,'Presets remember component assignments, deleted curves, visibility, boundaries and tracking points for this exact CSV and scale.')
        f=self.row(self.geo)
        self.preset_combo=ttk.Combobox(f,textvariable=self.preset_name,values=sorted(self.presets),width=22)
        self.preset_combo.pack(side='left',fill='x',expand=True)
        self.button(f,'Save preset',self.save_preset,'Name the current geometry configuration.').pack(side='left')
        f=self.row(self.geo)
        self.button(f,'Load preset',self.load_preset,'Restore saved component groups and deleted curves.').pack(side='left')
        self.button(f,'Delete preset',self.delete_preset,'Remove the named preset, not any curves.').pack(side='left',padx=5)
        outer_tab=ttk.Frame(self.tabs)
        self.tabs.add(outer_tab,text='Files / Rec.'); outer=self.make_scroll_tab(outer_tab)
        self.heading(outer,'Motion recording')
        self.note(outer,'Start recording, move the input or manual sliders, then stop. Saves the plotted motion as a GIF and timestamped pose data as CSV. Limit: 120 seconds at approximately 5 frames/s. Keep this window open while recording.')
        self.rec_status=tk.StringVar(value='Not recording')
        self.rec_mp4=tk.BooleanVar(value=False)
        self.check(outer,'Also export MP4 (requires ffmpeg on PATH)',self.rec_mp4,lambda:None,'Optional H.264 copy of the GIF.').pack(anchor='w')
        f=self.row(outer)
        self.start_btn=self.button(f,'Start recording',self.start_record,'Capture the plot and pose data while you operate the viewer.')
        self.start_btn.pack(side='left')
        self.stop_btn=self.button(f,'Stop and save',self.stop_record,'Save the animation and pose log to the recordings folder.')
        self.stop_btn.pack(side='left',padx=5)
        self.stop_btn.configure(state='disabled')
        ttk.Label(outer,textvariable=self.rec_status,wraplength=445).pack(anchor='w')
        self.heading(outer,'Project files and exports')
        self.note(outer,'All paths are based on the script / CSV folder, not the VS Code working directory. A missing file has not been saved yet.')
        f=self.row(outer)
        self.button(f,'Save project now',self.save_state,'Save current groups, deleted curves, settings and mechanism.').pack(side='left')
        self.button(f,'Export comparison CSV',self.export_designs,'Write the candidate comparison CSV.').pack(side='left',padx=4)
        f=self.row(outer)
        self.button(f,'Open project folder',lambda:self.open_folder(self.folder),'Open the exact output location in Explorer.').pack(side='left')
        self.button(f,'Open recordings',lambda:self.open_folder(self.record_dir),'Open the recording output directory.').pack(side='left',padx=4)
        self.button(outer,'Refresh file list',self.refresh_files,'Check which files exist now.').pack(anchor='w')
        self.file_text=tk.Text(outer,height=14,wrap='word',font=('Consolas',9))
        self.file_text.pack(fill='both',expand=True,pady=5)
        self.tabs.bind('<<NotebookTabChanged>>',lambda e:self.refresh_files(),add='+')
        # Restore UI preferences from exact-geometry project, including V9 migration.
        for p in (self.statefile,self.folder/'TAB_Hinge_Groups_V17.json',self.folder/'TAB_Hinge_Groups_V16.json',self.folder/'TAB_Hinge_Groups_V15.json',self.folder/'TAB_Hinge_Groups_V14.json',self.folder/'TAB_Hinge_Groups_V13.json',self.folder/'TAB_Hinge_Groups_V12.json',self.folder/'TAB_Hinge_Groups_V11.json',self.folder/'TAB_Hinge_Groups_V10.json',self.folder/'TAB_Hinge_Groups_V9.json'):
            if not p.exists(): continue
            try:
                st=json.loads(p.read_text(encoding='utf-8'))
                if st.get('geometry_hash')!=self.geometry_hash or st.get('scale')!=SCALE: break
                for g,v in st.get('visibility',{}).items():
                    if g in self.vis:self.vis[g].set(bool(v))
                for k,v in st.get('trace_visibility',{}).items():
                    if k in self.trace:self.trace[k].set(bool(v))
                saved_planes=st.get('plane_assignments',{})
                if isinstance(saved_planes,dict):
                    self.plane_assignments={mode:normalized_planes(mode,values) for mode,values in saved_planes.items() if mode in JOINTS and isinstance(values,dict)}
                saved_rules=st.get('pair_clearances',{})
                if isinstance(saved_rules,dict):self.pair_clearances={mode:normalize_clearances(mode,values) for mode,values in saved_rules.items() if mode in JOINTS and isinstance(values,dict)}
                self.show_boundary.set(bool(st.get('show_boundary',True)))
                self.boundary_name.set(st.get('boundary_preset_name',''))
                opts=st.get('scan_ui',{})
                for k in ('lo','hi','step','target','threshold','link_half_width','obstacle_half_width','joint_relief_radius','unassigned','seam','live','show_fail_samples','snap_refine'):
                    if k in opts and (k not in ('lo','hi','step') or st.get('drive_coordinate')=='TAB'):getattr(self,k).set(opts[k])
                self.show_labels.set(st.get('show_labels',st.get('show_link_labels',True))); self.label_button.configure(text='Hide labels' if self.show_labels.get() else 'Show labels')
                self.preset_name.set(st.get('preset_name',''))
            except (ValueError,OSError,TypeError) as e:
                self.status.set('UI preference load warning: '+str(e))
            break
        self._ready=True
        self.root.protocol('WM_DELETE_WINDOW',self.close_viewer)
        self.update_traces()
        self.update_library()
        self.refresh_files()
        self.refresh()

    def snapshot(self):
        return dict(geometry_hash=self.geometry_hash,scale=SCALE,
            assignments=dict(self.assignment),deleted=sorted(self.deleted),
            visibility={g:v.get() for g,v in self.vis.items()},
            boundary=self.boundary,restrict=self.restrict.get(),
            exclusion=self.exclusion,restrict_exclusion=self.restrict_exclusion.get(),
            track_points=None if self.track is None else self.track.tolist(),
            closed_groups=list(self.closed_groups),closed_signature=self.closed_signature)

    def validate_snapshot(self,p):
        if p.get('geometry_hash')!=self.geometry_hash or p.get('scale')!=SCALE:
            raise ValueError('Preset/candidate uses a different CSV or scale. Nothing restored.')
        a=p.get('assignments',{})
        if set(a)!=set(self.all_curves) or any(v not in COLORS for v in a.values()):
            raise ValueError('Curve IDs or groups do not match the current drawing.')
        if not set(p.get('deleted',[]))<=set(self.all_curves):
            raise ValueError('Unknown deleted curve IDs.')
        for k in ('boundary','exclusion'):
            vertices=p.get(k)
            if vertices is not None:
                if MultiLineString is None: raise ValueError('Install shapely to restore boundaries.')
                poly=Polygon(vertices)
                if not poly.is_valid or poly.area<=EPS: raise ValueError('Invalid saved '+k)
        track=p.get('track_points')
        if track is not None and (np.asarray(track).shape!=(2,2) or not np.isfinite(track).all()):
            raise ValueError('Invalid saved tracking points.')

    def apply_snapshot(self,p):
        self.validate_snapshot(p)
        self._restoring=True
        try:
            self.reset()
            self.assignment=dict(p['assignments'])
            self.deleted=set(p.get('deleted',[]))
            self.curves={k:v for k,v in self.all_curves.items() if k not in self.deleted}
            self.undo_stack=[]
            self.boundary=p.get('boundary'); self.exclusion=p.get('exclusion')
            self.restrict.set(bool(p.get('restrict') and self.boundary))
            self.restrict_exclusion.set(bool(p.get('restrict_exclusion') and self.exclusion))
            self.constraints_enabled=self.restrict.get(); self.exclusion_enabled=self.restrict_exclusion.get()
            for g,v in p.get('visibility',{}).items():
                if g in self.vis:self.vis[g].set(bool(v))
            self.geometry_changed()
            self.track=None if p.get('track_points') is None else np.asarray(p['track_points'],float)
            if p.get('closed_signature')==self.signature():
                self.closed_groups=list(p.get('closed_groups',[]))
                self.closed_signature=self.signature()
            self.update_traces()
            self.update_library()
            self.refresh()
        finally:
            self._restoring=False

    def save_preset(self):
        n=self.preset_name.get().strip()
        if not n:return self.status.set('Enter a preset name first.')
        if n in self.presets and not messagebox.askyesno('Overwrite preset','Replace '+n+'?',parent=self.root):return
        self.presets[n]=self.snapshot()
        self.write_json(self.presets_file,{'presets':self.presets})
        self.preset_combo.configure(values=sorted(self.presets))
        self.save_state()
        self.status.set('Preset saved: '+n+' | '+str(self.presets_file))

    def load_preset(self):
        n=self.preset_name.get().strip()
        if n not in self.presets:return self.status.set('Choose a saved preset.')
        try:self.apply_snapshot(self.presets[n])
        except (ValueError,TypeError,KeyError) as e:return self.status.set(str(e))
        self.save_state()
        self.status.set('Preset restored: '+n)

    def delete_preset(self):
        n=self.preset_name.get().strip()
        if n in self.presets and messagebox.askyesno('Delete preset','Delete '+n+'?',parent=self.root):
            del self.presets[n]
            self.write_json(self.presets_file,{'presets':self.presets})
            self.preset_name.set('')
            self.preset_combo.configure(values=sorted(self.presets))
            self.save_state()

    def save_state(self):
        try:
            super().save_state()
            p=json.loads(self.statefile.read_text(encoding='utf-8'))
            p.update(visibility={g:v.get() for g,v in self.vis.items()},
                trace_visibility={g:v.get() for g,v in self.trace.items()},
                scan_ui={k:getattr(self,k).get() for k in ('lo','hi','step','target','threshold','link_half_width','obstacle_half_width','joint_relief_radius','unassigned','seam','live','show_fail_samples','snap_refine')},
                plane_assignments=self.plane_assignments,pair_clearances=self.pair_clearances,
                show_boundary=self.show_boundary.get(),boundary_preset_name=self.boundary_name.get() if hasattr(self,'boundary_name') else '',
                show_labels=self.show_labels.get(),show_link_labels=self.show_labels.get(),
                preset_name=self.preset_name.get() if hasattr(self,'preset_name') else '')
            self.write_json(self.statefile,p)
            self.status.set('Project saved: '+str(self.statefile.resolve()))
            self.refresh_files()
        except (OSError,ValueError) as e:
            self.status.set('SAVE FAILED: '+str(e))
            raise

    def constraint_changed(self):
        super().constraint_changed()
        self.autosave_geometry()

    def build_boundary_preset_controls(self,parent):
        self.heading(parent,'Named mounting boundaries')
        self.note(parent,'Save or restore just the allowed and excluded polygons, without changing the linkage or curve assignments. Draw/clear actions also autosave the active project.')
        bf=self.row(parent)
        combo=ttk.Combobox(bf,textvariable=self.boundary_name,values=sorted(self.boundary_presets),width=22)
        combo.pack(side='left',fill='x',expand=True); self.boundary_combos.append(combo)
        self.button(bf,'Save boundaries',self.save_boundary_preset,'Save both polygons and their enable states by name.').pack(side='left')
        bf=self.row(parent)
        self.button(bf,'Load boundaries',self.load_boundary_preset,'Restore both saved mounting polygons.').pack(side='left')
        self.button(bf,'Delete preset',self.delete_boundary_preset,'Remove only the named boundary preset.').pack(side='left',padx=4)
    def update_boundary_combos(self):
        for combo in self.boundary_combos:combo.configure(values=sorted(self.boundary_presets))

    def save_boundary_preset(self):
        name=self.boundary_name.get().strip()
        if not name:return self.status.set('Enter a boundary preset name.')
        if name in self.boundary_presets and not messagebox.askyesno('Overwrite boundary preset','Replace '+name+'?',parent=self.root):return
        item=dict(geometry_hash=self.geometry_hash,scale=SCALE,boundary=self.boundary,
                  exclusion=self.exclusion,restrict=self.restrict.get(),restrict_exclusion=self.restrict_exclusion.get(),
                  show_boundary=self.show_boundary.get())
        updated=dict(self.boundary_presets); updated[name]=item
        try:self.write_json(self.boundary_presets_file,{'presets':updated})
        except (OSError,ValueError) as e:return self.status.set('Boundary save failed: '+str(e))
        self.boundary_presets=updated; self.update_boundary_combos()
        self.autosave_geometry(); self.status.set('Boundary preset saved: '+name)

    def load_boundary_preset(self):
        name=self.boundary_name.get().strip(); item=self.boundary_presets.get(name)
        if item is None:return self.status.set('Choose a saved boundary preset.')
        try:
            if item.get('geometry_hash')!=self.geometry_hash or item.get('scale')!=SCALE:raise ValueError('Boundary preset uses a different drawing or scale.')
            for key in ('boundary','exclusion'):
                if item.get(key) is not None:
                    if MultiLineString is None:raise ValueError('Install shapely to restore boundaries.')
                    poly=Polygon(item[key])
                    if not poly.is_valid or poly.area<=EPS:raise ValueError('Invalid saved '+key)
        except (ValueError,TypeError,KeyError) as e:return self.status.set(str(e))
        self.boundary=item.get('boundary'); self.exclusion=item.get('exclusion')
        self.boundary_pending=None; self.restrict.set(bool(item.get('restrict') and self.boundary))
        self.restrict_exclusion.set(bool(item.get('restrict_exclusion') and self.exclusion))
        self.show_boundary.set(bool(item.get('show_boundary',True)))
        self.constraint_changed()
        bad=self.region_violations(self.mechanism.p if self.mechanism else {})
        self.status.set('Boundary preset loaded: '+name+(' | '+ '; '.join(bad) if bad else ''))

    def delete_boundary_preset(self):
        name=self.boundary_name.get().strip()
        if name not in self.boundary_presets:return
        if not messagebox.askyesno('Delete boundary preset','Remove '+name+'?',parent=self.root):return
        updated=dict(self.boundary_presets); updated.pop(name)
        try:self.write_json(self.boundary_presets_file,{'presets':updated})
        except (OSError,ValueError) as e:return self.status.set('Boundary deletion failed: '+str(e))
        self.boundary_presets=updated; self.boundary_name.set(''); self.update_boundary_combos();self.autosave_geometry()

    def autosave_geometry(self):
        if self._ready and not self._restoring:
            try:self.save_state()
            except (OSError,ValueError):pass

    def assign(self):
        sig=self.signature()
        super().assign()
        if sig!=self.signature():self.autosave_geometry()

    def geometry_changed(self):
        super().geometry_changed()
        self.autosave_geometry()

    def add_design(self):
        n=len(self.designs)
        super().add_design()
        if len(self.designs)>n:
            self.designs[-1]['geometry_snapshot']=self.snapshot()
            self.save_designs()
            self.save_state()
            self.status.set('Candidate and geometry saved: '+str(self.designfile))

    def load_design(self):
        i=self.chosen()
        if i is None:return self.status.set('Select a candidate row first.')
        d=self.designs[i]; p=d.get('geometry_snapshot')
        if p is not None:
            try:
                self.validate_snapshot(p)
                m=Mechanism(d['mode'],d['points'])
                settings=dict(boundary=p.get('boundary') if p.get('restrict') else None,
                              exclusion=p.get('exclusion') if p.get('restrict_exclusion') else None)
                self.validate_region(m.p,settings)
                self.apply_snapshot(p)
            except (ValueError,TypeError,KeyError) as e:return self.status.set('Candidate not loaded: '+str(e))
            # The tree may have been rebuilt by geometry_changed.
            self.table.selection_set(str(i))
        elif d.get('signature')!=self.signature():
            if not messagebox.askyesno('Legacy candidate','This older candidate has no geometry snapshot and the current geometry differs. Load only its mechanism?',parent=self.root):return
        super().load_design()
        if self.active_design==d['name']:self.save_state()

    def refresh_files(self):
        if not hasattr(self,'file_text'):return
        items=[('Input CSV',self.folder/'TAB_Hinge_Section.csv'),('Project / assignments',self.statefile),
               ('Saved candidates',self.designfile),('Named presets',self.presets_file),('Boundary presets',self.boundary_presets_file),
               ('Comparison export',self.export_file),('Motion recordings',self.record_dir)]
        out=['PROJECT DIRECTORY\n'+str(self.folder),'']
        for name,path in items:
            state='EXISTS' if path.exists() else 'NOT SAVED YET'
            out.append(name+' ['+state+']\n'+str(path.resolve())+'\n')
        if self.record_dir.exists():
            out.append('Recent recordings:')
            out.extend(p.name for p in sorted(self.record_dir.iterdir(),key=lambda p:p.stat().st_mtime,reverse=True)[:12])
        self.file_text.configure(state='normal')
        self.file_text.delete('1.0','end')
        self.file_text.insert('1.0','\n'.join(out))
        self.file_text.configure(state='disabled')

    def export_designs(self):
        try:
            super().export_designs()
            self.refresh_files()
        except OSError as e:self.status.set('CSV export failed: '+str(e))

    def open_folder(self,p):
        try:
            p.mkdir(parents=True,exist_ok=True)
            if sys.platform=='win32':os.startfile(str(p))
            else:subprocess.Popen(['open' if sys.platform=='darwin' else 'xdg-open',str(p)])
            self.refresh_files()
        except OSError as e:self.status.set(str(e))

    def start_record(self):
        if self._recording:return
        if self._frames and not messagebox.askyesno('Unsaved recording','Discard unsaved frames and start again?',parent=self.root):return
        try:
            from PIL import Image
        except ImportError:return self.rec_status.set('Install Pillow: python -m pip install pillow')
        self._recording=True
        self._frames=[];self._samples=[]
        self._start_time=time.monotonic()
        self._record_snapshot=self.snapshot()
        self._record_mechanism=None if self.mechanism is None else {'mode':self.mechanism.mode,'points':self.mechanism.serial()}
        self.start_btn.configure(state='disabled');self.stop_btn.configure(state='normal')
        self.capture_frame()

    def capture_frame(self):
        self._timer=None
        if not self._recording:return
        try:
            from PIL import Image
            self.canvas.draw()
            img=Image.fromarray(np.asarray(self.canvas.buffer_rgba()).copy()).convert('RGB')
            img.thumbnail((900,700))
            # Keep a fixed frame size even if the window is resized during recording.
            if self._frames:
                img=img.resize(self._frames[0].size)
            self._frames.append(img.quantize(colors=96))
            elapsed=time.monotonic()-self._start_time
            pose=self.current()
            solved=self.mechanism.solve_tab(self.angle.get()) if self.drive.get()=='Mechanism' and self.mechanism else None
            row=[round(elapsed,3),self.drive.get(),self.angle.get(),'' if solved is None else solved[0],*[v.get() for v in self.manual],pose is not None]
            if pose is None:row.extend(['','',''])
            else:row.extend([float(pose[1][0]),float(pose[1][1]),float(pose[2])])
            self._samples.append(row)
            self.rec_status.set(f'Recording: {elapsed:.1f} s | {len(self._frames)} frames')
            if elapsed>=120 or len(self._frames)>=600:self.stop_record();return
            self._timer=self.root.after(200,self.capture_frame)
        except Exception as e:
            self._recording=False
            self.start_btn.configure(state='normal');self.stop_btn.configure(state='normal' if self._frames else 'disabled')
            self.rec_status.set('Recording error: '+str(e)+' | Stop and save to recover captured frames.')

    def stop_record(self):
        if not self._recording and not self._frames:return
        self._recording=False
        if self._timer is not None:
            self.root.after_cancel(self._timer);self._timer=None
        self.start_btn.configure(state='normal');self.stop_btn.configure(state='disabled')
        if not self._frames:return
        try:
            self.record_dir.mkdir(parents=True,exist_ok=True)
            stem=self.record_dir/('Motion_'+datetime.now().strftime('%Y%m%d_%H%M%S_%f'))
            gif=stem.with_suffix('.gif'); csvpath=stem.with_suffix('.csv')
            durations=[max(10,round((b[0]-a[0])*1000/10)*10) for a,b in zip(self._samples,self._samples[1:])]+[200]
            self._frames[0].save(gif,save_all=True,append_images=self._frames[1:],duration=durations,loop=0,optimize=False)
            with csvpath.open('w',newline='',encoding='utf-8') as f:
                w=csv.writer(f);w.writerow(['Elapsed_s','Drive_mode','Requested_TAB_deg','Internal_AB_deg','Manual_dx_mm','Manual_dy_mm','Manual_rotation_deg','Valid_pose','TAB_transform_tx_mm','TAB_transform_ty_mm','TAB_rotation_deg']);w.writerows(self._samples)
            self.write_json(stem.with_suffix('.json'),{'geometry':self._record_snapshot,'mechanism':self._record_mechanism,'units':'mm, degrees, seconds'})
            msg='Saved GIF, CSV and JSON: '+str(stem)
            if self.rec_mp4.get():
                if shutil.which('ffmpeg'):
                    try:
                        subprocess.run(['ffmpeg','-y','-v','error','-i',str(gif),'-vf','pad=ceil(iw/2)*2:ceil(ih/2)*2','-pix_fmt','yuv420p','-movflags','+faststart',str(stem.with_suffix('.mp4'))],check=True,timeout=90,stdout=subprocess.DEVNULL,stderr=subprocess.PIPE)
                        msg+=' | MP4 saved'
                    except (subprocess.SubprocessError,OSError) as e:msg+=' | MP4 failed: '+str(e)
                else:msg+=' | MP4 skipped: ffmpeg unavailable'
            self.rec_status.set(msg)
            self.status.set(msg)
            self._frames=[];self._samples=[]
            self.refresh_files()
        except (OSError,ValueError) as e:
            self.stop_btn.configure(state='normal')
            self.rec_status.set('Save failed; frames retained. Retry Stop and save: '+str(e))

    def close_viewer(self):
        if self._recording:self.stop_record()
        if self._frames and not messagebox.askyesno('Unsaved recording','Close and discard unsaved recording frames?',parent=self.root):return
        try:self.save_state()
        except (OSError,ValueError):
            if not messagebox.askyesno('Save failed','Close without saving?',parent=self.root):return
        self.root.destroy()


if __name__=='__main__':
    root=tk.Tk()
    try: app=ViewerV18(root)
    except Exception as exc:
        messagebox.showerror('Viewer startup failed',str(exc),parent=root); root.destroy(); raise
    root.mainloop()
