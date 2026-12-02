"""Blue Sky Solar TAB hinge synthesis viewer. Python 3.10+; tkinter, numpy,
pandas, matplotlib, shapely. Run alongside TAB_Hinge_Section.csv.
V19 displays calibrated vehicle Y,Z in mm; legacy drawing coordinates are retained internally for lossless migration.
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

SCALE = 2.0  # Provisional CATIA drawing 1:2 scale; verify against a known CAD dimension.
BAB_GROUND_CLEARANCE = 77.0  # full-size mm, applied after drawing scaling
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
    # All named rib envelopes share one configurable TAB/Rib clearance rule.
    a='Rib' if str(a).startswith('Rib ') else str(a)
    b='Rib' if str(b).startswith('Rib ') else str(b)
    return ' / '.join(sorted((a,b)))

def clearance_pairs_for_mode(mode):
    links=['Link '+name for name in physical_link_segments(mode)]
    fixed=[name for name in COLORS if name!='TAB']
    pairs=[('TAB',g) for g in fixed]
    pairs.append(('TAB','Rib'))  # one override applies to every user-defined rib envelope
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
    """Return required surface-to-surface gap in mm.

    Pair overrides are absolute values and replace (not add to or floor against)
    the global default. A value of zero still rejects actual intersections.
    Roll-cage grace is already represented by shrinking its envelope; its
    default additional clearance therefore remains zero unless overridden.
    Joint spacing is a separate pivot-centre requirement.
    """
    key=clearance_pair_key(*name.split(' vs ',1))
    if 'v19' in s and name.startswith('Joint ') and ' vs Joint ' in name:
        return float(s['v19'].get('spacing',0.))
    rules=s.get('pair_clearances',{})
    if key==clearance_pair_key('TAB','Roll cage'):
        return float(rules.get(key,0.))
    if key in rules:
        return float(rules[key])
    return float(s.get('threshold',25.4))

def full_range_feasible(result):
    """Both requested directions must reach their endpoints with no sampled failures."""
    return bool(result and result.get('total',0)>0 and result.get('pair_minima')
                and result.get('hits',0)==0 and len(result.get('branches',[]))==2
                and all(not b['stopped'] and b['first'] is None for b in result['branches']))

def ground_joint_keys(mode):
    return {'A','D'} if mode in ('4-bar','Watt I') else {'A','D','G'}

def ground_support_exempt(mode,a,b,s):
    """Ground-connected moving members may project over mounting supports.
    This never exempts TAB, BAB, ribs, moving-member pairs or other obstacles.
    """
    if not s.get('v19',{}).get('ignore_ground_supports',True):return False
    if a in ('Chassis','Internal structure'):a,b=b,a
    if b not in ('Chassis','Internal structure') or not a.startswith('Link '):return False
    edges=physical_link_segments(mode).get(a[5:],())
    return bool(ground_joint_keys(mode)&{k for edge in edges for k in edge})


def edge_color(mode,edge):
    if frozenset(edge)==frozenset(carrier_edge(mode)): return '#9333ea'  # distinct TAB carrier
    if edge==('A','D') or (mode!='Watt I' and edge==('A','G')): return '#777777'
    if edge==('A','B'): return '#df7900'
    if mode=='Watt I':
        if edge in [('B','C'),('B','E'),('C','E')]: return '#0891b2'
        if edge in [('C','D'),('D','F'),('C','F')]: return '#16834a'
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
    exact=bool(pts) or moving.distance(fixed)<=1e-7
    if not pts:
        pts.append(tuple(nearest_points(moving,fixed)[0].coords[0][:2]))
    unique=[]
    for p in pts:
        if not any(math.hypot(p[0]-q[0],p[1]-q[1])<=tolerance for q in unique):
            unique.append(p)
    return unique,exact

# Shared-pin contact is a topological/directional exception, not a blanket hole
# around the joint. Geometry is evaluated in the closed TAB frame for stability.
PIN_CONTACT_TOL = 1e-7  # mm, numerical tolerance only
PIN_NUMERICAL_CUT = 1e-3  # mm, used only AFTER proving contact is at an inward pin


def tab_interior_reference(geo, settings):
    """Reconstruct the closed shell for inside/outside classification only.

    Small endpoint gaps (<=2 mm) in DXF linework may be bridged here. Never
    add those bridges to the actual collision geometry. A manually drawn
    interior is a fallback, not a replacement for a reconstructible shell.
    """
    from shapely.ops import linemerge
    def line_parts(g):
        if g is None or g.is_empty:return
        if g.geom_type == 'Polygon':yield from line_parts(g.boundary)
        elif g.geom_type in ('LineString','LinearRing'):yield LineString(g.coords)
        elif hasattr(g,'geoms'):
            for part in g.geoms:yield from line_parts(part)
    parts=[p for k in ('TAB','BAB') for p in line_parts(geo.get(k))]
    if parts and 'BAB' in geo:
        merged=unary_union(parts)
        if merged.geom_type != 'LineString':merged=linemerge(merged)
        ends=[np.array(q) for line in line_parts(merged) if not line.is_ring for q in (line.coords[0],line.coords[-1])]
        possible=sorted((float(np.linalg.norm(a-b)),i,j) for i,a in enumerate(ends) for j,b in enumerate(ends) if j>i and PIN_CONTACT_TOL<float(np.linalg.norm(a-b))<=2.)
        used=set(); bridges=[]
        for _,i,j in possible:
            if i not in used and j not in used:
                bridges.append(LineString([ends[i],ends[j]]));used.update((i,j))
        polys=list(polygonize(unary_union([*parts,*bridges])))
        if polys:
            return max(polys,key=lambda p:p.area)
    cfg=settings.get('v19',{}); vertices=cfg.get('interior') or settings.get('boundary')
    if vertices:
        poly=Polygon(vertices)
        if poly.is_valid and poly.area>EPS:return poly
    return None


def tab_pin_departure(pin,other,skin,interior):
    """True only when a shared endpoint departs into the closed shell interior.

    The small probe is relative to the material surface, not global up/down;
    both hinge sides and rotated poses use the same rule. A tangent/ambiguous
    departure is conservative. Solid TAB material is never an allowed side.
    """
    pin=np.asarray(pin,float);other=np.asarray(other,float);v=other-pin;length=np.linalg.norm(v)
    if length<=PIN_CONTACT_TOL:return False
    anchor=np.array(nearest_points(Point(pin),skin)[1].coords[0]);u=v/length
    if interior is not None and interior.boundary.distance(Point(anchor))<=1e-5:
        # Probe very locally so a remote second surface does not determine side.
        q=Point(anchor+u*min(.01,length*.1))
        return bool(interior.contains(q) and not skin.covers(q))
    if skin.geom_type in ('Polygon','MultiPolygon'):
        # A filled material region has an unambiguous free side even when
        # the enclosing body outline is not available.
        q=Point(anchor+u*min(.01,length*.1))
        return not skin.covers(q)
    return False


def tab_link_contact_shape(name,shape,tab,r,m,s,skin,interior):
    """Relieve local inward attachment footprints, including recessed pins.

    Test every centreline against the real skin before any trimming. Only
    exact shared-pin inward contact is permitted; recessed pins must be on
    the interior side. No relief may hide a centreline crossing or overlap.
    """
    R,T,_,j,_=r; carrier=set(carrier_edge(m.mode)); allowed=set()
    edges=physical_link_segments(m.mode)[name.removeprefix('Link ')]
    width=float(s.get('link_half_width',0));ow=float(s.get('obstacle_half_width',0))
    clearance=required_clearance(f'{name} vs TAB',s)
    radius=max(PIN_NUMERICAL_CUT,width+ow+float(s.get('joint_relief_radius',0))+clearance+PIN_NUMERICAL_CUT)
    for a,b in edges:
        pts={k:np.asarray(m.p[k] if k in carrier else R.T@(j[k]-T),float) for k in (a,b)}
        line=LineString([pts[a],pts[b]])
        hits=line.intersection(skin)
        exact=[]
        for k,l in ((a,b),(b,a)):
            if k not in carrier:continue
            pin=Point(pts[k]);distance=skin.distance(pin)
            if distance<=PIN_CONTACT_TOL:
                if not tab_pin_departure(pts[k],pts[l],skin,interior):
                    return shape,'Shared pin departs through TAB to exterior (or side cannot be resolved)'
                exact.append(pin);allowed.add(k)
            elif distance<=radius and interior is not None and interior.contains(pin) and not skin.covers(pin):
                # Local finite-width/clearance interference at an inward,
                # recessed mounting pin is intentional, not a skin crossing.
                allowed.add(k)
        if not hits.is_empty:
            if not exact:return shape,'Physical TAB crossing or non-shared contact'
            mask=unary_union([p.buffer(PIN_CONTACT_TOL) for p in exact])
            if not hits.difference(mask).is_empty:
                return shape,'Physical TAB crossing or overlap beyond shared pin'
    if not allowed:return shape,'Mandatory TAB/link check (all planes)'
    effective=shape.difference(unary_union([Point(j[k]).buffer(radius,resolution=24) for k in allowed]))
    if effective.is_empty:
        return shape,'Link entirely inside pin footprint; cannot verify remaining clearance'
    return effective,'Inward attachment footprint allowed (surface or recessed pin); remaining link checked'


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

def scale_mechanism_points(mode, points, factor, anchor=None):
    """Uniform similarity transform of every joint, including ground pivots."""
    factor=float(factor)
    if not math.isfinite(factor) or factor<=0:
        raise ValueError('Scale factor must be finite and greater than zero.')
    fixed=ground_joint_keys(mode)
    if not fixed.issubset(points):
        raise ValueError('The mechanism is missing one or more fixed pivots.')
    if anchor is None:
        anchor=np.mean([np.asarray(points[k],float) for k in sorted(fixed)],axis=0)
    anchor=np.asarray(anchor,float)
    if anchor.shape!=(2,) or not np.isfinite(anchor).all():
        raise ValueError('Scale centre must be a finite two-dimensional point.')
    return {k:(anchor+factor*(np.asarray(points[k],float)-anchor)).tolist() for k in JOINTS[mode]}


def scale_path_samples(m, end, count=41):
    """Sample the existing closed-connected TAB branch, not an alternate branch."""
    samples=[]
    for angle in np.linspace(0.,float(end),count):
        solved=m.solve_tab(angle)
        if solved is None:break
        samples.append((float(angle),solved[1]))
    return samples


def path_fit_scale_centre(m, samples):
    """Least-squares centre minimizing full-size TAB translation error.

    Under similarity scaling, T_new=s*T+(1-s)*(I-R)*centre. The TAB skin
    itself is not scaled, so at a given angle its displacement error is
    identical at every point on it. Fit over the sampled operating branch.
    """
    anchor=np.mean([m.p[k] for k in sorted(ground_joint_keys(m.mode))],axis=0)
    if len(samples)<2:return anchor
    A=np.vstack([np.eye(2)-pose[0] for _,pose in samples])
    b=np.concatenate([pose[1] for _,pose in samples])
    fit,_,rank,_=np.linalg.lstsq(A,b,rcond=None)
    return fit if rank==2 and np.isfinite(fit).all() else anchor


def feasible_scale_centre(m, samples, factor, validate):
    """Find the closest tested path-fit centre satisfying placement constraints.

    Search from the unconstrained least-squares centre toward the ground
    centroid, then refine the first feasible interval. This is a bounded
    line search, not a global feasibility or collision optimization.
    """
    fit=path_fit_scale_centre(m,samples)
    centroid=np.mean([m.p[k] for k in sorted(ground_joint_keys(m.mode))],axis=0)
    last_error=None
    def trial(t):
        nonlocal last_error
        anchor=centroid+t*(fit-centroid)
        try:
            candidate=Mechanism(m.mode,scale_mechanism_points(m.mode,m.serial(),factor,anchor))
            validate(candidate)
            return anchor,candidate
        except ValueError as e:
            last_error=e
            return None
    upper=1.
    for t in np.linspace(1.,0.,21):
        t=float(t);valid=trial(t)
        if valid is not None:
            if t==1.:return *valid,False
            lower=t
            for _ in range(10):
                mid=(lower+upper)/2.;test=trial(mid)
                if test is not None:lower=mid;valid=test
                else:upper=mid
            return *valid,True
        upper=t
    raise ValueError(f'No valid scale centre found between best-fit and ground centroid: {last_error}. Try another scale factor.')


def scale_path_deviation(candidate, samples):
    """Displacement of the unscaled TAB at corresponding rotation angles."""
    gaps=[]
    for angle,old in samples:
        solved=candidate.solve_tab(angle)
        if solved is None:break
        gaps.append(float(np.linalg.norm(solved[1][1]-old[1])))
    return dict(count=len(gaps), rms=float(np.sqrt(np.mean(np.square(gaps)))) if gaps else None,
                maximum=max(gaps) if gaps else None, endpoint=gaps[-1] if gaps else None)


def moving_link_length(m):
    ground=ground_joint_keys(m.mode)
    return float(sum(np.linalg.norm(m.p[a]-m.p[b]) for a,b in m.links() if not (a in ground and b in ground)))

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
        self.statefile=self.folder/'TAB_Hinge_Groups_V32.json'; self.designfile=self.folder/'TAB_Hinge_Designs_V32.json'; self.manual_limits=(-180.,180.)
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
        self.lo=tk.StringVar(value='0'); self.hi=tk.StringVar(value='95'); self.step=tk.StringVar(value='1'); self.target=tk.StringVar(value='95'); self.threshold=tk.StringVar(value='25.4'); self.link_half_width=tk.StringVar(value='0'); self.obstacle_half_width=tk.StringVar(value='0'); self.joint_relief_radius=tk.StringVar(value='0'); self.unassigned=tk.BooleanVar(value=True); self.seam=tk.BooleanVar(value=True); self.live=tk.BooleanVar(value=True); self.show_fail_samples=tk.BooleanVar(value=False)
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
        self.note(self.mech,'Ground pivots are squares; TAB mounting pivots are blue triangles; other moving joints are white circles. Purple link = rigid TAB carrier (exempt from TAB contact). 4-bar: TAB on BC. Watt I: TAB on EG, moving ternaries BCE/DCF; A and D fixed. Watt II / Stephenson III: TAB on EF; A, D, G fixed.')
        f=self.row(self.mech); self.button(f,'Pick all joints',self.start_setup,'Click joints in the listed order at the closed pose.').pack(side='left'); self.button(f,'Edit by coordinates',self.start_numeric,'Open the coordinate table for a new or existing mechanism.').pack(side='left',padx=4); self.button(f,'Scale mechanism…',self.scale_current_mechanism,'Uniformly scale all joints, including ground pivots, while preserving link ratios. Preview TAB path deviation.').pack(side='left',padx=4)
        f=self.row(self.mech); self.button(f,'Clear all points',self.clear_points,'Remove current linkage and cancel picking; saved candidates and geometry remain.').pack(side='left'); self.check(f,'Snap to aerobody',self.snap,lambda:None,'Optional mouse snap within 12 pixels of assigned TAB/BAB curves; numeric coordinates remain exact.').pack(side='left',padx=4)
        self.check(self.mech,'Drag joints (closed pose only)',self.edit,self.set_edit,'Enable editing; drag a joint marker, release to validate and update traces.').pack(anchor='w'); self.check(self.mech,'Show links and joints',self.show_links,self.refresh,'Toggle linkage independently from body geometry.').pack(anchor='w')
        f=self.row(self.mech); self.button(f,'Mechanism examples',self.examples,'Preview standard configurations and optionally load a scaled seed.').pack(side='left'); self.button(f,'Pick points, then connect',self.start_pool,'Place unlabeled points in any order, then connect them into a supported topology.').pack(side='left',padx=4)
        self.heading(self.mech,'2. Joint coordinates [mm]'); self.joint_table=ttk.Treeview(self.mech,columns=('joint','x','y','role'),show='headings',height=7,selectmode='browse')
        for k,n,w in [('joint','Joint',42),('x','X',75),('y','Y',75),('role','Closed-position role',180)]: self.joint_table.heading(k,text=n); self.joint_table.column(k,width=w,stretch=k=='role')
        self.joint_table.pack(fill='x'); self.joint_table.bind('<<TreeviewSelect>>',self.select_joint)
        f=self.row(self.mech); ttk.Label(f,text='Joint').pack(side='left'); self.joint_combo=ttk.Combobox(f,textvariable=self.selected_joint,values=JOINTS[self.mode.get()],width=4,state='readonly'); self.joint_combo.pack(side='left'); self.joint_combo.bind('<<ComboboxSelected>>',lambda _:self.fill_joint()); ttk.Label(f,text='Y').pack(side='left'); ttk.Entry(f,textvariable=self.x_entry,width=9).pack(side='left'); ttk.Label(f,text='Z').pack(side='left'); ttk.Entry(f,textvariable=self.y_entry,width=9).pack(side='left'); self.button(f,'Apply',self.apply_joint,'Change selected closed joint coordinate and recalculate link lengths.').pack(side='left',padx=3)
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
        for title,var in [('Target TAB °',self.target),('Global clearance mm',self.threshold)]: ttk.Label(f,text=title).pack(side='left'); ttk.Entry(f,textvariable=var,width=8).pack(side='left',padx=3)
        f=self.row(self.analysis)
        for title,var in [('Link half-width mm',self.link_half_width),('Obstacle half-width mm',self.obstacle_half_width)]: ttk.Label(f,text=title).pack(side='left'); ttk.Entry(f,textvariable=var,width=7).pack(side='left',padx=3)
        f=self.row(self.analysis)
        for title,var in [('Joint relief radius mm',self.joint_relief_radius)]: ttk.Label(f,text=title).pack(side='left'); ttk.Entry(f,textvariable=var,width=7).pack(side='left',padx=3)
        self.note(self.analysis,'Rigid ternary links are grouped as one body. TAB checks every non-carrier link regardless of plane. Other objects sharing any plane are checked; disjoint planes assume adequate out-of-plane separation. TAB, BAB, roll cage, chassis and other obstacle groups default to ALL. Link and obstacle half-widths buffer their respective curves; set them to half the physical member thickness where CAD lines represent centre-lines. Joint relief radius adds to the local inward TAB pin footprint, including recessed pins; real centreline crossings still fail. Ground-mounted links may ignore chassis/internal support projections. Clearance applies outside those zones. Closed TAB/BAB contours are filled as 2D obstacles; roll-cage and other structure curves remain members.')
        self.button(self.analysis,'Pair-specific clearances…',self.edit_pair_clearances,'Set absolute surface-to-surface clearances; pair overrides replace the global default.').pack(anchor='w',pady=3)
        self.button(self.analysis,'Apply range / settings',self.settings_changed,'Validate settings and refresh overlays. A new scan is required.').pack(anchor='w')
        self.button(self.analysis,'Configure collision planes',self.edit_planes,'Assign physical links and body groups to one or multiple depth planes. ALL means every plane.').pack(anchor='w',pady=3)
        self.heading(self.analysis,'3. Collision diagnostics'); ttk.Label(self.analysis,textvariable=self.pose_info,wraplength=445,justify='left').pack(anchor='w'); self.check(self.analysis,'Live check at current pose',self.live,self.refresh,'Show actual current TAB clearance and contacting components.').pack(anchor='w'); self.check(self.analysis,'Include unassigned geometry',self.unassigned,self.settings_changed,'Treat unassigned curves as stationary; duplicates may cause false hits.').pack(anchor='w'); self.check(self.analysis,'Permit TAB/BAB seam at exactly 0°',self.seam,self.settings_changed,'Allow the TAB body to touch BAB at the closed reference only. Moving linkage bars are still checked against BAB at 0° and throughout motion.').pack(anchor='w')
        self.note(self.analysis,'Scan and drive angles are TAB rotation relative to the closed pose. The solver follows the monotonic branch with the greatest reachable TAB travel for each direction. Separate AB angles are internal kinematic coordinates.')
        self.note(self.analysis,'Trace key: B orange, C green, E ochre, F magenta, G violet, TAB left purple, TAB right cyan; sweep blue.')
        f=self.row(self.analysis); self.button(f,'Mark as closed',self.mark_closed,'Reset to original pose and explicitly accept existing contact groups at exactly zero input only.').pack(side='left'); self.button(f,'Clear closed allowance',self.clear_closed,'Remove explicitly accepted closed contacts.').pack(side='left',padx=4)
        self.check(self.analysis,'Show failed TAB samples',self.show_fail_samples,self.refresh,'Optional small red crosses along the B trajectory; off by default to avoid clutter.').pack(anchor='w')
        self.note(self.analysis,'Red X = physical overlap; orange X = clearance violation without intersection. Checks include TAB vs stationary geometry, every moving link vs TAB and every stationary group, regardless of TAB/link planes, and distinct rigid-link pairs that share planes. Ground-reference segments are excluded; the TAB carrier is checked against everything except its attached TAB. Inward TAB pin contact is allowed locally, including recessed pin footprints; centreline crossings remain prohibited. Ground-mounted links can ignore chassis/internal structure projections. Hidden components are still checked.'); self.button(self.analysis,'RUN COLLISION SCAN',self.run_scan,'Scan from closed pose in both directions, stop at a singularity, report first violation and safe rotation.').pack(fill='x',pady=4)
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
        self.note(self.library,'Refinement rejects every trial that intersects, violates any clearance, or cannot complete the entire configured TAB rotation range in both directions. Set From=0 or To=0 for one-direction operation. The global default is 25.4 mm; an individual pair override replaces it and may be lower or higher. Zero still rejects physical intersections.')
        f=self.row(self.library); ttk.Label(f,text='Global default clearance [mm]').pack(side='left'); ttk.Entry(f,textvariable=self.threshold,width=8).pack(side='left',padx=4); self.button(f,'Specific pairs…',self.edit_pair_clearances,'Set an absolute surface-to-surface clearance for selected object pairs; overrides may be lower or higher than the global default.').pack(side='left')
        self.refine_info=tk.StringVar(value='Joint A'); ttk.Label(self.library,textvariable=self.refine_info,foreground='#8b009a',wraplength=445).pack(anchor='w'); self.heading(self.library,'Optimization guidance'); ttk.Label(self.library,textvariable=self.guidance,wraplength=445,justify='left').pack(anchor='w',pady=4)
        self.note(self.library,'Ranking is screening only: compare designs under identical scan settings; transmission angle is the acute angle at each circle-closure joint. A good numerical rank is not a validated hinge.')
    def load_initial(self):
        state_path=next((p for p in (self.statefile,self.folder/'TAB_Hinge_Groups_V19.json',self.folder/'TAB_Hinge_Groups_V18.json',self.folder/'TAB_Hinge_Groups_V17.json',self.folder/'TAB_Hinge_Groups_V16.json',self.folder/'TAB_Hinge_Groups_V15.json',self.folder/'TAB_Hinge_Groups_V14.json',self.folder/'TAB_Hinge_Groups_V13.json',self.folder/'TAB_Hinge_Groups_V12.json',self.folder/'TAB_Hinge_Groups_V11.json',self.folder/'TAB_Hinge_Groups_V10.json',self.folder/'TAB_Hinge_Groups_V9.json',self.folder/'TAB_Hinge_Groups_V8.json',self.folder/'TAB_Hinge_Groups_V7_1.json',self.folder/'TAB_Hinge_Groups_V7.json',self.folder/'TAB_Hinge_Groups.json') if p.exists()),self.statefile)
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
        design_path=self.designfile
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
        if tab not in (self.tab_ids['geo'],self.tab_ids['mech'],getattr(self,'req_id',None)): self.boundary_pending=None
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
        # Joint placement is free within applicable regions, never projected onto a curve.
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
                    collision_model='surface-clearance-pair-overrides-v31',drive_coordinate='TAB',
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
        self.note(w,'The global value is a default. A pair override replaces it and can be lower or higher. Zero still rejects physical intersections. Rules apply to full scans, live checks and optimization.')
        f=self.row(w); ttk.Label(f,text='Global default mm').pack(side='left')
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
                if not math.isfinite(minimum) or minimum<0:raise ValueError('Global default must be finite and nonnegative.')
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
        ttk.Label(w,text='Enter one plane (P1), multiple planes (P1, P2), or ALL. Custom names are supported. Disjoint planes assume enough physical depth separation except TAB vs non-carrier links, which are always checked.',wraplength=520,justify='left').pack(padx=12,pady=8)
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
        self._tab_pin_verdicts={}
        if m is not None and r[3]:
            # Cache the closed-side reference for repeated evaluations. The
            # actual skin is unchanged; the reference is not an obstacle.
            cached=getattr(self,'_tab_side_cache',None)
            refkey=(s.get('v19',{}).get('interior'),s.get('boundary'))
            if cached is None or cached[0] is not geo.get('TAB') or cached[1] is not geo.get('BAB') or cached[2]!=refkey:
                cached=(geo.get('TAB'),geo.get('BAB'),copy.deepcopy(refkey),tab_interior_reference(geo,s));self._tab_side_cache=cached
            interior=cached[3]
            ground_joints=ground_joint_keys(m.mode)
            tab_joints=set(carrier_edge(m.mode))
            # Every moving bar against each fixed group and the moving TAB.
            for name,(edge,shape) in links.items():
                ground_points=[r[3][k] for k in edge if k in ground_joints]
                for group,obstacle in fixed.items():
                    if ground_support_exempt(mode,name,group,s):continue
                    if not share_plane(planes,name,group):continue
                    # Ground hardpoints only belong to BAB, not arbitrary obstacles.
                    fixed_shape=self.trim_joint_zones(shape,ground_points,joint_radius) if group=='BAB' else shape
                    if not fixed_shape.is_empty:
                        pairs[f'{name} vs {group}']=(fixed_shape,obstacle)
                # Mandatory non-carrier checks, independent of plane. Only a
                # shared-pin contact from the interior side may be exempted.
                if name!='Link '+carrier_name(m.mode):
                    tab_link,reason=tab_link_contact_shape(name,shape,tab,r,m,s,geo['TAB'],interior)
                    self._tab_pin_verdicts[f'{name} vs TAB']=reason
                    if not tab_link.is_empty:pairs[f'{name} vs TAB']=(tab_link,tab)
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
              if pairs[name][0].intersects(pairs[name][1]) or value<=1e-7 or value+1e-9<required_clearance(name,s)]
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
                    exact=exact or values[name]<=PIN_CONTACT_TOL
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
        if r.get('direction_failed'):out.append('Initial opening direction is not upward in the selected deployment direction; the optimizer will reject this geometry.')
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
            base=self.mechanism; target=s['target']; snap_to_body=False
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
                b=r['best'];return (min(target,b['safe']),r.get('score19',0.),r['clearance_margin'] if r['clearance_margin'] is not None else -1.,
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
        snapshot=d.get('geometry_snapshot') or {}; same_geometry=(snapshot.get('closed_signature')==self.signature() or d['signature']==self.signature()); self.closed_groups=list(s.get('closed_groups',[])) if same_geometry else []; self.closed_signature=self.signature() if self.closed_groups else None; self.invalidate(); self.refresh(); self.active_design=d['name']; self.name.set(d['name']+' revision'); self.update_library(); self.status.set('Loaded '+d['name']+' — edit joints, then save as new candidate.'); self.tabs.select(self.tab_ids['mech']); self._candidate_load_ok=True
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

def validate_candidate_snapshot(viewer,m,d,p):
    """Check closed placement with the candidate's complete settings and geometry."""
    from types import SimpleNamespace
    saved=d.get('metrics',{}).get('settings',{})
    cfg=upgrade32(saved.get('v19'),base=viewer.c19)
    cfg=upgrade32(p.get('v19_requirements'),base=cfg)
    settings=dict(mode19=m.mode,v19=hinge_side_config(cfg,m),
                  planes=normalized_planes(m.mode,saved.get('planes')),
                  boundary=p.get('boundary') if p.get('restrict') else None,
                  exclusion=p.get('exclusion') if p.get('restrict_exclusion') else None)
    source=SimpleNamespace(curves={k:v for k,v in viewer.all_curves.items() if k not in p.get('deleted',[])},
                           assignment=p['assignments'],collision_cache=None)
    App.validate_region(viewer,m.p,settings)
    check19(m.p,m.mode,settings,App.collision_geometry(source))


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
        self.presets_file=self.folder/'TAB_Hinge_Geometry_Presets_V32.json'
        self.boundary_presets_file=self.folder/'TAB_Hinge_Boundary_Presets_V32.json'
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
        for p in (self.statefile,self.folder/'TAB_Hinge_Groups_V19.json',self.folder/'TAB_Hinge_Groups_V18.json',self.folder/'TAB_Hinge_Groups_V17.json',self.folder/'TAB_Hinge_Groups_V16.json',self.folder/'TAB_Hinge_Groups_V15.json',self.folder/'TAB_Hinge_Groups_V14.json',self.folder/'TAB_Hinge_Groups_V13.json',self.folder/'TAB_Hinge_Groups_V12.json',self.folder/'TAB_Hinge_Groups_V11.json',self.folder/'TAB_Hinge_Groups_V10.json',self.folder/'TAB_Hinge_Groups_V9.json'):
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
                validate_candidate_snapshot(self,m,d,p)
                self.apply_snapshot(p)
            except (ValueError,TypeError,KeyError) as e:return self.status.set('Candidate not loaded: '+str(e))
            # The tree may have been rebuilt by geometry_changed.
            self.table.selection_set(str(i))
        elif d.get('signature')!=self.signature():
            if not messagebox.askyesno('Legacy candidate','This older candidate has no geometry snapshot and the current geometry differs. Load only its mechanism?',parent=self.root):return
        super().load_design()
        # Save only after the outer loader has synchronized the motion range.
        if self._candidate_load_ok and not hasattr(self,'sync_motion'):self.save_state()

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


# V19: planar synthesis extensions. Internal drawing coordinates remain stable for V18 migration.
import copy, threading, queue
from matplotlib.ticker import FuncFormatter, MultipleLocator
from matplotlib.patches import Polygon as PlotPolygon
from shapely.geometry import box as geom_box

CV3 = {'inner':[229.603,487.845], 'outer':[393.327,478.308]}
DEFAULT19 = dict(offset=[0.,BAB_GROUND_CLEARANCE], signs=[1,1], station=0., calibrated=False,
    inner=CV3['inner'],outer=CV3['outer'], fraction=.5, side=1, access_hard=False,
    service=None, access_model='hinge-edge-90-v22', tab_depth=150.,bab_depth=150.,mount=False,interior=None,regions=[],
    grace=20.,ignore_cage_links=True,ignore_ground_supports=True,cage_envelope=None,spacing=0.,min_link=0.,max_link=0.,
    direction=1,target=95.,max_angle=100.,auto_side=True,canopy_limit=None,link_linear_mass_kg_m=None,weights=[25,20,15,10,10,10,15,5], locks={},
    budget=200, seed=42, tol=1., trials=20, ribs=[], elevation_margin=0., objective_model='v27')

from matplotlib.ticker import Locator, MaxNLocator
class VehicleLocator(Locator):
    def __init__(self, config, i):self.config=config;self.i=i
    def __call__(self):
        a,b=self.axis.get_view_interval();c=self.config();o=c['offset'][self.i];sgn=c['signs'][self.i]
        lo,hi=sorted((a*sgn+o,b*sgn+o));ticks=MaxNLocator(nbins=9).tick_values(lo,hi)
        return self.raise_if_exceeds(np.sort((ticks-o)*sgn))

def vehicle(p,c): return np.asarray(p)*np.asarray(c['signs'])+np.asarray(c['offset'])
def drawing(p,c): return (np.asarray(p)-np.asarray(c['offset']))*np.asarray(c['signs'])

def initial_opening_metrics(m,c,geo=None,delta_deg=.5):
    """Measure vertical TAB-centroid movement for both initial TAB-angle signs.

    Positive vehicle Z is upward. The returned sign is the TAB-angle direction
    that produces the larger positive initial vertical displacement.
    """
    closed=m.solve_tab(0.)
    if closed is None:return dict(initial_opening_sign=None,initial_opening_dz=None,initial_opening_upward=False,initial_opening_deltas={})
    tab=(geo or {}).get('TAB') if isinstance(geo,dict) else None
    if tab is not None and not tab.is_empty:
        centroid=np.asarray([tab.centroid.x,tab.centroid.y],float)
    else:
        a,b=carrier_edge(m.mode);centroid=(m.p[a]+m.p[b])/2.
    R0,T0=closed[1][0],closed[1][1]
    z0=float(vehicle(R0@centroid+T0,c)[1])
    deltas={}
    for sign in (-1,1):
        opened=m.solve_tab(sign*float(delta_deg))
        if opened is None:continue
        R,T=opened[1][0],opened[1][1]
        deltas[sign]=float(vehicle(R@centroid+T,c)[1]-z0)
    upward=[(dz,sign) for sign,dz in deltas.items() if dz>1e-6]
    if upward:
        dz,sign=max(upward)
        return dict(initial_opening_sign=int(sign),initial_opening_dz=float(dz),initial_opening_upward=True,initial_opening_deltas={str(k):float(v) for k,v in deltas.items()})
    return dict(initial_opening_sign=None,initial_opening_dz=max(deltas.values()) if deltas else None,initial_opening_upward=False,initial_opening_deltas={str(k):float(v) for k,v in deltas.items()})

def hinge_side_config(c,m):
    out=copy.deepcopy(c)
    if not out.get('auto_side',True) or m is None:return out
    vals=[vehicle(m.p[k],out)[0] for k in ground_joint_keys(m.mode)]
    y=float(np.mean(vals))
    if abs(y)<1e-7:return out
    side=1 if y>0 else -1
    if side!=out['side']:
        for key in ('inner','outer'):
            if out.get(key) is not None:out[key][0]*=-1
        if out.get('service'):
            a,b,z0,z1=out['service'];out['service']=[-b,-a,z0,z1]
        out['side']=side
    return out

def canopy_deck(geo,c):
    """Vehicle Z of the flat TAB shoulder, or explicit calibrated vehicle Z.
    Infer only from long, nearly horizontal segments on opposite sides of Y=0.
    Never infer from the top of a canopy or a short fillet.
    """
    if c.get('canopy_limit') is not None:return float(c['canopy_limit'])
    if 'TAB' not in geo:return None
    def lines(g):
        if g.geom_type=='Polygon':yield from lines(g.boundary)
        elif g.geom_type in ('LineString','LinearRing'):yield np.asarray(g.coords)
        elif hasattr(g,'geoms'):
            for q in g.geoms:yield from lines(q)
    segments=[]
    for pts in lines(geo['TAB']):
        vv=vehicle(pts,c)
        for a,b in zip(vv[:-1],vv[1:]):
            dy=abs(b[0]-a[0]); dz=abs(b[1]-a[1]); mid=(a+b)/2
            if dy>=50 and dz<=max(.5,.005*dy):segments.append((dy,float(mid[0]),float(mid[1])))
    pairs=[(min(a[0],b[0]),(a[2]+b[2])/2) for a in segments for b in segments if a[1]<0<b[1] and abs(a[2]-b[2])<=5]
    return float(max(pairs)[1]) if pairs else None

def below_deck(shape,geo,c):
    z=canopy_deck(geo,c)
    if z is None:return shape
    x0,y0,x1,y1=shape.bounds; cap=float(drawing([0,z],c)[1]); pad=max(x1-x0,y1-y0,1)+1
    if c['signs'][1]>0:return shape.intersection(geom_box(x0-pad,min(y0,cap)-pad,x1+pad,cap))
    return shape.intersection(geom_box(x0-pad,cap,x1+pad,max(y1,cap)+pad))

def role_regions(geo,s):
    c=s.get('v19',{}); interior=Polygon(c['interior']) if c.get('interior') else None
    if not c.get('mount'): return {}
    if interior is None or not interior.is_valid or interior.area<=EPS: raise ValueError('Draw or generate a valid interior before enforcing TAB attachment region.')
    if 'TAB' not in geo:raise ValueError('Assign TAB curves before generating the TAB attachment region.')
    shape=geo['TAB'].boundary if geo['TAB'].geom_type in ('Polygon','MultiPolygon') else geo['TAB']
    z=canopy_deck(geo,c)
    if z is None:
        band=shape.buffer(c['tab_depth']).intersection(interior)
    else:
        # A flat mounting deck replaces the canopy rise, not the physical TAB collision geometry.
        x0,_,x1,_=shape.bounds; cap=float(drawing([0,z],c)[1]); depth=float(c['tab_depth'])
        y0,y1=sorted((cap,cap-depth*c['signs'][1]))
        band=interior.intersection(geom_box(x0,y0,x1,y1))
    if band.is_empty:raise ValueError('TAB attachment region is empty. Check the canopy deck height and attachment depth.')
    return {'TAB':band}

def cage_shape(geo,c):
    if c.get('cage_envelope'): return Polygon(c['cage_envelope'])
    a=geo.get('Roll cage')
    if a is None:return None
    # Conservative hull, explicitly identified in the UI.
    h=a.convex_hull
    return h if h.geom_type=='Polygon' and h.area>EPS else None

def joint_planes(mode,k,s):
    names=set()
    for n,edges in physical_link_segments(mode).items():
        if any(k in e for e in edges): names.update(plane_names(s.get('planes',{}).get('Link '+n,'ALL')).split(', '))
    return names or {'ALL'}

def check19(points,mode,s,geo,partial=False):
    c=s.get('v19',{}); bands=role_regions(geo,s); ground=ground_joint_keys(mode); carrier=set(carrier_edge(mode)); deck=canopy_deck(geo,c) if 'TAB' in geo else None
    for k,v in points.items():
        role='BAB' if k in ground else 'TAB' if k in carrier else 'Internal'
        p=Point(v)
        if deck is not None and vehicle(v,c)[1]>deck+1e-6:raise ValueError(f'{k}: above canopy mounting deck (Z={deck:.2f} mm)')
        if role in bands and not bands[role].covers(p):raise ValueError(f'{k}: outside {role} mounting region')
        if bands and not Polygon(c['interior']).buffer(1e-7).covers(p):raise ValueError(f'{k}: outside interior design space')
        for reg in c.get('regions',[]):
            if reg.get('when','Closed')!='Closed' or reg['role'] not in ('All joints',role):continue
            planes=joint_planes(mode,k,s)
            if reg['plane']!='ALL' and 'ALL' not in planes and reg['plane'] not in planes:continue
            inside=Polygon(reg['points']).covers(p)
            if inside==reg['exclude']:raise ValueError(f'{k}: violates region {reg["name"]}')
    # The closed-position physical links must also stay inside the outer envelope.
    # During opening they can move outside; normal collision rules still apply.
    if bands:
        outer=below_deck(Polygon(c['interior']),geo,c).buffer(1e-7)
        for name,edges in physical_link_segments(mode).items():
            for a,b in edges:
                if a in points and b in points and not outer.covers(LineString([points[a],points[b]])):
                    raise ValueError(f'{name}: closed link segment {a}{b} leaves interior')
    for i,(k,p) in enumerate(points.items()):
        for l,q in list(points.items())[i+1:]:
            if np.linalg.norm(np.asarray(p)-q)<c.get('spacing',0.):raise ValueError(f'{k}/{l}: minimum joint spacing')
    for a,b in topology_edges(mode):
        if a not in points or b not in points:continue
        if a in ground and b in ground:continue
        d=np.linalg.norm(np.asarray(points[a])-points[b])
        if d<c.get('min_link',0.) or (c.get('max_link',0.) and d>c['max_link']):raise ValueError(f'{a}{b}: link length limit')

def hinge_edge_point(tab,c):
    """Select the closed TAB's outboard seam endpoint on the active hinge side."""
    def coords(g):
        if g.geom_type=='Polygon':return list(g.exterior.coords)
        if hasattr(g,'geoms'):return [p for h in g.geoms for p in coords(h)]
        return list(g.coords)
    pts=np.asarray(coords(tab),float)
    vv=vehicle(pts,c); outward=c['side']*vv[:,0]
    candidates=np.flatnonzero(outward>=outward.max()-1e-6)
    return pts[candidates[np.argmin(vv[candidates,1])]]

def edge_access(closed_tab,pose,c):
    if c.get('inner') is None or c.get('outer') is None:return None
    a=np.asarray(c['inner']);b=np.asarray(c['outer']);mid=a+(b-a)*c['fraction']
    R,T,*_=pose;edge=vehicle(R@hinge_edge_point(closed_tab,c)+T,c)
    margin=float(c['side']*(mid[0]-edge[0]))
    return dict(access=margin,access_shortfall=max(0.,-margin),edge_y=float(edge[0]),edge_z=float(edge[1]),edge_dz=float(edge[1]-mid[1]))

def access_metrics(tab,bab,c):
    # Local service gap remains a separate geometric measurement.
    if not c.get('calibrated') or c.get('inner') is None or c.get('outer') is None:return None,None
    a=np.asarray(c['inner']);b=np.asarray(c['outer'])
    win=c.get('service') or [min(a[0],b[0])-150,max(a[0],b[0])+150,min(a[1],b[1])-100,max(a[1],b[1])+100]
    p=drawing([win[0],win[2]],c);q=drawing([win[1],win[3]],c)
    area=geom_box(min(p[0],q[0]),min(p[1],q[1]),max(p[0],q[0]),max(p[1],q[1]))
    t=tab.intersection(area);b=bab.intersection(area) if bab is not None else None
    gap=float(t.distance(b)) if not t.is_empty and b is not None and not b.is_empty else None
    return None,gap

def upgrade27(c):
    """V27 settings upgrader retained for V31 migration compatibility."""
    w=list(c.get('weights',DEFAULT19['weights']))[:8]
    w += [0.]*(8-len(w))
    if c.get('objective_model')!='v27':w[7]=5.
    c.update(weights=w,objective_model='v27')
    c.setdefault('ribs',[]);c.setdefault('elevation_margin',0.);c.setdefault('ignore_ground_supports',True)
    return c

def upgrade32(c, base=None):
    """Complete legacy/partial V32 settings without losing current project orientation.

    Candidate snapshots from older releases can contain a partial ``v19`` settings
    dictionary. Merge it over the current project settings (or DEFAULT19 at
    startup) so required fields such as ``signs`` always exist. Explicit valid
    candidate values still take precedence; missing or malformed signs inherit
    the current project's coordinate orientation.
    """
    fallback=copy.deepcopy(DEFAULT19)
    if isinstance(base,dict):
        fallback.update(copy.deepcopy(base))
    merged=copy.deepcopy(fallback)
    if isinstance(c,dict):
        merged.update(copy.deepcopy(c))
    c=merged

    def valid_pair(value, allowed=None):
        if not isinstance(value,(list,tuple)) or len(value)!=2:return False
        try:
            vals=[float(x) for x in value]
            return all(math.isfinite(x) for x in vals) and (allowed is None or all(x in allowed for x in vals))
        except (TypeError,ValueError):
            return False

    if not valid_pair(c.get('signs'),(-1.,1.)):
        saved=fallback.get('signs',DEFAULT19['signs'])
        c['signs']=copy.deepcopy(saved if valid_pair(saved,(-1.,1.)) else DEFAULT19['signs'])
    if not valid_pair(c.get('offset')):
        saved=fallback.get('offset',DEFAULT19['offset'])
        c['offset']=copy.deepcopy(saved if valid_pair(saved) else DEFAULT19['offset'])
    for key in ('inner','outer'):
        value=c.get(key)
        if value is not None and not valid_pair(value):
            c[key]=copy.deepcopy(fallback.get(key))

    w=list(c.get('weights',DEFAULT19['weights']))[:8]
    w += [0.]*(8-len(w))
    old_default=[25,20,15,10,10,10,5,5]
    if w==old_default:w[6]=15.
    if c.get('objective_model') not in ('v27','v32'):w[7]=5.
    c.update(weights=w,objective_model='v32')
    c.setdefault('ribs',[]);c.setdefault('elevation_margin',0.);c.setdefault('ignore_ground_supports',True)
    c.setdefault('link_linear_mass_kg_m',None)
    return c

def elevation_metrics(tab,bab,c):
    """Lowest actual TAB point versus highest BAB point on active side, vehicle mm.
    Relative heights do not require an absolute origin calibration.
    """
    if tab is None or bab is None or tab.is_empty or bab.is_empty:return {}
    x0,y0,x1,y1=bab.bounds
    center=float(drawing([0,0],c)[0]);span=max(x1-x0,y1-y0,1.)+1.
    if c['side']*c['signs'][0]>0:half=geom_box(center,y0-span,max(center,x1)+span,y1+span)
    else:half=geom_box(min(center,x0)-span,y0-span,center,y1+span)
    rim=bab.intersection(half)
    if rim.is_empty:return {}
    to_z=lambda g: sorted([float(vehicle([0,g.bounds[1]],c)[1]),float(vehicle([0,g.bounds[3]],c)[1])])
    low=to_z(tab)[0];top=to_z(rim)[1];target=top+float(c.get('elevation_margin',0.))
    return dict(tab_low_z=low,bab_rim_z=top,elevation_margin=low-target,elevation_shortfall=max(0.,target-low),elevation_angle=90.)

def rib_shapes(c):
    for i,rib in enumerate(c.get('ribs',[])):
        if not rib.get('enabled',True):continue
        pts=np.asarray(rib['points'],float)
        if pts.ndim!=2 or pts.shape[1]!=2 or len(pts)<3 or not np.isfinite(pts).all():raise ValueError('Invalid rib vertices.')
        poly=Polygon(pts)
        if not poly.is_valid or poly.area<=EPS:raise ValueError('Invalid rib polygon: '+str(rib.get('name',i+1)))
        yield f'Rib {i+1}: {rib.get("name","Mounting bridge")}',poly

def profile_polygon(pts,base,c):
    vv=vehicle(np.asarray(pts,float),c)
    if len(vv)<2 or not np.isfinite(vv).all() or not math.isfinite(base):raise ValueError('Pick at least two finite profile points.')
    dy=np.diff(vv[:,0])
    if not (np.all(dy>1e-7) or np.all(dy<-1e-7)):raise ValueError('Profile must progress in one lateral direction. Use polygon mode for overhangs.')
    if np.any(vv[:,1]<=base):raise ValueError('Base Z must be below every profile point.')
    return np.vstack([np.asarray(pts,float),drawing([[vv[-1,0],base],[vv[0,0],base]],c)]).tolist()

class BudgetReached(Exception): pass

class Engine19:
    """Headless evaluator: no Tk objects, immutable geometry/settings per run."""
    trim_joint_zones=staticmethod(App.trim_joint_zones)
    moving_link_geometries=App.moving_link_geometries
    branches=App.branches
    def __init__(self,geo):self.geo=geo;self.mechanism=None
    def collision_geometry(self):return self.geo
    def validate_region(self,p,s):
        App.validate_region(self,p,s);check19(p,s['mode19'],s,self.geo)
    def collision_pairs(self,r,theta,s,m):
        pairs=App.collision_pairs(self,r,theta,s,m)
        c=s.get('v19',{})
        for k in list(pairs):
            if 'Roll cage' in k and k!='TAB vs Roll cage' and c.get('ignore_cage_links',True):pairs.pop(k)
        if 'TAB vs Roll cage' in pairs:
            tab,raw=pairs['TAB vs Roll cage']; cage=cage_shape(self.geo,c)
            if cage is not None:
                eff=cage.buffer(-c.get('grace',20.))
                if eff.is_empty: pairs['TAB vs Roll cage']=(tab,cage) # fail conservatively for undersized envelope
                else:pairs['TAB vs Roll cage']=(tab,eff)
        if m is not None:
            if c.get('spacing',0)>0:
                j=r[3]
                for i,k in enumerate(j):
                    for l in list(j)[i+1:]:pairs[f'Joint {k} vs Joint {l}']=(Point(j[k]),Point(j[l]))
            for reg in c.get('regions',[]):
                if reg.get('when')!='Motion' or not reg['exclude']:continue
                shape=Polygon(reg['points']); planes=s.get('planes',{}); rp=reg['plane']
                for name,(keys,g) in self.moving_link_geometries(r,m,s).items():
                    if reg['role'] in ('Links','All moving') and (rp=='ALL' or share_plane({**planes,'region':rp},name,'region')):pairs[f'{name} vs Region {reg["name"]}']=(g,shape)
                if reg['role'] in ('TAB body','All moving') and (rp=='ALL' or share_plane({**planes,'region':rp},'TAB','region')):
                    pairs[f'TAB vs Region {reg["name"]}']=(self.tab_shape(r),shape)
        pairs.update(self.rib_pairs(r,s))
        return pairs
    def rib_pairs(self,r,s):
        ribs=list(rib_shapes(s.get('v19',{})))
        if not ribs:return {}
        tab=self.tab_shape(r);ow=float(s.get('obstacle_half_width',0.))
        if ow>0:tab=tab.buffer(ow,resolution=16)
        return {f'TAB vs {name}':(tab,shape) for name,shape in ribs}
    def tab_shape(self,r):
        R,T,*_=r;return affine_transform(self.geo['TAB'],[R[0,0],R[0,1],R[1,0],R[1,1],T[0],T[1]])
    collision_measure=App.collision_measure
    def evaluate(self,m,s):
        s=dict(s,mode19=m.mode);c=hinge_side_config(s.get('v19',DEFAULT19),m)
        opening=initial_opening_metrics(m,c,self.geo)
        if s.get('auto_upward_direction') and opening['initial_opening_upward']:
            sign=opening['initial_opening_sign'];target=float(s.get('target',c.get('target',95.)))
            s['lo'],s['hi']=min(0.,sign*target),max(0.,sign*target);c['direction']=sign
        s['v19']=c;r=App.evaluate(self,m,s)
        selected_sign=1 if s.get('hi',0)>0 else -1 if s.get('lo',0)<0 else c.get('direction',1)
        r['direction_failed']=not opening['initial_opening_upward'] or (not s.get('auto_upward_direction') and selected_sign!=opening['initial_opening_sign'])
        b=r['best']; end=m.solve_tab(b['safe_input']); tab=self.tab_shape(end[1]) if end else self.geo['TAB']
        _,gap=access_metrics(tab,self.geo.get('BAB'),c)
        # Compare all candidates at the same 90-degree service pose, not an arbitrary safe endpoint.
        service_angle=90.; direction=1 if s['hi']>0 else -1
        service_pose=m.solve_tab(direction*service_angle) if b['safe']+1e-7>=service_angle else None
        access=edge_access(self.geo['TAB'],service_pose[1],c) if service_pose and c.get('calibrated') else None
        margin=access['access'] if access else None
        samples=self.branches(m,s); poses=[(a,p) for branch in samples for a,p in branch]; shapes=[self.tab_shape(p) for a,p in poses]
        hull=unary_union(shapes).convex_hull if shapes else tab.convex_hull
        swept=float(hull.area); original=self.geo.get('BAB'); outer=unary_union([hull,original]).bounds if original is not None else hull.bounds
        cage=cage_shape(self.geo,c); intrusion=0.
        if cage is not None:
            # Approximate maximum depth via bisection of nested inward envelopes.
            union=unary_union(shapes); lo=0.;hi=max(cage.bounds[2]-cage.bounds[0],cage.bounds[3]-cage.bounds[1]);
            if union.intersects(cage):
                for _ in range(12):
                    mid=(lo+hi)/2;shrunk=cage.buffer(-mid)
                    if not shrunk.is_empty and union.intersects(shrunk):lo=mid
                    else:hi=mid
                intrusion=lo
        seam={}; sign=1 if s['hi']>0 else -1
        for angle in (1,5,10):
            pose=m.solve_tab(sign*angle)
            if pose and original is not None:seam[str(angle)]=float(self.tab_shape(pose[1]).distance(original))
        ds=[float(np.linalg.norm(m.p[a]-m.p[b])) for a,b in topology_edges(m.mode) if not (a in ground_joint_keys(m.mode) and b in ground_joint_keys(m.mode))]
        spacing=min(float(np.linalg.norm(m.p[a]-m.p[b])) for i,a in enumerate(m.p) for b in list(m.p)[i+1:])
        r['v19_metrics']=dict(access=margin,gap=gap,sweep=swept,width=float(outer[2]-outer[0]),height=float(outer[3]-outer[1]),intrusion=float(intrusion),spacing=spacing,min_link=min(ds),max_link=max(ds),length=sum(ds),seam=seam)
        r['v19_metrics'].update(opening)
        linear_mass=c.get('link_linear_mass_kg_m')
        r['v19_metrics']['estimated_link_mass_kg']=None if linear_mass is None else float(r['v19_metrics']['length'])/1000.*float(linear_mass)
        r['v19_metrics'].update(access or dict(access_shortfall=None,edge_y=None,edge_z=None,edge_dz=None));r['v19_metrics']['access_angle']=90.
        if c.get('access_hard') and (margin is None or margin<0):r['full_range_feasible']=False;r['access_failed']=True
        if b['safe']+1e-7<c.get('target',s['target']):r['target_failed']=True;r['full_range_feasible']=False
        r['v19_metrics'].update(elevation_metrics(self.tab_shape(service_pose[1]),original,c) if service_pose else {})
        for key in ('tab_low_z','bab_rim_z','elevation_margin','elevation_shortfall'):r['v19_metrics'].setdefault(key,None)
        rib_clear=[d for k,d in r['pair_minima'].items() if k.startswith('TAB vs Rib ')]
        r['v19_metrics']['rib_clearance']=min(rib_clear,default=None)
        r['full_range_feasible']=full_range_feasible(r)
        r['score19']=score19(r,c)
        return r

def score19(r,c):
    v=r['v19_metrics']; b=r['best']; sat=lambda x,scale:float(np.clip(x/scale,0,1));
    a=v['access']; gap=v['gap']; clear=r.get('clearance_margin'); q=b['quality']; seam=v['seam'];
    vals=[0 if a is None else 1/(1+max(0.,-a)/150.),0 if gap is None else sat(gap,200),sat((clear or 0),30),sat(q or 0,90),sat(min(seam.values(),default=0),20),1/(1+v['sweep']/200000),1/(1+v['length']/500),0 if v.get('elevation_shortfall') is None else 1/(1+v['elevation_shortfall']/150.)]
    weights=np.asarray(upgrade32(copy.deepcopy(c))['weights'],float)
    return float(100*np.dot(weights,vals)/max(1,weights.sum()))

# Preserve the legacy evaluator's public feasibility helper, adding explicit V19 failures.
_legacy_feasible=full_range_feasible
def full_range_feasible(r):return _legacy_feasible(r) and not r.get('access_failed',False) and not r.get('target_failed',False) and not r.get('direction_failed',False)

class ViewerV19(ViewerV18):
    def __init__(self,root,folder=None):
        self.c19=copy.deepcopy(DEFAULT19); self._v19ready=False; self._measure=None;self.measurements=[];self._region_draw=None;self._playing=False;self._playjob=None;self._opt=None;self._results=[]
        base=Path(folder or Path(__file__).resolve().parent); self.config19=base/'TAB_Hinge_V32_Settings.json'
        config_source=self.config19
        if config_source.exists():
            try:self.c19.update(upgrade32(json.loads(config_source.read_text()),base=self.c19))
            except (ValueError,OSError):pass
        super().__init__(root,folder)
        self.root.title('Blue Sky Solar | TAB hinge synthesis V32.3');self.statefile=self.folder/'TAB_Hinge_Groups_V32.json';self.designfile=self.folder/'TAB_Hinge_Designs_V32.json';self.export_file=self.folder/'TAB_Hinge_Design_Comparison_V32.csv'
        # V18 load paths remain supported; V19 files are preferred by patched base loader.
        self.ax.set_xlabel('Vehicle Y [mm]');self.ax.set_ylabel('Vehicle Z [mm]'); self.ax.xaxis.set_major_formatter(FuncFormatter(lambda x,pos:f'{vehicle([x,0],self.c19)[0]:g}'));self.ax.yaxis.set_major_formatter(FuncFormatter(lambda y,pos:f'{vehicle([0,y],self.c19)[1]:g}'))
        self._v19ready=True;self.region_art=[];self.measure_art=[];self.access_art=[];self.show19=tk.BooleanVar(value=True);self.play_speed=tk.StringVar(value='30');self.play_loop=tk.BooleanVar(value=False);self.play_safe=tk.BooleanVar(value=True)
        f=self.row(self.global_plot_panel)
        self.play_button=self.button(f,'Play',self.toggle_play,'Play active mechanism; pause with Space.');self.play_button.pack(side='left')
        for label,cmd in [('Stop',self.stop_play),('−1°',lambda:self.step_pose(-1)),('+1°',lambda:self.step_pose(1)),('Open',self.open_pose),('Measure',self.start_measure),('Clear measures',self.clear_measure),('Undo measure',self.undo_measure),('Fit',self.fit)]:self.button(f,label,cmd,label).pack(side='left',padx=1)
        self.wrap_control_row(f);f=self.row(self.global_plot_panel);ttk.Label(f,text='Speed °/s').pack(side='left');ttk.Entry(f,textvariable=self.play_speed,width=5).pack(side='left');self.check(f,'Loop',self.play_loop,lambda:None,'Open and close repeatedly').pack(side='left');self.check(f,'Safe only',self.play_safe,lambda:None,'Use last validated safe range').pack(side='left');self.check(f,'V19 overlays',self.show19,self.refresh,'Show service and mounting regions').pack(side='left');self.wrap_control_row(f)
        outer=ttk.Frame(self.tabs);self.tabs.add(outer,text='Requirements');self.req=self.make_scroll_tab(outer);self.build19()
        outer=ttk.Frame(self.tabs);self.tabs.add(outer,text='Optimizer');self.opt_tab=self.make_scroll_tab(outer);self.build_optimizer()
        self.button(self.library,'Expanded comparison / export',self.comparison,'Open full-width candidate comparison').pack(fill='x',pady=4)
        self.button(self.analysis,'Current results / tolerance study',self.results_window,'Inspect active mechanism metrics').pack(fill='x',pady=4)
        for key,fn in [('space',self.toggle_play),('Home',self.reset),('End',self.open_pose),('m',self.start_measure),('f',self.fit),('l',self.toggle_labels),('Left',lambda:self.step_pose(-1)),('Right',lambda:self.step_pose(1))]:
            root.bind('<'+key+'>',lambda e,fn=fn:None if isinstance(e.widget,(tk.Entry,ttk.Entry,tk.Text,ttk.Combobox,ttk.Scale)) else fn(),add='+')
        self.apply_axes();self.update_joint_table();self.refresh();self.update_library();self.refresh_files()
        if not self.statefile.exists() and not (self.folder/'TAB_Hinge_Groups_V18.json').exists():
            self.set_drive_limits(min(0,self.c19['direction']*self.c19['max_angle']),max(0,self.c19['direction']*self.c19['max_angle']))
    def save_state(self):
        super().save_state()
        if self._v19ready:self.write_json(self.config19,self.c19)
    def apply_axes(self):
        for axis,sign in [(self.ax.xaxis,self.c19['signs'][0]),(self.ax.yaxis,self.c19['signs'][1])]:
            if axis.get_inverted()!=(sign<0):axis.set_inverted(sign<0)
        from matplotlib.ticker import FixedLocator, MaxNLocator
        from matplotlib.lines import Line2D
        for a,idx,limits in [(self.ax.xaxis,0,self.ax.get_xlim()),(self.ax.yaxis,1,self.ax.get_ylim())]:
            if not isinstance(a.get_major_locator(),VehicleLocator):a.set_major_locator(VehicleLocator(lambda i=idx:self.c19,i=idx))
        datum=drawing([0,0],self.c19)
        if not hasattr(self,'ground_datum'):
            # The base viewer created its local zero guides before loading geometry. Hide them.
            for line in self.ax.lines[:2]:line.set_visible(False)
            self.ground_datum=self.ax.axhline(datum[1],color='#777777',ls='--',lw=.9,zorder=0)
            self.centre_datum=self.ax.axvline(datum[0],color='#999999',lw=.8,zorder=0)
        self.ground_datum.set_ydata([datum[1],datum[1]]);self.centre_datum.set_xdata([datum[0],datum[0]])
    def fit(self):
        super().fit()
        if self._v19ready:
            g=float(drawing([0,0],self.c19)[1]);a,b=sorted(self.ax.get_ylim());self.ax.set_ylim(min(a,g-.03*self.span),max(b,g+.03*self.span));self.apply_axes();self.canvas.draw_idle()
    def settings(self):
        s=super().settings();s.update(v19=hinge_side_config(self.c19,self.mechanism),mode19=self.mechanism.mode if self.mechanism else self.mode.get());return s
    def validate_region(self,points,settings=None):
        super().validate_region(points,settings)
        if not self._v19ready:return
        s=settings if settings is not None else self.settings();mode=s.get('mode19',self.mode.get()) if settings is not None else self.mode.get();
        if settings is None:s=dict(s,mode19=mode,planes=self.active_planes(mode))
        check19(points,mode,s,self.collision_geometry())
    def collision_pairs(self,r,theta,s,m):
        if not self._v19ready:return super().collision_pairs(r,theta,s,m)
        e=Engine19(self.collision_geometry());e.mechanism=self.mechanism
        if m is None: e.mode=self.mode
        return e.collision_pairs(r,theta,s,m)
    def evaluate(self,m,s):return Engine19(self.collision_geometry()).evaluate(m,s)
    def build19(self):
        self.setup_pages=ttk.Notebook(self.req);self.setup_pages.pack(fill='x',pady=4)
        def page(name):
            frame=ttk.Frame(self.setup_pages,padding=6);self.setup_pages.add(frame,text=name);return frame
        p=page('Coordinates');self.heading(p,'Vehicle coordinates (ISO 8855 Y–Z)');self.note(p,f'Imported drawing ×{SCALE:g}; nominal BAB floor +{BAB_GROUND_CLEARANCE:g} mm. Verify the scale and ground origin against CATIA before confirming calibration. Suspension coordinates and physical clearance settings are NOT scaled.')
        self.fields19={}
        def field(label,key,value):
            f=self.row(p);ttk.Label(f,text=label,width=25).pack(side='left');v=tk.StringVar(value=str(value));ttk.Entry(f,textvariable=v,width=14).pack(side='left');self.fields19[key]=v
        c=self.c19
        for label,key,value in [('Origin vehicle Y','oy',c['offset'][0]),('Origin vehicle Z','oz',c['offset'][1]),('X station','station',c['station']),('Y sign (+1 / −1)','sy',c['signs'][0]),('Z sign (+1 / −1)','sz',c['signs'][1])]:field(label,key,value)
        self.calibrated=tk.BooleanVar(value=c['calibrated']);self.check(p,'Origin calibrated / verified',self.calibrated,lambda:None,'Confirm against CATIA').pack(anchor='w')
        p=page('Suspension');self.heading(p,'Suspension / service access');self.note(p,'At 90° opening, aim to move the hinge-side TAB seam edge toward the vehicle centreline, to the UCA midpoint or farther inboard. This is an objective, not a hard constraint unless enabled below. Enter vehicle Y/Z points; automatic mode mirrors to the hinge side.');self.auto_side=tk.BooleanVar(value=c.get('auto_side',True));self.check(p,'Follow hinge side automatically',self.auto_side,lambda:None,'Mirror the entered reference to the side of fixed pivots.').pack(anchor='w');self.uca_side_text=tk.StringVar(value='');ttk.Label(p,textvariable=self.uca_side_text,wraplength=420).pack(anchor='w');a=c.get('inner') or ['',''];b=c.get('outer') or ['','']
        for label,key,value in [('Inboard Y','iy',a[0]),('Inboard Z','iz',a[1]),('Outboard Y','oy2',b[0]),('Outboard Z','oz2',b[1]),('Boundary fraction 0–1','fraction',c['fraction']),('Reference side (+1 / −1)','side',c['side'])]:field(label,key,value)
        self.hard_access=tk.BooleanVar(value=c['access_hard']);self.check(p,'Require TAB edge inboard at 90°',self.hard_access,lambda:None,'Require hinge-side TAB seam edge to reach the UCA midpoint or farther inboard at 90 degrees').pack(anchor='w')
        f=self.row(p)
        for label,cmd in [('CV3 left',lambda:self.clevis_defaults(1)),('CV3 right',lambda:self.clevis_defaults(-1)),('Clear clevises',self.clear_clevis),('Service window',self.service_window)]:self.button(f,label,cmd,label).pack(side='left')
        p=page('Mounting');self.heading(p,'Mounting requirements');self.note(p,'Define the closed car interior once. All joints and closed link centre-lines must stay inside it; only TAB carrier joints must also lie within the TAB attachment band. No BAB band or surface snapping. A scan checks complete closed link centre-lines; intermediate joint repairs are allowed.')
        for label,key in [('TAB attachment depth [mm]','tab_depth'),('Roll cage grace mm','grace'),('Minimum joint spacing mm','spacing'),('Minimum link length mm','min_link'),('Maximum link length (0 off)','max_link')]:field(label,key,c[key])
        field('Uniform link mass [kg/m] (optional)','link_linear_mass_kg_m','' if c.get('link_linear_mass_kg_m') is None else c['link_linear_mass_kg_m'])
        field('Canopy deck Z (blank = auto)','canopy_limit','' if c.get('canopy_limit') is None else c['canopy_limit'])
        self.note(p,'Canopy exclusion: the flat shoulder height limits every closed joint. TAB mounting band is the flat strip below that height. Auto detects paired long horizontal shoulders; enter a vehicle Z height to override.')
        self.deck_text=tk.StringVar(value='');ttk.Label(p,textvariable=self.deck_text,wraplength=420).pack(anchor='w')
        for key in ('target','max_angle','direction','bab_depth'):self.fields19[key]=tk.StringVar(value=str(c[key]))
        self.mount19=tk.BooleanVar(value=c['mount']);self.ignore19=tk.BooleanVar(value=c['ignore_cage_links']);self.check(p,'Enforce interior + TAB attachment region',self.mount19,lambda:None,'Requires a valid interior; only TAB carrier pivots use the inward band').pack(anchor='w');self.check(p,'Ignore link–roll cage collisions',self.ignore19,lambda:None,'TAB remains checked').pack(anchor='w')
        self.ignore_ground19=tk.BooleanVar(value=c.get('ignore_ground_supports',True));self.check(p,'Ignore ground-mounted links vs chassis / internal structure',self.ignore_ground19,lambda:None,'Mounting support projection only; TAB, BAB, link pairs and ribs remain checked as applicable').pack(anchor='w')
        f=self.row(p)
        for label,cmd in [('Auto interior',self.auto_interior),('Draw interior',lambda:self.draw19('interior')),('Clear interior',lambda:self.clear19('interior'))]:self.button(f,label,cmd,label).pack(side='left')
        f=self.row(p);self.button(f,'Draw cage envelope',lambda:self.draw19('cage_envelope'),'Override conservative hull').pack(side='left');self.button(f,'Clear cage override',lambda:self.clear19('cage_envelope'),'Use conservative hull').pack(side='left')
        self.note(p,'Roll cage uses conservative convex hull unless a polygon is drawn. Grace shrinks the envelope; open/degenerate linework retains strict checking. Plane exclusions below are independent.')
        p=page('Planes');self.heading(p,'Plane-specific regions');self.note(p,'Specify which projected planes contain obstacles or prohibited mounting areas.');self.button(p,'Configure collision planes',self.edit_planes,'Assign links and bodies to planes').pack(anchor='w');self.region_list=tk.Listbox(p,height=5,exportselection=False);self.region_list.pack(fill='x');f=self.row(p);self.button(f,'Add region',self.new_region,'Draw named planar rule').pack(side='left');self.button(f,'Delete selected',self.delete_region,'Remove selected rule').pack(side='left');self.button(f,'Auto cage exclusion',self.auto_cage_region,'Create cage exclusion in a selected plane').pack(side='left');self.update_regions()
        p=page('Ribs / lift');self.heading(p,'Open TAB elevation')
        self.note(p,'At 90° compare the lowest TAB point with the highest BAB rim on the hinge side. The soft objective stops rewarding height after the target is reached. UCA inboard access is the higher-priority default.')
        field('Extra height above BAB [mm]','elevation_margin',c.get('elevation_margin',0.))
        self.lift_preview=tk.StringVar(value='Move TAB to inspect elevation.');ttk.Label(p,textvariable=self.lift_preview,wraplength=420).pack(anchor='w',pady=4)
        self.heading(p,'Mounting ribs / stiffeners');self.note(p,'Draw the actual occupied bridge section from aerobody to chassis. A filled polygon is a fixed TAB-only obstacle, checked at every pose including closed. Links and pivots ignore it. For a curved top, click successive vertices; use a top profile with a base Z or draw the entire outline.')
        self.rib_list=tk.Listbox(p,height=4,exportselection=False);self.rib_list.pack(fill='x')
        f=self.row(p);self.button(f,'Draw rib polygon',lambda:self.start_rib(False),'Click outline vertices; right-click finishes').pack(side='left');self.button(f,'Draw top profile',lambda:self.start_rib(True),'Click the top edge in one lateral direction; close to a chosen base Z').pack(side='left')
        f=self.row(p);self.button(f,'Toggle selected',self.toggle_rib,'Enable or disable collision check for selected rib').pack(side='left');self.button(f,'Delete selected',self.delete_rib,'Delete selected rib').pack(side='left');self.button(f,'Clear ribs',self.clear_ribs,'Remove all saved and draft ribs').pack(side='left');self.wrap_control_row(f)
        self.show_ribs=tk.BooleanVar(value=True);self.check(p,'Show rib envelopes',self.show_ribs,self.refresh,'Visibility only; active ribs are still checked').pack(anchor='w')
        f=self.row(p);self.finish_rib_btn=self.button(f,'Finish rib',self.finish_rib,'Commit drawn vertices and activate collision checking');self.finish_rib_btn.pack(side='left');self.cancel_rib_btn=self.button(f,'Cancel drawing',self.cancel_rib,'Discard unfinished rib only');self.cancel_rib_btn.pack(side='left',padx=4);self.button(f,'Undo vertex',self.undo_rib_vertex,'Remove most recent draft vertex').pack(side='left');self.wrap_control_row(f)
        self.rib_state=tk.StringVar(value='');ttk.Label(p,textvariable=self.rib_state,wraplength=420,justify='left').pack(anchor='w',pady=4)
        self.rib_contact=tk.StringVar(value='');ttk.Label(p,textvariable=self.rib_contact,wraplength=420,justify='left').pack(anchor='w',pady=4)
        self.note(p,'Left-click vertices, then Finish rib or right-click. Dashed orange = uncommitted draft; purple = active rib; grey dashed = disabled rib. Only saved active ribs are collision obstacles.')
        self.update_ribs()
        self.button(self.req,'Apply requirements',self.apply19,'Validate and save inputs').pack(fill='x',pady=6)
    def clevis_defaults(self,side):
        for k,v in [('iy',side*CV3['inner'][0]),('iz',CV3['inner'][1]),('oy2',side*CV3['outer'][0]),('oz2',CV3['outer'][1]),('side',side)]:self.fields19[k].set(str(v))
    def clear_clevis(self):
        for k in ('iy','iz','oy2','oz2'):self.fields19[k].set('')
        self.hard_access.set(False);self.apply19()
    def service_window(self):
        v=simpledialog.askstring('Service window','Vehicle Ymin,Ymax,Zmin,Zmax in mm; blank resets default',initialvalue=','.join(map(str,self.c19.get('service') or [])),parent=self.root)
        if v is None:return
        try:
            a=[] if not v.strip() else [float(x) for x in v.split(',')];
            if a and (len(a)!=4 or not all(map(math.isfinite,a)) or a[0]>=a[1] or a[2]>=a[3]):raise ValueError('Enter four ordered finite limits.')
            self.c19['service']=a or None;self.changed19()
        except ValueError as e:self.status.set(str(e))
    def apply19(self):
        try:
            c=copy.deepcopy(self.c19); f=self.fields19; num=lambda k:float(f[k].get());
            for k in ('station','fraction','side','tab_depth','bab_depth','grace','spacing','min_link','max_link','target','max_angle','direction'):c[k]=num(k)
            c['offset']=[num('oy'),num('oz')];c['signs']=[num('sy'),num('sz')]
            c['elevation_margin']=num('elevation_margin')
            mass_text=f['link_linear_mass_kg_m'].get().strip()
            c['link_linear_mass_kg_m']=float(mass_text) if mass_text else None
            if not math.isfinite(c['elevation_margin']) or c['elevation_margin']<0:raise ValueError('Extra elevation must be finite and nonnegative.')
            if c['link_linear_mass_kg_m'] is not None and (not math.isfinite(c['link_linear_mass_kg_m']) or c['link_linear_mass_kg_m']<=0):raise ValueError('Uniform link mass must be blank or greater than zero kg/m.')
            c['canopy_limit']=num('canopy_limit') if f['canopy_limit'].get().strip() else None
            if c['canopy_limit'] is not None and not math.isfinite(c['canopy_limit']):raise ValueError('Canopy deck Z must be finite.')
            c['inner'],c['outer']=([num('iy'),num('iz')],[num('oy2'),num('oz2')]) if any(f[k].get().strip() for k in ('iy','iz','oy2','oz2')) else (None,None)
            if not all(math.isfinite(x) for x in [*c['offset'],*c['signs'],*[(c[k]) for k in ('station','fraction','side','tab_depth','bab_depth','grace','spacing','min_link','max_link','target','max_angle','direction')],*(c['inner'] or []),*(c['outer'] or [])]):raise ValueError('Use finite values.')
            if any(x not in (-1,1) for x in [*c['signs'],c['side'],c['direction']]) or not 0<=c['fraction']<=1 or not 0<c['target']<=c['max_angle']<=180 or min(c[k] for k in ('tab_depth','bab_depth','grace','spacing','min_link','max_link'))<0:raise ValueError('Invalid sign, fraction, angles or distance.')
            c.update(auto_side=self.auto_side.get(),calibrated=self.calibrated.get(),mount=self.mount19.get(),access_hard=self.hard_access.get(),ignore_cage_links=self.ignore19.get(),ignore_ground_supports=self.ignore_ground19.get())
            if c['access_hard'] and c['target']<90:raise ValueError('The 90° access constraint requires an operating range of at least 90°.')
            if c['access_hard'] and (not c['calibrated'] or c['inner'] is None):raise ValueError('Calibrate and enter clevis points before enforcing access.')
            role_regions(self.collision_geometry(),{'v19':c});self.c19=c;self.sync_motion();self.apply_axes();self.update_joint_table();self.changed19();self.status.set('Requirements applied.');return True
        except ValueError as e:self.status.set(str(e));return False
    def changed19(self):self.stop_play();self.invalidate();self.update_library();self.refresh();self.save_state()
    def auto_interior(self):
        try:
            parts=[p for k,p in self.curves.items() if self.assignment[k] in ('TAB','BAB') and len(p)>1]; polys=list(polygonize(unary_union(MultiLineString(parts)))) if parts else []
            if not polys:raise ValueError('Open outlines: draw interior manually.')
            self.c19['interior']=list(map(list,max(polys,key=lambda p:p.area).exterior.coords[:-1]));self.c19['mount']=True;self.mount19.set(True);self.changed19()
        except ValueError as e:self.status.set(str(e))
    def clear19(self,k):
        self.c19[k]=None
        if k=='interior':self.c19['mount']=False;self.mount19.set(False)
        self.changed19()
    def draw19(self,key):self.stop_play();self.cancel_picking();self.reset();self._region_draw=(key,[]);self.status.set('Click polygon vertices; right-click finishes, Escape cancels.')
    def new_region(self):
        w=tk.Toplevel(self.root);w.title('Plane rule');w.transient(self.root);fields={}
        for label,values in [('Name',None),('Plane',None),('Role',['All joints','BAB','TAB','Internal','Links','TAB body','All moving']),('Rule',['Excluded','Allowed']),('When',['Closed','Motion'])]:
            f=self.row(w);ttk.Label(f,text=label,width=10).pack(side='left');v=tk.StringVar(value=values[0] if values else ('ALL' if label=='Plane' else 'Region'));fields[label]=v
            (ttk.Combobox(f,textvariable=v,values=values,state='readonly') if values else ttk.Entry(f,textvariable=v)).pack(side='left')
        def go():
            r={k.lower():v.get() for k,v in fields.items()};r['exclude']=r.pop('rule')=='Excluded';r['plane']=r['plane'].strip().upper()
            if r['when']=='Motion' and (not r['exclude'] or r['role'] not in ('Links','TAB body','All moving')):return messagebox.showerror('Unsupported rule','Motion rules support excluded link/TAB regions only.',parent=w)
            if r['when']=='Closed' and r['role'] not in ('All joints','BAB','TAB','Internal'):return messagebox.showerror('Unsupported rule','Closed rules apply to joint roles.',parent=w)
            w.destroy();self.draw19(r)
        ttk.Button(w,text='Draw polygon',command=go).pack(pady=6)
    def auto_cage_region(self):
        cage=cage_shape(self.collision_geometry(),self.c19)
        if cage is None:return self.status.set('Classify cage geometry or draw envelope first.')
        plane=simpledialog.askstring('Cage mounting exclusion','Occupied plane (e.g. P2 or ALL)',initialvalue='P2',parent=self.root)
        if not plane:return
        try:plane=plane_names(plane)
        except ValueError as e:return self.status.set(str(e))
        if ',' in plane:return self.status.set('Specify one plane per region.')
        self.c19['regions'].append(dict(name='Cage '+plane,plane=plane,role='All joints',when='Closed',exclude=True,points=list(map(list,cage.exterior.coords[:-1]))));self.update_regions();self.changed19()
    def update_regions(self):
        self.region_list.delete(0,'end')
        for r in self.c19['regions']:self.region_list.insert('end',f"{r['name']} | {r['plane']} | {r['role']} | {r['when']} | {'exclude' if r['exclude'] else 'allow'}")
    def delete_region(self):
        i=self.region_list.curselection()
        if i:self.c19['regions'].pop(i[0]);self.update_regions();self.changed19()
    def cancel_picking(self,*a):
        self._measure=None;self._region_draw=None;super().cancel_picking(*a)
    def click(self,e):
        if e.inaxes==self.ax and not self.toolbar.mode and e.button in (1,3):
            p=[e.xdata,e.ydata]
            if self._region_draw is not None:
                key,pts=self._region_draw
                if e.button==1:
                    if p[0] is None or p[1] is None:return
                    pts.append(p);self.refresh();return
                if isinstance(key,dict) and key.get('rib27'):
                    self.finish_rib();return
                poly=Polygon(pts) if len(pts)>=3 else None
                if poly is None or not poly.is_valid or poly.area<=EPS:return self.status.set('Invalid polygon; add points or Escape.')
                if isinstance(key,dict):self.c19['regions'].append(dict(key,points=pts));self.update_regions()
                else:
                    self.c19[key]=pts
                    if key=='interior':self.c19['mount']=True;self.mount19.set(True)
                self._region_draw=None;self.changed19();return
            if self._measure is not None:
                if e.button==3:self._measure=None;self.refresh();return
                if True:  # measurement snapping is independent of joint picking
                    hits=[self.closest(np.column_stack(l.get_data()),e) for l in self.lines.values() if l.get_visible()]
                    r=self.current()
                    if r:
                        hits.extend((float(np.linalg.norm(self.ax.transData.transform(v)-[e.x,e.y])),v) for v in r[3].values())
                    if hits:
                        d,q=min(hits,key=lambda h:h[0]);p=list(q) if d<=12 else p
                self._measure.append(p)
                if len(self._measure)==2:self.measurements.append(self._measure);self._measure=None;self.status.set('Measurement added.');
                self.refresh();return
        super().click(e)
    def rib_draft(self):
        d=self._region_draw
        return d if d and isinstance(d[0],dict) and d[0].get('rib27') else None
    def update_ribs(self):
        if not hasattr(self,'rib_list'):return
        self.rib_list.delete(0,'end')
        for i,r in enumerate(self.c19.get('ribs',[])):self.rib_list.insert('end',f'{i+1}. {r["name"]} — '+('ACTIVE' if r.get('enabled',True) else 'DISABLED'))
        self.update_rib_state()
    def update_rib_state(self):
        if not hasattr(self,'rib_state'):return
        ribs=self.c19.get('ribs',[]);active=sum(r.get('enabled',True) for r in ribs);d=self.rib_draft()
        self.rib_state.set(f'{active} active / {len(ribs)} saved ribs'+(' | envelopes hidden' if not self.show_ribs.get() else '')+(f' | DRAWING: {len(d[1])} vertices — finish to activate' if d else ''))
        for b in (self.finish_rib_btn,self.cancel_rib_btn):b.configure(state='normal' if d else 'disabled')
    def start_rib(self,profile=False):
        name=simpledialog.askstring('Mounting rib','Name for this bridge:',initialvalue='Mounting bridge',parent=self.root)
        if not name or not name.strip():return
        base=None
        if profile:
            base=simpledialog.askfloat('Rib base','Vehicle Z of the bottom of the envelope [mm]:',initialvalue=200.,parent=self.root)
            if base is None:return
        self.edit.set(False)
        if self.toolbar.mode:
            mode=str(self.toolbar.mode).lower()
            if 'pan' in mode:self.toolbar.pan()
            elif 'zoom' in mode:self.toolbar.zoom()
        self.show_ribs.set(True);self.draw19(dict(rib27=True,name=name.strip(),base=base));self.live.set(True);self.refresh();self.status.set('Pick '+('top profile points in one lateral direction' if profile else 'rib polygon vertices')+'; Finish rib or right-click activates collision checking.')
    def finish_rib(self):
        d=self.rib_draft()
        if not d:return self.status.set('No rib drawing in progress.')
        key,pts=d
        try:
            vertices=profile_polygon(pts,key['base'],self.c19) if key.get('base') is not None else list(pts)
            item=dict(name=key['name'],points=vertices,enabled=True)
            list(rib_shapes({'ribs':[item]}))
        except (ValueError,TypeError) as exc:return self.status.set(str(exc)+' Add points or Cancel drawing.')
        self.c19.setdefault('ribs',[]).append(item);self._region_draw=None;self.show_ribs.set(True);self.live.set(True);self.update_ribs();self.rib_list.selection_set(len(self.c19['ribs'])-1);self.changed19();self.status.set('Rib activated and saved. '+self.rib_contact.get()+' Rescan full motion.')
    def cancel_rib(self):
        if self.rib_draft():self._region_draw=None;self.refresh();self.status.set('Unfinished rib discarded.')
    def undo_rib_vertex(self):
        d=self.rib_draft()
        if d and d[1]:d[1].pop();self.refresh()
    def toggle_rib(self):
        i=self.rib_list.curselection()
        if not i:return self.status.set('Select a saved rib first.')
        r=self.c19['ribs'][i[0]];r['enabled']=not r.get('enabled',True);self.update_ribs();self.rib_list.selection_set(i[0]);self.changed19();self.status.set('Rib '+('activated' if r['enabled'] else 'disabled')+'. '+self.rib_contact.get())
    def delete_rib(self):
        i=self.rib_list.curselection()
        if not i:return self.status.set('Select a saved rib first.')
        self.c19['ribs'].pop(i[0]);self.update_ribs();self.changed19();self.status.set('Selected rib deleted.')
    def clear_ribs(self):
        n=len(self.c19.get('ribs',[]));draft=bool(self.rib_draft())
        if n and not messagebox.askyesno('Clear ribs',f'Remove all {n} saved rib envelopes and any unfinished rib?',parent=self.root):return
        self.c19['ribs']=[]
        if draft:self._region_draw=None
        if getattr(self,'_inspection_pair',None) and 'Rib ' in self._inspection_pair:self._inspection_pair=None
        self.update_ribs();self.changed19();self.status.set(f'Cleared {n} saved ribs'+(' and unfinished drawing' if draft else '')+'. No rib constraints remain.')
    def start_measure(self):self.stop_play();self.cancel_picking();self.edit.set(False);self._measure=[];self.status.set('Pick two graph points (snaps to nearby visible geometry/joints). Right-click / Escape cancels.')
    def clear_measure(self):self.measurements=[];self._measure=None;self.refresh()
    def undo_measure(self):
        if self.measurements:self.measurements.pop()
        self.refresh()
    def refresh(self,*a):
        super().refresh(*a)
        if not self._v19ready:return
        for art in self.region_art+self.measure_art+self.access_art:
            try:art.remove()
            except ValueError:pass
        self.region_art=[];self.measure_art=[];self.access_art=[]
        def drawpoly(g,color,alpha=.12):
            if g is None or g.is_empty:return
            if g.geom_type=='Polygon':
                art=PlotPolygon(np.asarray(g.exterior.coords),closed=True,facecolor='none' if g.interiors else color,edgecolor=color,alpha=alpha,zorder=2);self.ax.add_patch(art);self.region_art.append(art)
            elif hasattr(g,'geoms'):
                for part in g.geoms:drawpoly(part,color,alpha)
        if self.show19.get():
            try:
                c=self.c19; geo=self.collision_geometry();bands=role_regions(geo,{'v19':dict(c,mount=bool(c.get('interior')))})
                for k,g in bands.items():
                    pose=self.current()
                    if pose is not None and k=='TAB':
                        R,T,*_=pose;g=affine_transform(g,[R[0,0],R[0,1],R[1,0],R[1,1],T[0],T[1]])
                    drawpoly(g,COLORS[k])
                if c.get('interior'):drawpoly(below_deck(Polygon(c['interior']),geo,c),'#64748b',.045)
                for r in c['regions']:drawpoly(Polygon(r['points']),'#dc2626' if r['exclude'] else '#16a34a')
                cage=cage_shape(geo,c)
                if cage is not None:drawpoly(cage.buffer(-c['grace']),'#d32239',.08)
            except ValueError:pass
        if hasattr(self,'show_ribs'):
            self.update_rib_state()
            # Use the exact same effective pair geometry as full-motion scans.
            try:
                pose=self.current();geo=self.collision_geometry();s=self.settings()
                pairs=Engine19(geo).rib_pairs(pose,s) if pose is not None and 'TAB' in geo else {}
                failed={k for k,(a,b) in pairs.items() if a.intersects(b) or a.distance(b)<=1e-7 or a.distance(b)+1e-9<required_clearance(k,s)}
                count=sum(r.get('enabled',True) for r in self.c19.get('ribs',[]))
                self.rib_contact.set('No active rib constraints.' if not count else ('RIB COLLISION: '+', '.join(k.split(' vs ',1)[1] for k in sorted(failed)) if failed else (f'Ribs clear — minimum gap {min(a.distance(b) for a,b in pairs.values()):.2f} mm' if pairs else 'Ribs active — assign TAB / choose valid pose to check.')))
                if self.show_ribs.get():
                    for i,r in enumerate(self.c19.get('ribs',[])):
                        g=Polygon(r['points']);enabled=r.get('enabled',True);key=f'TAB vs Rib {i+1}: {r.get("name","Mounting bridge")}'
                        color='#dc2626' if key in failed else '#9333ea' if enabled else '#64748b'
                        art=PlotPolygon(np.asarray(g.exterior.coords),closed=True,facecolor=color if enabled else 'none',edgecolor=color,alpha=.23 if enabled else .8,zorder=6,linewidth=2,linestyle='-' if enabled else '--',hatch='///' if enabled else None);self.ax.add_patch(art);self.region_art.append(art)
                        self.region_art.extend(self.ax.plot(*np.asarray(g.exterior.coords).T,color=color,lw=2,ls='-' if enabled else '--',zorder=7))
                        pt=g.representative_point();self.region_art.append(self.ax.annotate(f'Rib {i+1}: '+('COLLISION' if key in failed else 'active' if enabled else 'disabled'),(pt.x,pt.y),xytext=(0,0),textcoords='offset points',ha='center',color=color,fontsize=8,zorder=14,gid=f'rib-{i}'))
                # A rib failure is always shown, even when other live checks or rib fills are hidden.
                for key in failed:
                    a,b=pairs[key];pts,exact=contact_locations(a,b)
                    if pts:self.region_art.extend(self.ax.plot(*np.asarray(pts).T,ls='none',marker='x',color='#dc2626' if exact or a.distance(b)<=1e-7 else '#e07800',mew=2.8,ms=12,zorder=81))
            except (ValueError,TypeError,KeyError) as exc:self.rib_contact.set('Rib check unavailable: '+str(exc))
            d=self.rib_draft()
            if d and d[1]:
                key,pts=d
                try:
                    vertices=profile_polygon(pts,key['base'],self.c19) if key.get('base') is not None else pts
                    if len(vertices)>=3 and Polygon(vertices).is_valid:
                        art=PlotPolygon(vertices,closed=True,facecolor='#d97706',edgecolor='#d97706',alpha=.15,zorder=6,linestyle='--');self.ax.add_patch(art);self.region_art.append(art)
                except ValueError:pass
                self.region_art.extend(self.ax.plot(*np.asarray(pts).T,'o--',color='#d97706',lw=2,zorder=15))
        if hasattr(self,'deck_text'):
            try:
                z=canopy_deck(self.collision_geometry(),self.c19);self.deck_text.set(f'Active deck: Z = {z:.2f} mm' if z is not None else 'No flat shoulder detected; enter canopy deck Z manually.')
            except ValueError as exc:self.deck_text.set(str(exc))
        c=hinge_side_config(self.c19,self.mechanism)
        if hasattr(self,'lift_preview'):
            pose=self.current();geo=self.collision_geometry()
            if pose is not None and 'TAB' in geo:
                m=elevation_metrics(Engine19(geo).tab_shape(pose),geo.get('BAB'),c)
                self.lift_preview.set(f"Current pose (preview): TAB low Z {m['tab_low_z']:.1f} mm; BAB rim Z {m['bab_rim_z']:.1f} mm; lift needed {m['elevation_shortfall']:.1f} mm. Score uses safe 90° pose only." if m else 'Assign TAB and BAB to measure elevation.')
            else:self.lift_preview.set('No valid current pose.')
        if getattr(self,'show_uca',None) is None or self.show_uca.get():
            if c.get('inner') is not None:
                pts=drawing([c['inner'],c['outer']],c);mid=pts[0]+(pts[1]-pts[0])*c['fraction'];self.access_art.extend(self.ax.plot(*pts.T,'o--',color='#a16207',ms=4,lw=1,zorder=12));self.access_art.extend(self.ax.plot([mid[0],mid[0]],[mid[1]-55,mid[1]+55],color='#a16207',ls=':',lw=1.4));self.access_art.append(self.ax.annotate('UCA limit'+(' (verify origin)' if not c['calibrated'] else ''),mid,xytext=(0,9),textcoords='offset points',ha='center',fontsize=8,annotation_clip=True,gid='uca-limit'))
        if (getattr(self,'show_uca',None) is None or self.show_uca.get()) and c.get('inner') is not None and self.mechanism and self.drive.get()=='Mechanism' and abs(self.angle.get())>=70:
            pose=self.current();geo=self.collision_geometry()
            if pose is not None and 'TAB' in geo:
                m=edge_access(geo['TAB'],pose,c)
                if m:
                    edge=drawing([m['edge_y'],m['edge_z']],c);mid_y=c['inner'][0]+(c['outer'][0]-c['inner'][0])*c['fraction'];goal=drawing([mid_y,m['edge_z']],c)
                    self.access_art.extend(self.ax.plot(*edge,'o',color='#a16207',ms=6,zorder=21))
                    if m['access_shortfall']>1e-6:
                        self.access_art.append(self.ax.annotate('',xy=goal,xytext=edge,arrowprops=dict(arrowstyle='->',color='#a16207',lw=1.6),zorder=21))
                        self.access_art.append(self.ax.annotate(f"{m['access_shortfall']:.0f} mm inboard"+(' (preview)' if not c['calibrated'] else ''),xy=(edge+goal)/2,xytext=(0,12),textcoords='offset points',ha='center',fontsize=8,color='#a16207',zorder=21,gid='uca-shift'))
        if self._region_draw and self._region_draw[1] and not self.rib_draft():self.region_art.extend(self.ax.plot(*np.asarray(self._region_draw[1]).T,'o--',color='#7c3aed'))
        for mi,pts in enumerate(self.measurements+([self._measure] if self._measure else [])):
            self.measure_art.extend(self.ax.plot(*np.asarray(pts).T,'o-',color='#7c3aed',zorder=22));
            if len(pts)==2:
                d=vehicle(pts[1],self.c19)-vehicle(pts[0],self.c19);self.measure_art.append(self.ax.annotate(f'{np.linalg.norm(d):.2f} mm | ΔY {d[0]:.1f} ΔZ {d[1]:.1f}',np.mean(pts,axis=0),xytext=(0,5),textcoords='offset points',fontsize=8,color='#7c3aed',zorder=23,gid=f'measure-{mi}'))
        self.canvas.draw_idle()
    def update_joint_table(self):
        super().update_joint_table()
        if not self._v19ready:return
        self.joint_table.heading('x',text='Y [mm]');self.joint_table.heading('y',text='Z [mm]')
        if self.mechanism and self.mechanism.mode==self.mode.get():
            for k,p in self.mechanism.p.items():
                y,z=vehicle(p,self.c19);self.joint_table.item(k,values=(k,f'{y:.2f}',f'{z:.2f}',role(self.mechanism.mode,k)))
    def fill_joint(self):
        super().fill_joint()
        if self._v19ready and self.mechanism and self.selected_joint.get() in self.mechanism.p:
            y,z=vehicle(self.mechanism.p[self.selected_joint.get()],self.c19);self.x_entry.set(f'{y:.8g}');self.y_entry.set(f'{z:.8g}');self.refine_info.set(f'Selected joint: {self.selected_joint.get()} | Y {y:.2f}, Z {z:.2f} mm') if hasattr(self,'refine_info') else None
    def apply_joint(self):
        if not self.mechanism or self.mode.get()!=self.mechanism.mode:return self.start_numeric()
        try:
            k=self.selected_joint.get();p=self.mechanism.serial();p[k]=drawing([float(self.x_entry.get()),float(self.y_entry.get())],self.c19).tolist();self.install_mechanism(Mechanism(self.mechanism.mode,p),repair_joint=k)
        except ValueError as e:self.status.set(str(e))
    def start_numeric(self):
        if not self._v19ready:return super().start_numeric()
        self.reset();w=tk.Toplevel(self.root);w.title('Vehicle Y–Z joint coordinates');w.transient(self.root);mode=self.mode.get();fields={}
        for i,k in enumerate(JOINTS[mode]):
            p=vehicle(self.mechanism.p[k],self.c19) if self.mechanism and k in self.mechanism.p else ['',''];a=tk.StringVar(value=str(p[0]));b=tk.StringVar(value=str(p[1]));fields[k]=(a,b);ttk.Label(w,text=k+' — '+role(mode,k)).grid(row=i,column=0,sticky='w');ttk.Entry(w,textvariable=a,width=13).grid(row=i,column=1);ttk.Entry(w,textvariable=b,width=13).grid(row=i,column=2)
        def go():
            try:self.install_mechanism(Mechanism(mode,{k:drawing([float(a.get()),float(b.get())],self.c19) for k,(a,b) in fields.items()}));w.destroy()
            except ValueError as e:messagebox.showerror('Invalid geometry',str(e),parent=w)
        ttk.Button(w,text='Apply Y, Z [mm]',command=go).grid(row=len(fields),columnspan=3,pady=8)
    def step_pose(self,d):
        if self.mechanism:self.angle.set(float(np.clip(self.angle.get()+d,*self.manual_limits)));self.refresh()
    def open_pose(self):
        if self.mechanism:self.angle.set(float(np.clip(self.c19['direction']*self.c19['target'],*self.manual_limits)));self.refresh()
    def stop_play(self):
        self._playing=False
        if self._playjob is not None:self.root.after_cancel(self._playjob);self._playjob=None
        if hasattr(self,'play_button'):self.play_button.configure(text='Play')
    def toggle_play(self):
        if self._playing:return self.stop_play()
        if not self.mechanism:return self.status.set('Configure a mechanism first.')
        try:speed=float(self.play_speed.get());assert math.isfinite(speed) and speed>0
        except (ValueError,AssertionError):return self.status.set('Enter positive playback speed.')
        self.edit.set(False);self.drive.set('Mechanism');self._playing=True;self.play_button.configure(text='Pause');end=self.c19['direction']*self.c19['target'];self._play_dir=1
        if self.play_safe.get():
            r=self.scan_result
            if not r or r['settings']!=self.settings_safe():self.stop_play();return self.status.set('Run current scan before safe playback.')
            end=r['branches'][1 if end>0 else 0]['safe_reach']
        if abs(end)<EPS:self.stop_play();return self.status.set('No nonzero safe range.')
        if self.angle.get()*end<0 or abs(self.angle.get())>=abs(end):self.angle.set(0)
        def tick():
            self._playjob=None
            if not self._playing:return
            a=self.angle.get()+np.sign(end)*self._play_dir*speed*.04;a=float(np.clip(a,min(0,end),max(0,end)));self.angle.set(a);self.refresh()
            if self.current() is None:self.stop_play();return
            if self.live.get() and self.quick_collision.get().startswith('FAIL') and not self.play_safe.get():self.stop_play();return
            if abs(a-end)<EPS or abs(a)<EPS:
                if self.play_loop.get():self._play_dir*=-1
                else:self.stop_play();return
            self._playjob=self.root.after(40,tick)
        tick()
    def build_optimizer(self):
        p=self.opt_tab;self.heading(p,'Global synthesis — best found, not guaranteed optimum');self.note(p,'Search all selected topologies using differential evolution. Geometry and settings are frozen for each run. Coarse candidates are verified at finer resolution; original mechanism is unchanged until you load a result.')
        self.opt_modes={m:tk.BooleanVar(value=m==self.mode.get()) for m in JOINTS}
        for m,v in self.opt_modes.items():self.check(p,m,v,lambda:None,m).pack(anchor='w')
        self.opt_fields={}
        for label,k in [('Evaluations per topology','budget'),('Random seed','seed'),('Tolerance mm','tol'),('Tolerance trials','trials')]:
            f=self.row(p);ttk.Label(f,text=label,width=24).pack(side='left');v=tk.StringVar(value=str(self.c19[k]));self.opt_fields[k]=v;ttk.Entry(f,textvariable=v,width=10).pack(side='left')
        self.heading(p,'Objective weights (normalized; 0 disables)');self.weight_vars=[]
        for i,label in enumerate(['UCA edge at 90°','Service gap','Clearance','Transmission','Seam','Sweep hull','Link length / mass proxy','TAB elevation at 90°']):
            f=self.row(p);ttk.Label(f,text=label,width=22).pack(side='left');v=tk.StringVar(value=str(self.c19['weights'][i]));self.weight_vars.append(v);ttk.Entry(f,textvariable=v,width=8).pack(side='left')
        self.note(p,'The compact-link objective minimizes total moving-link centreline length. With uniform material and cross-section, this also reduces mass; without member section/material data it is a mass proxy, not a physical mass calculation. Optional kg/m input reports an estimated mass only. Upward initial opening is a hard feasibility constraint; the optimizer automatically chooses the TAB-angle sign that initially raises the TAB. UCA edge and elevation objectives remain as previously defined. Tolerance robustness is reported separately.')
        self.heading(p,'Lock coordinates of active topology');self.lock_vars={}
        for k in 'ABCDEFG':
            f=self.row(p);ttk.Label(f,text=k,width=5).pack(side='left')
            for i,axis in enumerate(('Y','Z')):
                v=tk.BooleanVar(value=self.c19['locks'].get(k,[False,False])[i]);self.lock_vars[k,i]=v;self.check(f,axis,v,lambda:None,'Lock active joint coordinate').pack(side='left')
        f=self.row(p);self.button(f,'Start global search',self.start_opt,'Run selected topologies').pack(side='left');self.button(f,'Cancel',self.cancel_opt,'Cancel after current evaluation').pack(side='left');self.pause_btn=self.button(f,'Pause',self.pause_opt,'Pause between evaluations');self.pause_btn.pack(side='left');self.button(f,'Save inputs',self.save_opt_inputs,'Save optimizer controls').pack(side='left')
        self.opt_status=tk.StringVar(value='Idle');ttk.Label(p,textvariable=self.opt_status,wraplength=440).pack(anchor='w');self.opt_progress=ttk.Progressbar(p,mode='determinate');self.opt_progress.pack(fill='x');self.opt_list=tk.Listbox(p,height=8,exportselection=False);self.opt_list.pack(fill='x');self.button(p,'Load selected result',self.load_opt,'Apply verified result').pack(anchor='w');self.button(p,'Save verified candidates',self.save_opt_results,'Add to design library').pack(anchor='w');self.button(p,'Compare / Pareto',self.comparison,'Open comparison').pack(anchor='w')
    def save_opt_inputs(self):
        c=copy.deepcopy(self.c19)
        try:
            for k,v in self.opt_fields.items():c[k]=float(v.get()) if k=='tol' else int(v.get())
            c['weights']=[float(v.get()) for v in self.weight_vars];c['locks']={k:[self.lock_vars[k,i].get() for i in (0,1)] for k in 'ABCDEFG'}
            if c['budget']<16 or c['seed']<0 or c['trials']<1 or not math.isfinite(c['tol']) or c['tol']<0 or not all(math.isfinite(v) and v>=0 for v in c['weights']) or sum(c['weights'])<=0:raise ValueError('Invalid budget, tolerance, seed or weights.')
            self.c19=c;self.changed19();return True
        except ValueError as e:self.status.set(str(e));return False
    def start_opt(self):
        if self._opt is not None:return self.opt_status.set('A run is active.')
        if not self.save_opt_inputs():return
        try:
            from scipy.optimize import differential_evolution
            geo=self.collision_geometry();c=copy.deepcopy(self.c19);s0=self.settings();modes=[m for m,v in self.opt_modes.items() if v.get()]
            if not modes or 'TAB' not in geo or 'BAB' not in geo:raise ValueError('Select topologies and classify TAB/BAB first.')
            if not c['calibrated'] and c['weights'][0]>0:raise ValueError('Confirm coordinate calibration or disable access weight before global search.')
            allshape=unary_union([geo['TAB'],geo['BAB']]); bounds=allshape.bounds; interior=Polygon(c['interior']) if c.get('interior') else allshape.convex_hull; bands=role_regions(geo,s0);base=self.mechanism.serial() if self.mechanism else {};base_mode=self.mechanism.mode if self.mechanism else None
            if interior.is_empty:raise ValueError('Empty design space.')
            snap=self.snapshot();signature=self.signature();plane_settings={m:self.active_planes(m) for m in modes};pair_settings={m:self.active_pair_clearances(m) for m in modes}
        except (ValueError,ImportError) as e:self.opt_status.set(str(e));return
        self._results=[];self.opt_list.delete(0,'end');q=queue.Queue();cancel=threading.Event();pause=threading.Event();self._opt=(q,cancel,pause);self.opt_progress.configure(maximum=c['budget']*len(modes),value=0);self.opt_status.set('Searching…');self._opt_snapshot=(snap,signature);self._opt_settings=copy.deepcopy(s0)
        def worker():
            e=Engine19(geo);done=0;found=[];reject={};rng=np.random.default_rng(c['seed'])
            def stopcheck():
                while pause.is_set() and not cancel.is_set():cancel.wait(.1)
                if cancel.is_set():raise InterruptedError()
            try:
                for mode in modes:
                    stopcheck();s=dict(s0,mode19=mode,planes=plane_settings[mode],pair_clearances=pair_settings[mode],step=2.,lo=min(0,c['direction']*c['target']),hi=max(0,c['direction']*c['target']),auto_upward_direction=True);keys=JOINTS[mode];ground=ground_joint_keys(mode);carrier=set(carrier_edge(mode));bs=[];fixed={};free=[]
                    for k in keys:
                        reg=bands.get('BAB' if k in ground else 'TAB' if k in carrier else '',interior);x0,y0,x1,y1=reg.bounds
                        for j,(a,b) in enumerate(((x0,x1),(y0,y1))):
                            if mode==base_mode and c['locks'].get(k,[False,False])[j]:fixed[k,j]=base[k][j]
                            else:free.append((k,j));bs.append((a,b))
                    def decode(x):
                        p={k:[0.,0.] for k in keys}
                        for (k,j),v in fixed.items():p[k][j]=v
                        for (k,j),v in zip(free,x):p[k][j]=float(v)
                        return p
                    leaders=[];local_count=0;phase_limit=max(12,int(c['budget']*.8))
                    def objective(x):
                        nonlocal done,local_count
                        stopcheck()
                        if local_count>=phase_limit:raise BudgetReached()
                        local_count+=1;done+=1
                        try:
                            m=Mechanism(mode,decode(x));r=e.evaluate(m,s);b=r['best'];score=r['score19'];feasible=full_range_feasible(r)
                            if feasible:
                                leaders.append((score,m.serial(),r));leaders.sort(key=lambda t:t[0],reverse=True);del leaders[12:];cost=-score
                            else:
                                reason='Access' if r.get('access_failed') else 'Collision / reach';reject[reason]=reject.get(reason,0)+1;cost=100+(c['target']-b['safe'])+r['hits']*2-score*.1
                        except (ValueError,ArithmeticError) as ex:
                            reason=str(ex).split(':')[-1].strip();reject[reason]=reject.get(reason,0)+1;cost=500.
                        if done%3==0 or done==1:q.put(('progress',done,mode,leaders[0][0] if leaders else None,dict(reject)))
                        return cost
                    # Seed existing design if compatible; differential evolution explores simultaneous joint changes.
                    x0=[base[k][j] for k,j in free] if mode==base_mode else None
                    if x0 is not None and any(not a<=v<=b for v,(a,b) in zip(x0,bs)):x0=None
                    try:
                        if not free:objective([])
                        else:differential_evolution(objective,bs,maxiter=max(1,c['budget']//max(5,4*len(free))),popsize=4,seed=int(c['seed']),polish=False,x0=x0,init='latinhypercube',tol=0,atol=0)
                    except BudgetReached:pass
                    # Reserve remaining evaluations for simultaneous local perturbations.
                    phase_limit=c['budget']
                    while free and leaders and local_count<phase_limit:
                        stopcheck();pbest=leaders[0][1];xb=np.array([pbest[k][j] for k,j in free]);frac=max(.005,.04*(phase_limit-local_count)/max(1,phase_limit*.2));delta=np.array([(b-a)*frac for a,b in bs]);trial=np.clip(xb+rng.normal(0,delta),[a for a,b in bs],[b for a,b in bs]);objective(trial)
                    # Preserve unique candidates; finer scan only on leaders.
                    seen=set()
                    for _,p,_ in leaders:
                        stopcheck();token=tuple(round(x,4) for k in keys for x in p[k]);
                        if token in seen:continue
                        seen.add(token);m=Mechanism(mode,p);v=e.evaluate(m,dict(s,step=min(.5,s0['step'])));
                        if full_range_feasible(v):found.append((mode,p,v));q.put(('candidate',mode,p,v))
                        if len(seen)>=5:break
                q.put(('done',done,False))
            except InterruptedError:q.put(('done',done,True))
            except Exception as ex:q.put(('error',str(ex)))
        threading.Thread(target=worker,daemon=True).start();self.root.after(100,self.poll_opt)
    def poll_opt(self):
        if not self._opt:return
        q,cancel,pause=self._opt
        try:
            while True:
                msg=q.get_nowait();kind=msg[0]
                if kind=='progress':
                    _,n,m,b,reject=msg;self.opt_progress['value']=n;top=sorted(reject.items(),key=lambda x:-x[1])[:3];self.opt_status.set(f'{m}: {n} evaluations | best '+('none' if b is None else f'{b:.2f}')+' | '+', '.join(f'{k}: {v}' for k,v in top))
                elif kind=='candidate':
                    _,m,p,r=msg;self._results.append((m,p,r));self._results.sort(key=lambda x:-x[2]['score19']);self.opt_list.delete(0,'end')
                    for m,p,r in self._results:self.opt_list.insert('end',f'{m} | {r["score19"]:.2f} | {r["best"]["safe"]:.1f}° | sampled PASS')
                elif kind in ('done','error'):
                    self._opt=None;self.pause_btn.configure(text='Pause');self.opt_status.set(('Error: '+msg[1]) if kind=='error' else f'{"Cancelled" if msg[2] else "Finished"}: {msg[1]} evaluations; {len(self._results)} verified candidates.');return
        except queue.Empty:pass
        self.root.after(100,self.poll_opt)
    def cancel_opt(self):
        if self._opt:self._opt[1].set();self._opt[2].clear();self.opt_status.set('Cancelling…')
    def pause_opt(self):
        if not self._opt:return
        p=self._opt[2]
        if p.is_set():p.clear();self.pause_btn.configure(text='Pause')
        else:p.set();self.pause_btn.configure(text='Resume');self.opt_status.set('Pausing after current evaluation…')
    def load_opt(self):
        i=self.opt_list.curselection()
        if not i:return
        if self.signature()!=self._opt_snapshot[1] or self.settings()!=self._opt_settings:return self.status.set('Project changed since search; restore original settings or rerun.')
        mode,p,r=self._results[i[0]]
        try:
            self.mode.set(mode);self.install_mechanism(Mechanism(mode,p));self.lo.set(str(r['settings']['lo']));self.hi.set(str(r['settings']['hi']));self.step.set(str(r['settings']['step']));self.target.set(str(r['settings']['target']));self.status.set('Loaded verified candidate; run current scan.')
        except ValueError as e:self.status.set(str(e))
    def save_opt_results(self):
        if not self._results:return
        snap,sig=self._opt_snapshot
        for mode,p,r in self._results:
            name=f'Global {mode} {datetime.now().strftime("%H%M%S_%f")}';self.designs.append(dict(name=name,mode=mode,points=p,metrics=r,signature=sig,shortlist=False,parent=None,geometry_snapshot=copy.deepcopy(snap)))
        self.save_designs();self.update_library();self.status.set('Verified search results saved.')
    def load_design(self):
        i=self.chosen()
        if i is None:return
        d=self.designs[i];c=d.get('metrics',{}).get('settings',{}).get('v19');old=copy.deepcopy(self.c19)
        if c:self.c19.update(upgrade32(copy.deepcopy(c),base=self.c19))
        # Base restores topology and saved drawing coordinates.
        self.mode.set(d['mode']);super().load_design()
        if not self._candidate_load_ok:self.c19=old
        self.sync_fields();self.apply_axes();self.refresh();self.update_joint_table()
    def sync_fields(self):
        if not self._v19ready:return
        c=self.c19; a=c.get('inner') or ['',''];b=c.get('outer') or ['',''];mapping={**c,'oy':c['offset'][0],'oz':c['offset'][1],'sy':c['signs'][0],'sz':c['signs'][1],'iy':a[0],'iz':a[1],'oy2':b[0],'oz2':b[1]}
        for k,v in self.fields19.items():v.set('' if mapping.get(k) is None else str(mapping[k]))
        self.auto_side.set(c.get('auto_side',True));self.calibrated.set(c['calibrated']);self.hard_access.set(c['access_hard']);self.mount19.set(c['mount']);self.ignore19.set(c['ignore_cage_links']);self.ignore_ground19.set(c.get('ignore_ground_supports',True));self.update_regions();self.update_ribs()
        if hasattr(self,'weight_vars'):
            for w,v in zip(self.weight_vars,c['weights']):w.set(str(v))
    def comparison_rows(self):
        rows=[]
        for i,d in enumerate(self.designs):
            r=d['metrics'];v=r.get('v19_metrics',{});b=r['best'];s=r.get('settings',{});c=s.get('v19');common=lambda a:{k:v for k,v in a.items() if k not in ('mode19','planes','pair_clearances','step')}
            state='LEGACY' if not c else 'STALE' if d['signature']!=self.signature() or common(s)!=common(self.settings_safe() or {}) or s.get('planes')!=self.active_planes(d['mode']) or s.get('pair_clearances')!=self.active_pair_clearances(d['mode']) else 'PASS' if full_range_feasible(r) else 'FAIL'
            rows.append(dict(id=i,name=d['name'],type=d['mode'],status=state,score=r.get('score19'),opening=b['safe'],access=v.get('access'),access_shortfall=v.get('access_shortfall'),edge_z=v.get('edge_z'),tab_low_z=v.get('tab_low_z'),bab_rim_z=v.get('bab_rim_z'),elevation_shortfall=v.get('elevation_shortfall'),rib_clearance=v.get('rib_clearance'),gap=v.get('gap'),clear=r.get('clearance_margin'),trans=b.get('quality'),intrusion=v.get('intrusion'),spacing=v.get('spacing'),sweep=v.get('sweep'),width=v.get('width'),height=v.get('height'),min_link=v.get('min_link'),max_link=v.get('max_link'),length=v.get('length'),link_mass_kg=v.get('estimated_link_mass_kg'),initial_upward=v.get('initial_opening_upward'),initial_dz=v.get('initial_opening_dz'),first=(b.get('first') or {}).get('angle'),step=s.get('step')))
        # Pareto only among comparable feasible designs; use saturated shortfalls.
        eligible=[x for x in rows if x['status']=='PASS' and all(x[k] is not None for k in ('access_shortfall','elevation_shortfall','gap','clear','sweep'))]
        for a in rows:
            a['pareto']='—'
            if a in eligible:
                vec=lambda x:np.array([-x['access_shortfall'],-x['elevation_shortfall'],x['gap'],x['clear'],-x['sweep']]);va=vec(a);a['pareto']='Yes' if not any(np.all(vec(b)>=va) and np.any(vec(b)>va) for b in eligible) else 'No'
        return rows
    def comparison(self):
        w=tk.Toplevel(self.root);w.title('V32.3 candidate comparison');w.geometry('1200x500');rows=self.comparison_rows();cols=['name','type','status','score','opening','access','access_shortfall','edge_z','tab_low_z','bab_rim_z','elevation_shortfall','rib_clearance','gap','clear','trans','intrusion','spacing','sweep','width','height','min_link','max_link','length','link_mass_kg','initial_upward','initial_dz','first','step','pareto'];names=['Name','Topology','Status','Score /100','Safe °','UCA margin 90° mm','Inboard shift mm','Edge Z mm','Lowest TAB Z mm','BAB rim Z mm','Lift needed mm','Rib min gap mm','Gap mm','Margin mm','Trans °','Cage mm','Joint mm','Hull mm²','Width mm','Height mm','Min link mm','Max link mm','Length mm','Estimated mass kg','Initial upward','Initial ΔZ mm','First fail °','Step °','Pareto'];frame=ttk.Frame(w);frame.pack(fill='both',expand=True);tree=ttk.Treeview(frame,columns=cols,show='headings');h=ttk.Scrollbar(frame,orient='horizontal',command=tree.xview);v=ttk.Scrollbar(frame,orient='vertical',command=tree.yview);tree.configure(xscrollcommand=h.set,yscrollcommand=v.set);h.pack(side='bottom',fill='x');v.pack(side='right',fill='y');tree.pack(fill='both',expand=True)
        fmt=lambda x:'—' if x is None else f'{x:.2f}' if isinstance(x,(int,float)) else x
        def render(k='score',rev=True):
            tree.delete(*tree.get_children());valid=[r for r in rows if r[k] is not None];missing=[r for r in rows if r[k] is None];ordered=sorted(valid,key=lambda r:r[k],reverse=rev)+missing
            for r in ordered:tree.insert('','end',iid=str(r['id']),values=[fmt(r[k]) for k in cols])
            tree.heading(k,command=lambda:render(k,not rev))
        for k,n in zip(cols,names):tree.heading(k,text=n,command=lambda k=k:render(k,False));tree.column(k,width=150 if k=='name' else 100,stretch=False)
        render()
        def load():
            if tree.selection():self.table.selection_set(tree.selection()[0]);self.load_design()
        ttk.Button(w,text='Load selected',command=load).pack(side='left');ttk.Button(w,text='Export CSV',command=self.export_designs).pack(side='left');ttk.Label(w,text='Pareto: access, elevation, gap, clearance and sweep; current settings only.').pack(side='left',padx=6)
    def results_window(self):
        if not self.mechanism:return self.status.set('Configure mechanism first.')
        r=self.run_scan()
        if not r:return
        w=tk.Toplevel(self.root);w.title('Current mechanism results');tree=ttk.Treeview(w,columns=('metric','value'),show='headings',height=15);tree.heading('metric',text='Metric');tree.heading('value',text='Value');tree.column('metric',width=220);tree.column('value',width=220);tree.pack(fill='both',expand=True)
        vals={'Sampled feasibility':full_range_feasible(r),'Safe opening °':r['best']['safe'],'Score':r['score19'],**r['v19_metrics']}
        for k,v in vals.items():tree.insert('','end',values=(k,'Unavailable' if v is None else str(round(v,4)) if isinstance(v,float) else str(v)))
        def tolerance():
            if not self.save_opt_inputs():return
            m=self.mechanism;s=self.settings();geo=self.collision_geometry();c=copy.deepcopy(self.c19);label.configure(text='Running tolerance samples…');q=queue.Queue()
            def run():
                rng=np.random.default_rng(c['seed']);e=Engine19(geo);passed=0;opens=[];clears=[];access=[]
                for _ in range(c['trials']):
                    p={k:(v+rng.uniform(-c['tol'],c['tol'],2)).tolist() for k,v in m.p.items()}
                    try:
                        r=e.evaluate(Mechanism(m.mode,p),s);passed+=int(full_range_feasible(r));opens.append(r['best']['safe']);
                        if r['clearance_margin'] is not None:clears.append(r['clearance_margin'])
                        if r['v19_metrics']['access'] is not None:access.append(r['v19_metrics']['access'])
                    except ValueError:opens.append(0.)
                q.put(f'{passed}/{c["trials"]} pass | worst opening {min(opens):.2f}° | clearance {min(clears) if clears else "n/a"} | access {min(access) if access else "n/a"}')
            def poll():
                if not w.winfo_exists():return
                try:label.configure(text=q.get_nowait())
                except queue.Empty:w.after(150,poll)
            threading.Thread(target=run,daemon=True).start();poll()
        ttk.Button(w,text='Run tolerance study',command=tolerance).pack();label=ttk.Label(w,text='',wraplength=440);label.pack()
    def export_designs(self):
        if not self._v19ready:return super().export_designs()
        rows=self.comparison_rows();path=self.export_file
        try:
            with path.open('w',newline='',encoding='utf-8') as f:
                keys=list(rows[0]) if rows else ['name','type','status'];w=csv.DictWriter(f,fieldnames=keys+['vehicle_joints_YZ_mm','drawing_joints_mm','settings']);w.writeheader()
                for r,d in zip(rows,self.designs):
                    c=d['metrics'].get('settings',{}).get('v19',self.c19);w.writerow(dict(r,vehicle_joints_YZ_mm=json.dumps({k:vehicle(p,c).tolist() for k,p in d['points'].items()}),drawing_joints_mm=json.dumps(d['points']),settings=json.dumps(d['metrics']['settings'])))
            self.status.set('Exported '+str(path));self.refresh_files()
        except OSError as e:self.status.set(str(e))
    def motion(self,e):
        super().motion(e)
        if self._v19ready and e.inaxes==self.ax and e.xdata is not None and not self.drag:
            y,z=vehicle([e.xdata,e.ydata],self.c19);self.help.set(f'Vehicle Y {y:.2f} mm | Z {z:.2f} mm' + (' | origin not calibrated' if not self.c19['calibrated'] else ''))
    def snapshot(self):
        p=super().snapshot();p['v19_requirements']=copy.deepcopy(self.c19);return p
    def apply_snapshot(self,p):
        super().apply_snapshot(p)
        if p.get('v19_requirements'):
            self.c19.update(upgrade32(copy.deepcopy(p['v19_requirements']),base=self.c19));self.sync_fields();self.apply_axes();self.refresh()
    def refresh_files(self):
        super().refresh_files()
        if hasattr(self,'file_text') and self._v19ready:
            self.file_text.configure(state='normal');self.file_text.insert('end','\nV32 requirements ['+('EXISTS' if self.config19.exists() else 'NOT SAVED YET')+']\n'+str(self.config19.resolve())+'\n');self.file_text.configure(state='disabled')
    def scan_text(self,r):
        txt=super().scan_text(r)
        if r and 'v19_metrics' in r:
            v=r['v19_metrics'];fmt=lambda x:'n/a' if x is None else f'{x:.2f}'
            txt+=f"\nV32 score {fmt(r.get('score19'))} | access {fmt(v['access'])} mm | service gap {fmt(v['gap'])} mm | cage intrusion {fmt(v['intrusion'])} mm (projected envelope)"
            txt+=f"\nElevation at 90°: TAB low Z {fmt(v.get('tab_low_z'))} mm | BAB rim {fmt(v.get('bab_rim_z'))} mm | lift needed {fmt(v.get('elevation_shortfall'))} mm | rib minimum clearance {fmt(v.get('rib_clearance'))} mm"
            txt+=f"\nInitial opening: {'UPWARD' if v.get('initial_opening_upward') else 'FAIL'} | TAB ΔZ {fmt(v.get('initial_opening_dz'))} mm per 0.5° | angle sign {v.get('initial_opening_sign')} | estimated link mass {fmt(v.get('estimated_link_mass_kg'))} kg"
            if r.get('access_failed'):txt+=' | ACCESS FAIL'
            if r.get('target_failed'):txt+=' | TARGET FAIL'
        return txt
    def close_viewer(self):self.cancel_opt();self.stop_play();super().close_viewer()

class ViewerV20(ViewerV19):
    """Usability revision: same solver, a single operating range, guided setup."""
    def __init__(self,root,folder=None):
        super().__init__(root,folder)
        root.title('Blue Sky Solar | TAB hinge V30 — full-size geometry')
        # The old V19 app appended two extra rows; replace those with the compact tools.
        for w in self.global_plot_panel.winfo_children():
            if w not in self.compact_widgets:w.destroy()
        self.play_button=self.compact_play
        self.show19.set(False);self.show_boundary.set(False);self.play_safe.set(False)
        # Eliminate duplicate fit control in the footer.
        for child in root.winfo_children():
            if isinstance(child,ttk.Frame):
                for w in child.winfo_children():
                    if isinstance(w,ttk.Button) and w.cget('text')=='Fit visible geometry':w.pack_forget()
        self.show_uca=tk.BooleanVar(value=True)
        self.ax.get_legend().set_visible(False);self.fig.subplots_adjust(left=.12,right=.97,bottom=.12,top=.96)
        self.sync_motion();self.sync_fields()
        # Retain existing tabs and actions, but move advanced tools out of the normal route.
        self.req_id=next(t for t in self.tabs.tabs() if self.tabs.tab(t,'text')=='Requirements')
        self.opt_id=next(t for t in self.tabs.tabs() if self.tabs.tab(t,'text')=='Optimizer')
        self.files_id=next(t for t in self.tabs.tabs() if self.tabs.tab(t,'text')=='Files / Rec.')
        self.route=[self.tab_ids['geo'],self.req_id,self.tab_ids['mech'],self.tab_ids['analysis'],self.tab_ids['library']]
        for i,(t,n) in enumerate(zip(self.route,['Geometry','Setup','Mechanism','Check','Designs'])):
            self.tabs.insert(i,t);self.tabs.tab(t,text=f'{i+1} {n}')
        self.tabs.hide(self.tab_ids['effort']);self.tabs.hide(self.opt_id);self.tabs.hide(self.files_id)
        side=self.tabs.master;guide=ttk.Frame(side,padding=(6,5));guide.pack(fill='x',before=self.tabs)
        self.guide_title=tk.StringVar();self.guide_text=tk.StringVar();ttk.Label(guide,textvariable=self.guide_title,font=('Segoe UI',11,'bold')).pack(anchor='w');ttk.Label(guide,textvariable=self.guide_text,wraplength=430,justify='left').pack(anchor='w',pady=(2,4))
        f=self.row(guide);self.button(f,'Back',lambda:self.navigate(-1),'Previous design step').pack(side='left');self.next_btn=self.button(f,'Next',lambda:self.navigate(1),'Next design step');self.next_btn.pack(side='right');self.button(f,'More…',self.advanced_menu,'Files, recording and legacy advanced tools').pack(side='right',padx=4)
        self.tabs.bind('<<NotebookTabChanged>>',lambda e:self.update_guide(),add='+')
        # Remove duplicates and excessive prose from legacy mechanism/geometry/library tabs.
        self.prune(self.mech,('Snap to aerobody','Drag joints (closed pose only)','Show links and joints','Configure collision planes','Ground pivots are square markers','Link dimensions [mm]:'))
        self.prune(self.geo,('Show all','Hide all','Configure collision planes','Mark as closed','Visible'))
        self.prune(self.library,('Snap optimized point','Minimum clearance [mm]','Refinement rejects every trial','Ranking is screening only'))
        # Keep region/preset functions accessible in Setup, not duplicated on geometry/mechanism pages.
        self.move_legacy_boundaries()
        for child in self.mech.winfo_children():
            if isinstance(child,ttk.Label) and str(child.cget('textvariable'))==str(self.lengths):child.pack_forget()
        self.joint_table.configure(height=len(JOINTS[self.mode.get()]));self.refresh();self.update_guide()
        if self.mechanism is None:self.tabs.select(self.route[0])
        else:self.tabs.select(self.route[2])
    def prune(self,parent,prefixes):
        for w in parent.winfo_children():
            try:label=str(w.cget('text'))
            except tk.TclError:label=''
            if any(label.startswith(x) for x in prefixes):w.pack_forget();continue
            if isinstance(w,ttk.Frame):
                self.prune(w,prefixes)
                if not any(c.winfo_manager() for c in w.winfo_children()):w.pack_forget()
    def move_legacy_boundaries(self):
        # Tk widgets cannot be reparented; hide duplicated legacy sections and recreate one setup section.
        for parent in (self.geo,self.mech):
            hidden=False
            for w in parent.winfo_children():
                if isinstance(w,ttk.Label):
                    txt=str(w.cget('text'))
                    if 'Closed mounting region' in txt:hidden=True
                    if 'Reusable geometry presets' in txt:hidden=False
                if hidden:w.pack_forget()
        legacy=ttk.Frame(self.setup_pages,padding=6);self.setup_pages.add(legacy,text='Legacy');self.build_boundary_controls(legacy,'Legacy placement polygons')
        self.build_boundary_preset_controls(legacy)
        # Legacy polygon picking was tied to two tabs. The setup page is now also allowed.
    def build_global_drive(self,parent):
        self.compact_widgets=[]
        f=self.row(parent);self.compact_widgets.append(f)
        self.compact_play=self.button(f,'Play',lambda:self.toggle_play(),'Play or pause the current mechanism');self.compact_play.pack(side='left')
        for label,cmd,tip in [('Reset 0°',self.reset,'Return to closed position'),('Open',self.open_pose,'Go to operating endpoint'),('Manual…',self.manual_tools,'Enter a TAB angle or open free-motion controls'),('Motion settings…',self.motion_settings,'Single opening range for slider, scan and playback')]:self.button(f,label,cmd,tip).pack(side='left',padx=2)
        self.wrap_control_row(f)
        self.input_widget=self.slider(parent,'TAB angle [°]',self.angle,*self.manual_limits);self.compact_widgets.append(self.input_widget.master)
        f=self.row(parent);self.compact_widgets.append(f)
        for label,cmd,tip in [('Measure',self.start_measure,'Pick two points'),('Clear measures',self.clear_measure,'Remove measurements'),('Fit',self.fit,'Fit visible geometry'),('Display…',self.display_tools,'Show labels, links, paths and regions'),('Playback…',self.playback_tools,'Speed, loop and safe-only mode')]:self.button(f,label,cmd,tip).pack(side='left',padx=2)
        self.wrap_control_row(f)
        self.compact_status=tk.StringVar(value='');f=self.row(parent);self.compact_widgets.append(f);ttk.Label(f,textvariable=self.compact_status,wraplength=570).pack(anchor='w')
    def sync_motion(self):
        end=float(self.c19['direction'])*float(self.c19['target']);lo,hi=min(0,end),max(0,end)
        self.c19['max_angle']=self.c19['target'];self.lo.set(str(lo));self.hi.set(str(hi));self.target.set(str(abs(end)))
        self.manual_limits=(lo,hi);self.drive_lo.set(str(lo));self.drive_hi.set(str(hi));self.input_widget.configure(from_=lo,to=hi);self.angle.set(float(np.clip(self.angle.get(),lo,hi)))
        self.drive_limit_label.set(f'Operating range: {lo:g}° to {hi:g}°')
        if hasattr(self,'fields19'):
            for k in ('target','max_angle','direction'):self.fields19[k].set(str(self.c19[k]))
    def motion_settings(self):
        w=tk.Toplevel(self.root);w.title('Motion settings');w.transient(self.root)
        self.note(w,'One operating path: closed (0°) to the chosen opening angle. This controls the slider, playback and collision scan.')
        angle=tk.StringVar(value=str(self.c19['target']));direction=tk.StringVar(value='CCW' if self.c19['direction']>0 else 'CW');step=tk.StringVar(value=self.step.get())
        for label,var in [('Opening angle [°]',angle),('Scan step [°]',step)]:
            f=self.row(w);ttk.Label(f,text=label,width=22).pack(side='left');ttk.Entry(f,textvariable=var,width=10).pack(side='left')
        f=self.row(w);ttk.Label(f,text='Opening direction',width=22).pack(side='left');ttk.Combobox(f,textvariable=direction,values=['CCW','CW'],state='readonly',width=9).pack(side='left')
        self.note(w,'Direction is measured in the internal drawing; flipping an axis reverses its apparent rotation.')
        def apply():
            try:
                a,h=float(angle.get()),float(step.get())
                if not 0<a<=180 or not .1<=h<=10:raise ValueError('Angle: 0–180°; scan step: 0.1–10°.')
                if self.c19.get('access_hard') and a<90:raise ValueError('Disable the hard 90° access constraint before selecting a smaller opening.')
                self.c19.update(target=a,max_angle=a,direction=1 if direction.get()=='CCW' else -1);self.step.set(str(h));self.sync_motion();self.changed19();self.update_traces();w.destroy();self.status.set('Motion settings applied; run a fresh scan.')
            except ValueError as e:messagebox.showerror('Invalid range',str(e),parent=w)
        ttk.Button(w,text='Apply',command=apply).pack(pady=8)
    def edit_drive_limits(self):self.motion_settings()
    def edit_scan_range(self):self.motion_settings()
    def open_pose(self):
        self.stop_play()
        if self.mechanism:self.edit.set(False);self.drive.set('Mechanism');super().open_pose()
        else:self.status.set('Create a mechanism first.')
    def reset(self):
        self.stop_play();super().reset()
    def build_analysis(self):
        p=self.analysis;self.heading(p,'Validate the opening path');self.note(p,'Run a collision scan before saving a candidate. Use First failure to inspect the limiting pose. All distances below are full-size mm.')
        f=self.row(p);self.button(f,'Run scan',self.run_scan,'Evaluate the operating range').pack(side='left');self.button(f,'First failure',self.jump_failure,'Inspect first failing pose').pack(side='left',padx=4);self.button(f,'Clear scan',self.invalidate,'Clear results without deleting geometry').pack(side='left')
        self.heading(p,'Collision settings')
        for label,var in [('Global default clearance [mm]',self.threshold),('Link half-width [mm]',self.link_half_width),('Obstacle half-width [mm]',self.obstacle_half_width),('Joint relief [mm]',self.joint_relief_radius)]:
            f=self.row(p);ttk.Label(f,text=label,width=27).pack(side='left');ttk.Entry(f,textvariable=var,width=9).pack(side='left')
        self.note(p,'Global default clearance is 25.4 mm (1 in). Pair overrides replace it and can be lower or higher. All reported gaps are surface-to-surface between the configured envelopes. Link half-width buffers link centre-lines by half the member thickness; obstacle half-width buffers imported obstacle/TAB outlines. Leave a width at 0 when the CAD curve already represents the physical surface. Joint relief is a local pin allowance only; centreline crossings still fail. Ground-mounted links ignore chassis/internal supports by default. A zero pair clearance still rejects physical intersection. Roll cage keeps its separate 20 mm grace envelope; pivot spacing remains a separate setting.')
        f=self.row(p);self.button(f,'Pair clearances…',self.edit_pair_clearances,'Override clearance rules').pack(side='left');self.button(f,'Apply',self.settings_changed,'Validate settings').pack(side='left',padx=4)
        self.check(p,'Include unassigned curves',self.unassigned,self.settings_changed,'Include geometry not classified yet').pack(anchor='w');self.check(p,'Allow closed TAB/BAB seam',self.seam,self.settings_changed,'Closed contact only').pack(anchor='w')
        f=self.row(p);self.button(f,'Mark as closed',self.mark_closed,'Accept existing closed contacts').pack(side='left');self.button(f,'Clear allowance',self.clear_closed,'Remove closed contact allowance').pack(side='left',padx=3)
        self.heading(p,'Scan results');self.scan_summary=tk.StringVar(value='Not scanned');ttk.Label(p,textvariable=self.scan_summary,font=('Segoe UI',10,'bold'),wraplength=420).pack(anchor='w')
        self.scan_table=ttk.Treeview(p,columns=('metric','value'),show='headings',height=13);self.scan_table.heading('metric',text='Metric');self.scan_table.heading('value',text='Result');self.scan_table.column('metric',width=160);self.scan_table.column('value',width=190);self.scan_table.pack(fill='x',pady=4)
        self.button(p,'Detailed diagnostics…',self.diagnostics_window,'Inspect full scan details and critical pairs').pack(anchor='w')
    def display_tools(self):
        w=tk.Toplevel(self.root);w.title('Display & inspection');w.transient(self.root)
        for label,var,cmd in [('Links',self.show_links,self.refresh),('Live collision check',self.live,self.refresh),('UCA reference',self.show_uca,self.refresh),('Interior / TAB attachment / plane regions',self.show19,self.refresh),('Legacy boundaries',self.show_boundary,self.refresh),('Failed samples',self.show_fail_samples,self.refresh)]:self.check(w,label,var,cmd,label).pack(anchor='w',padx=8)
        self.button(w,'Bodies / legend…',self.open_body_visibility,'Show or hide geometry and legend').pack(anchor='w',padx=8)
        self.heading(w,'Paths')
        for key,v in self.trace.items():self.check(w,key,v,self.update_traces,'Show sampled path').pack(anchor='w',padx=8)
        f=self.row(w);self.button(f,'Clear paths',self.hide_paths,'Hide paths only').pack(side='left');self.button(f,'Pick TAB endpoints',lambda:(self.tabs.select(self.tab_ids['analysis']),self.start_track()),'Pick two points on TAB').pack(side='left');self.button(f,'Auto endpoints',self.auto_track,'Reset endpoints').pack(side='left')
        self.button(w,'Undo last measurement',self.undo_measure,'Remove most recent measurement').pack(anchor='w',padx=8,pady=4)
        return w
    def playback_tools(self):
        w=tk.Toplevel(self.root);w.title('Playback settings');w.transient(self.root);f=self.row(w);ttk.Label(f,text='Speed [°/s]').pack(side='left');ttk.Entry(f,textvariable=self.play_speed,width=7).pack(side='left')
        self.check(w,'Loop open / close',self.play_loop,lambda:None,'Repeat motion').pack(anchor='w');self.check(w,'Validated safe range only',self.play_safe,lambda:None,'Requires a fresh scan').pack(anchor='w');self.note(w,'Normal preview stops on a detected live collision or unreachable pose; it is not a validated scan.')
    def advanced_menu(self):
        menu=tk.Menu(self.root,tearoff=False)
        for label,t in [('Files and recording',self.files_id),('Legacy effort tools',self.tab_ids['effort']),('Existing V19 optimizer (unchanged)',self.opt_id)]:menu.add_command(label=label,command=lambda t=t:(self.tabs.add(t),self.tabs.select(t)))
        menu.add_command(label='Expanded comparison',command=self.comparison);menu.tk_popup(self.root.winfo_pointerx(),self.root.winfo_pointery())
    def navigate(self,d):
        t=self.tabs.select();i=self.route.index(t) if t in self.route else 0
        if d>0 and i==0 and not all(any(self.assignment[k]==g for k in self.curves) for g in ('TAB','BAB')):return self.status.set('Assign at least one TAB and BAB curve before continuing.')
        if d>0 and i==1 and not self.apply19():return
        if d>0 and i==2 and not self.mechanism:return self.status.set('Create or load a mechanism before checking motion.')
        if d>0 and i==3 and not self.scan_result:return self.status.set('Run a scan before moving to candidate comparison.')
        self.tabs.select(self.route[max(0,min(len(self.route)-1,i+d))])
    def update_guide(self):
        if not hasattr(self,'guide_title'):return
        t=self.tabs.select();i=self.route.index(t) if t in self.route else -1
        hints=[('Classify the section','Load a preset or assign the TAB and BAB curves. Keep other geometry separate.'),('Set the design requirements','Verify vehicle origin, confirm clevises, then define mounting regions and exclusions. Apply before creating the hinge.'),('Create a mechanism','Choose a topology, pick the closed-position joints, then drag to refine. Use Motion settings below the graph.'),('Check the motion','Run a scan, inspect the first failure, then adjust joints or constraints. A clear current pose does not validate the path.'),('Compare and save','Save promising candidates and open the expanded comparison. Rescan outdated designs.')]
        if i<0:self.guide_title.set('Advanced tools');self.guide_text.set('Return to any numbered step to continue.');self.next_btn.configure(state='disabled');return
        self.guide_title.set(f'Step {i+1} of 5 — {hints[i][0]}');self.guide_text.set(hints[i][1]);self.next_btn.configure(state='disabled' if i==4 else 'normal')
    def tab_changed(self,*a):
        super().tab_changed(*a);self.update_guide()
        if hasattr(self,'route') and self.tabs.select() in self.route:
            for t in (self.tab_ids['effort'],self.opt_id,self.files_id):
                if self.tabs.tab(t,'state')!='hidden':self.tabs.hide(t)
    def update_joint_table(self):
        super().update_joint_table()
        if hasattr(self,'joint_table'):self.joint_table.configure(height=len(JOINTS[self.mode.get()]))
    def refresh(self,*a):
        super().refresh(*a)
        if not self._v19ready:return
        c=hinge_side_config(self.c19,self.mechanism)
        if hasattr(self,'uca_side_text'):self.uca_side_text.set('Active UCA: '+('left (+Y)' if c['side']>0 else 'right (−Y)')+(' — verify origin' if not c['calibrated'] else ''))
        if hasattr(self,'compact_status'):
            self.compact_status.set(self.compact_pose.get()+' | '+self.quick_collision.get()+(' | '+self.rib_contact.get() if hasattr(self,'rib_contact') and any(r.get('enabled',True) for r in self.c19.get('ribs',[])) else ''))
        self.update_scan_summary()
    def load_design(self):
        self._candidate_load_ok=False
        super().load_design()
        if not self._candidate_load_ok:return
        self.sync_motion();self.invalidate();self.update_traces();self.refresh()
        self.save_state();self.status.set('Loaded '+self.active_design+' — run a fresh scan before comparing.')
    def apply_snapshot(self,p):
        super().apply_snapshot(p);self.sync_motion();self.invalidate();self.refresh()
    def manual_tools(self):
        w=tk.Toplevel(self.root);w.title('Manual angle / free motion');w.transient(self.root)
        v=tk.StringVar(value=f'{self.angle.get():g}');f=self.row(w);ttk.Label(f,text='TAB angle [°]').pack(side='left');ttk.Entry(f,textvariable=v,width=10).pack(side='left')
        def go():
            try:
                a=float(v.get())
                if not self.mechanism or not self.manual_limits[0]<=a<=self.manual_limits[1]:raise ValueError('Create a mechanism and enter an angle inside the operating range.')
                if self.mechanism.solve_tab(a) is None:raise ValueError('This angle is not reachable on the closed-connected branch.')
                self.stop_play();self.edit.set(False);self.drive.set('Mechanism');self.angle.set(a);self.refresh();w.destroy()
            except ValueError as e:messagebox.showerror('Angle',str(e),parent=w)
        self.button(w,'Go to angle',go,'Set exact mechanism angle').pack(anchor='w',padx=6)
        self.button(w,'Free TAB translation / rotation…',lambda:(w.destroy(),self.open_manual_axes()),'Independent motion preview').pack(anchor='w',padx=6,pady=4)
        self.button(w,'Return to mechanism',lambda:(w.destroy(),self.set_drive('Mechanism')),'Resume mechanism driving').pack(anchor='w',padx=6,pady=4)
    def draw19(self,key):
        self.show19.set(True);super().draw19(key)
    def auto_interior(self):
        super().auto_interior();self.show19.set(True);self.refresh()
    def apply19(self):
        ok=super().apply19()
        if ok and self.c19.get('mount'):self.show19.set(True);self.refresh()
        return ok
    def invalidate(self):
        super().invalidate();self.update_scan_summary()
    def update_scan_summary(self):
        if not hasattr(self,'scan_table'):return
        r=self.scan_result
        if getattr(self,'_summary_result',object()) is r:return
        self._summary_result=r
        if not r:
            self.scan_summary.set('Not scanned / results outdated');vals=[]
        else:
            b=r['best'];m=r.get('v19_metrics',{});fails=[x['first'] for x in r['branches'] if x.get('first')];first=min(fails,key=lambda x:abs(x['angle'])) if fails else None
            self.scan_summary.set('PASS — sampled motion' if full_range_feasible(r) else 'FAIL / incomplete motion')
            fmt=lambda x,unit:'Unavailable' if x is None else f'{x:.2f} {unit}'
            vals=[('Safe opening',fmt(b.get('safe'),'°')),('First collision',fmt(first['angle'],'°') if first else 'None sampled'),('Clearance margin',fmt(r.get('clearance_margin'),'mm')),('UCA margin at 90°',fmt(m.get('access'),'mm')),('Inboard shift needed',fmt(m.get('access_shortfall'),'mm')),('TAB seam edge Z at 90°',fmt(m.get('edge_z'),'mm')),('Lowest TAB Z at 90°',fmt(m.get('tab_low_z'),'mm')),('BAB rim Z',fmt(m.get('bab_rim_z'),'mm')),('Additional lift needed',fmt(m.get('elevation_shortfall'),'mm')),('Rib minimum clearance',fmt(m.get('rib_clearance'),'mm')),('Service gap',fmt(m.get('gap'),'mm')),('Cage intrusion',fmt(m.get('intrusion'),'mm')),('Transmission angle',fmt(b.get('quality'),'°'))]
        self.scan_table.delete(*self.scan_table.get_children())
        for item in vals:self.scan_table.insert('','end',values=item)
    def diagnostics_window(self):
        w=tk.Toplevel(self.root);w.title('Detailed collision diagnostics');w.geometry('680x460');t=tk.Text(w,wrap='word');t.pack(fill='both',expand=True);t.insert('end',self.collision_label.get());t.configure(state='disabled')
    def jump_failure(self):
        if not self.scan_result:return self.status.set('Run a current scan first.')
        if self.scan_result['settings']!=self.settings_safe():return self.status.set('Settings changed. Run a new scan.')
        if not any(b.get('first') for b in self.scan_result['branches']):
            stopped=[b for b in self.scan_result['branches'] if b.get('stopped')]
            if stopped:
                b=min(stopped,key=lambda b:abs(b['reach']));self.stop_play();self.drive.set('Mechanism');self.edit.set(False);self.angle.set(b['reach']);self.refresh();return self.status.set(f'Closure/reversal limit after {b["reach"]:.2f}°; showing last reachable sampled pose.')
        self.stop_play();super().jump_failure()


def prepare_v21(folder):
    """Migrate local drawing-space data; preserve real-mm design requirements."""
    folder=Path(folder); h=hashlib.sha256((folder/'TAB_Hinge_Section.csv').read_bytes()).hexdigest()
    def read(p):return json.loads(p.read_text(encoding='utf-8'))
    def put(name,obj):
        p=folder/name
        if not p.exists():App.write_json(p,obj)
    def scale_points(p,f):return (np.asarray(p,float)*f).tolist() if p is not None else None
    def req(c,f):
        c=copy.deepcopy(c)
        c['offset']=[0.,BAB_GROUND_CLEARANCE];c['calibrated']=False;c['access_hard']=False
        for k in ('interior','cage_envelope'):
            if k in c:c[k]=scale_points(c[k],f)
        for r in c.get('regions',[]):r['points']=scale_points(r['points'],f)
        return c
    def local(o,f):
        o=copy.deepcopy(o)
        for k in ('boundary','exclusion','pivot','track_points','fourbar','origin_csv_mm'):
            if k in o:o[k]=scale_points(o[k],f)
        if o.get('mechanism'):o['mechanism']['points']={k:scale_points(v,f) for k,v in o['mechanism']['points'].items()}
        if 'v19_requirements' in o:o['v19_requirements']=req(o['v19_requirements'],f)
        if 'effort_inputs' in o:
            for i in (1,2):
                if len(o['effort_inputs'])>i and o['effort_inputs'][i]:o['effort_inputs'][i]=str(float(o['effort_inputs'][i])*f)
        o.update(scale=SCALE,closed_groups=[],closed_signature=None)
        return o
    old=None; ver=None
    for v in ('20','19','18','17','16','15','14','13','12','11','10','9','8','7_1','7'):
        p=folder/f'TAB_Hinge_Groups_V{v}.json'
        if p.exists():
            q=read(p)
            if q.get('geometry_hash')==h and float(q.get('scale',0))>0:old=q;ver=v;break
    f=SCALE/float(old['scale']) if old else SCALE
    if old:
        put('TAB_Hinge_Groups_V21.json',local(old,f))
        config=folder/f'TAB_Hinge_V{ver}_Settings.json'
        if config.exists():put('TAB_Hinge_V21_Settings.json',req(read(config),f))
    for kind in ('Geometry','Boundary'):
        p=folder/f'TAB_Hinge_{kind}_Presets.json'
        if p.exists():
            presets={k:local(v,SCALE/float(v['scale'])) for k,v in read(p).get('presets',{}).items() if v.get('geometry_hash')==h and float(v.get('scale',0))>0}
            put(f'TAB_Hinge_{kind}_Presets_V21.json',{'presets':presets})
    # Candidate files without an exact source snapshot are kept in the original library only.
    if old:
        p=folder/f'TAB_Hinge_Designs_V{ver}.json'
        if p.exists():
            ds=[]
            for d in read(p).get('designs',[]):
                snap=d.get('geometry_snapshot')
                if not snap or snap.get('geometry_hash')!=h or float(snap.get('scale',0))<=0:continue
                ratio=SCALE/float(snap['scale']);d=copy.deepcopy(d);d['points']={k:scale_points(v,ratio) for k,v in d['points'].items()};d['geometry_snapshot']=local(snap,ratio)
                st=d['metrics']['settings']
                for k in ('boundary','exclusion'):
                    if k in st:st[k]=scale_points(st[k],ratio)
                if st.get('v19'):st['v19']=req(st['v19'],ratio)
                st['closed_groups']=[];d['signature']='SCALE_CHANGED_RESCAN';d['name']+=' [rescan after scaling]';ds.append(d)
            put('TAB_Hinge_Designs_V21.json',{'designs':ds})

class ViewerV21(ViewerV20):
    def __init__(self,root,folder=None):
        folder=Path(folder or Path(__file__).resolve().parent)
        prepare_v21(folder)
        super().__init__(root,folder)
        self.fit()
        self.status.set('Full-size preview ×2, BAB floor +77 mm. Verify CATIA scale and origin in Setup before using suspension metrics.')



def prepare_v22(folder):
    folder=Path(folder);prepare_v21(folder)
    def fix_config(c):
        if not isinstance(c,dict):return c
        c['access_model']='hinge-edge-90-v22'
        if not c.get('calibrated') or abs(float(c.get('offset',[0,0])[1]))<1e-8:
            c['offset']=[float(c.get('offset',[0,0])[0]),BAB_GROUND_CLEARANCE];c['signs'][1]=1;c['calibrated']=False;c['access_hard']=False
        return c
    def fix_snapshot(o):
        if isinstance(o.get('v19_requirements'),dict):
            c=fix_config(o['v19_requirements'])
            if not c.get('interior') and o.get('boundary') and o.get('restrict'):c['interior']=o['boundary'];c['mount']=True
        if 'scan_ui' in o:o['scan_ui']['snap_refine']=False
        return o
    pairs=[('TAB_Hinge_Groups_V21.json','TAB_Hinge_Groups_V22.json'),('TAB_Hinge_V21_Settings.json','TAB_Hinge_V22_Settings.json'),('TAB_Hinge_Designs_V21.json','TAB_Hinge_Designs_V22.json'),('TAB_Hinge_Geometry_Presets_V21.json','TAB_Hinge_Geometry_Presets_V22.json'),('TAB_Hinge_Boundary_Presets_V21.json','TAB_Hinge_Boundary_Presets_V22.json')]
    for old,new in pairs:
        a,b=folder/old,folder/new
        if not a.exists() or b.exists():continue
        o=json.loads(a.read_text(encoding='utf-8'))
        if 'Settings' in old:fix_config(o)
        elif 'Designs' in old:
            for d in o.get('designs',[]):
                d['signature']='V22_RESCAN_REQUIRED'
                if d.get('geometry_snapshot'):fix_snapshot(d['geometry_snapshot'])
                st=d.get('metrics',{}).get('settings',{})
                if st.get('v19'):fix_config(st['v19'])
                d.get('metrics',{}).pop('score19',None)
                v=d.get('metrics',{}).get('v19_metrics',{});v.update(access=None,access_shortfall=None,edge_z=None)
        elif 'Presets' in old:
            for item in o.get('presets',{}).values():fix_snapshot(item)
        else:fix_snapshot(o)
        App.write_json(b,o)

class ViewerV22(ViewerV20):
    def __init__(self,root,folder=None):
        folder=Path(folder or Path(__file__).resolve().parent);prepare_v22(folder)
        super().__init__(root,folder)
        self.snap.set(False);self.snap_refine.set(False)
        for row in self.library.winfo_children():
            if isinstance(row,ttk.Frame) and any(isinstance(w,ttk.Label) and str(w.cget('text')).startswith('Global default clearance [mm]') for w in row.winfo_children()):row.pack_forget()
        if not self.c19.get('interior') and self.boundary and self.restrict.get():
            self.c19.update(interior=copy.deepcopy(self.boundary),mount=True);self.sync_fields()
        # Existing V21 offsets may put the floor at zero. Use the classified BAB floor if the nominal datum is still provisional.
        if not self.c19.get('calibrated') and abs(self.c19['offset'][1]-BAB_GROUND_CLEARANCE)<1e-7:
            bab=[p for k,p in self.curves.items() if self.assignment[k]=='BAB']
            if bab:self.c19['offset'][1]=BAB_GROUND_CLEARANCE-float(np.vstack(bab)[:,1].min());self.sync_fields();self.apply_axes();self.update_joint_table()
        self.root.title('Blue Sky Solar | TAB hinge V22 — interior and service access')
        self.fit();self.status.set('V22: one interior, TAB-only attachment band; UCA edge objective at 90°. Confirm scale and floor datum in Setup.')

def prepare_v23(folder):
    folder=Path(folder);prepare_v22(folder)
    for stem in ('TAB_Hinge_Groups_V','TAB_Hinge_Designs_V','TAB_Hinge_Geometry_Presets_V','TAB_Hinge_Boundary_Presets_V'):
        old,new=(folder/f'{stem}{v}.json' for v in (22,23))
        if not old.exists() or new.exists():continue
        data=json.loads(old.read_text(encoding='utf-8'))
        if 'Designs' in stem:
            for d in data.get('designs',[]):
                d['signature']='V23_COLLISION_RESCAN_REQUIRED';d.get('metrics',{}).pop('score19',None)
        App.write_json(new,data)
    old,new=(folder/f'TAB_Hinge_V{v}_Settings.json' for v in (22,23))
    if old.exists() and not new.exists():App.write_json(new,json.loads(old.read_text(encoding='utf-8')))


def refine_eight(m,s,geo,k,step,progress=lambda *a:None,cancel=None):
    """Pure worker. Invalid candidates cannot interrupt the other trials."""
    eng=Engine19(geo); reasons=[]; errors=[]; winner=None; best=None; original=None
    def score(r):
        b=r['best'];return (min(s['target'],b['safe']),r.get('score19') or 0.,r.get('clearance_margin') if r.get('clearance_margin') is not None else -math.inf,b.get('quality') or 0.)
    def evaluate(p):
        try:
            candidate=Mechanism(m.mode,p);result=eng.evaluate(candidate,s)
            if full_range_feasible(result):return candidate,result
            fails=[b['first'] for b in result['branches'] if b.get('first')]
            reason=', '.join(min(fails,key=lambda f:abs(f['angle']))['groups']) if fails else 'Unreachable or requirement failed'
            reasons.append(reason);return candidate,result
        except ValueError as exc:reasons.append(str(exc));return None,None
        except Exception as exc:
            import traceback
            errors.append(traceback.format_exc());reasons.append(f'{type(exc).__name__}: {exc}');return None,None
    _,original=evaluate(m.serial())
    if full_range_feasible(original):winner=m;best=original
    baseline_reasons=len(reasons)
    for i,(dx,dy) in enumerate(((-1,0),(1,0),(0,-1),(0,1),(-1,-1),(-1,1),(1,-1),(1,1)),1):
        if cancel is not None and cancel.is_set():return None,None,reasons,errors,True
        progress(i,8);p=m.serial();p[k]=(m.p[k]+step*np.array([dx,dy])).tolist();candidate,result=evaluate(p)
        if full_range_feasible(result) and (best is None or score(result)>score(best)):winner,best=candidate,result
    return (None if winner is m else winner),best,reasons[baseline_reasons:],errors,False

def prepare_v24(folder):
    folder=Path(folder);prepare_v23(folder)
    for stem in ('TAB_Hinge_Groups_V','TAB_Hinge_Designs_V','TAB_Hinge_Geometry_Presets_V','TAB_Hinge_Boundary_Presets_V'):
        old,new=(folder/f'{stem}{v}.json' for v in (23,24))
        if old.exists() and not new.exists():
            data=json.loads(old.read_text(encoding='utf-8'))
            if 'Designs' in stem:
                for d in data.get('designs',[]):
                    d['signature']='V24_RESCAN_REQUIRED';d.get('metrics',{}).pop('score19',None)
            App.write_json(new,data)
    old,new=(folder/f'TAB_Hinge_V{v}_Settings.json' for v in (23,24))
    if old.exists() and not new.exists():App.write_json(new,json.loads(old.read_text(encoding='utf-8')))


def prepare_v25(folder):
    folder=Path(folder);prepare_v24(folder)
    for stem in ('TAB_Hinge_Groups_V','TAB_Hinge_Designs_V','TAB_Hinge_Geometry_Presets_V','TAB_Hinge_Boundary_Presets_V','TAB_Hinge_Label_Layout_V'):
        old,new=(folder/f'{stem}{v}.json' for v in (24,25))
        if old.exists() and not new.exists():
            data=json.loads(old.read_text(encoding='utf-8'))
            if 'Designs' in stem:
                for d in data.get('designs',[]):
                    d['signature']='V25_COLLISION_RESCAN_REQUIRED';d.get('metrics',{}).pop('score19',None)
            App.write_json(new,data)
    old,new=(folder/f'TAB_Hinge_V{v}_Settings.json' for v in (24,25))
    if old.exists() and not new.exists():App.write_json(new,json.loads(old.read_text(encoding='utf-8')))

def prepare_v26(folder):
    folder=Path(folder);prepare_v25(folder)
    for stem in ('TAB_Hinge_Groups_V','TAB_Hinge_Designs_V','TAB_Hinge_Geometry_Presets_V','TAB_Hinge_Boundary_Presets_V','TAB_Hinge_Label_Layout_V'):
        old,new=(folder/f'{stem}{v}.json' for v in (25,26))
        if old.exists() and not new.exists():
            data=json.loads(old.read_text(encoding='utf-8'))
            if 'Designs' in stem:
                for d in data.get('designs',[]):
                    d['signature']='V26_COLLISION_RESCAN_REQUIRED';d.get('metrics',{}).pop('score19',None)
            App.write_json(new,data)
    old,new=(folder/f'TAB_Hinge_V{v}_Settings.json' for v in (25,26))
    if old.exists() and not new.exists():App.write_json(new,json.loads(old.read_text(encoding='utf-8')))

def prepare_v27(folder):
    folder=Path(folder);prepare_v26(folder)
    for stem in ('TAB_Hinge_Groups_V','TAB_Hinge_Designs_V','TAB_Hinge_Geometry_Presets_V','TAB_Hinge_Boundary_Presets_V','TAB_Hinge_Label_Layout_V'):
        old,new=(folder/f'{stem}{v}.json' for v in (26,27))
        if old.exists() and not new.exists():
            data=json.loads(old.read_text(encoding='utf-8'))
            if 'Designs' in stem:
                for d in data.get('designs',[]):
                    d['signature']='V27_RESCAN_REQUIRED';d.get('metrics',{}).pop('score19',None)
            App.write_json(new,data)
    old,new=(folder/f'TAB_Hinge_V{v}_Settings.json' for v in (26,27))
    if old.exists() and not new.exists():
        data=json.loads(old.read_text(encoding='utf-8'));upgrade27(data);App.write_json(new,data)

def prepare_v28(folder):
    folder=Path(folder);prepare_v27(folder)
    for stem in ('TAB_Hinge_Groups_V','TAB_Hinge_Designs_V','TAB_Hinge_Geometry_Presets_V','TAB_Hinge_Boundary_Presets_V','TAB_Hinge_Label_Layout_V'):
        old,new=(folder/f'{stem}{v}.json' for v in (27,28))
        if old.exists() and not new.exists():
            data=json.loads(old.read_text(encoding='utf-8'))
            if 'Designs' in stem:
                for d in data.get('designs',[]):
                    d['signature']='V28_RIB_RESCAN_REQUIRED';d.get('metrics',{}).pop('score19',None)
            App.write_json(new,data)
    old,new=(folder/f'TAB_Hinge_V{v}_Settings.json' for v in (27,28))
    if old.exists() and not new.exists():App.write_json(new,json.loads(old.read_text(encoding='utf-8')))

def prepare_v29(folder):
    folder=Path(folder);prepare_v28(folder)
    for stem in ('TAB_Hinge_Groups_V','TAB_Hinge_Designs_V','TAB_Hinge_Geometry_Presets_V','TAB_Hinge_Boundary_Presets_V','TAB_Hinge_Label_Layout_V'):
        old,new=(folder/f'{stem}{v}.json' for v in (28,29))
        if old.exists() and not new.exists():App.write_json(new,json.loads(old.read_text(encoding='utf-8')))
    old,new=(folder/f'TAB_Hinge_V{v}_Settings.json' for v in (28,29))
    if old.exists() and not new.exists():App.write_json(new,json.loads(old.read_text(encoding='utf-8')))


def prepare_v30(folder):
    folder=Path(folder);prepare_v29(folder)
    for stem in ('TAB_Hinge_Groups_V','TAB_Hinge_Designs_V','TAB_Hinge_Geometry_Presets_V','TAB_Hinge_Boundary_Presets_V','TAB_Hinge_Label_Layout_V'):
        old,new=(folder/f'{stem}{v}.json' for v in (29,30))
        if old.exists() and not new.exists():
            data=json.loads(old.read_text(encoding='utf-8'))
            if 'Designs' in stem:
                for d in data.get('designs',[]):
                    d['signature']='V30_COLLISION_RESCAN_REQUIRED';d.get('metrics',{}).pop('score19',None)
            App.write_json(new,data)
    old,new=(folder/f'TAB_Hinge_V{v}_Settings.json' for v in (29,30))
    if old.exists() and not new.exists():App.write_json(new,upgrade27(json.loads(old.read_text(encoding='utf-8'))))


def contact_planes(key,s,m=None):
    """Assigned planes and actual rule scope, not a physical depth measurement."""
    a,b=key.split(' vs ',1);mode=m.mode if m else s.get('mode19','4-bar')
    planes=normalized_planes(mode,s.get('planes'))
    def assigned(obj):
        if obj.startswith('Joint '):return plane_names(', '.join(joint_planes(mode,obj[6:],s)))
        if obj.startswith('Region '):return next((reg['plane'] for reg in s.get('v19',{}).get('regions',[]) if reg['name']==obj[7:]),'ALL')
        if obj=='Rib' or obj.startswith('Rib '):return 'ALL'
        return planes.get(obj,'ALL')
    pa,pb=assigned(a),assigned(b)
    if a.startswith('Joint ') and b.startswith('Joint '):scope='All planes — joint spacing'
    elif 'TAB' in (a,b) and any(obj.startswith('Rib ') for obj in (a,b)):scope='All planes — TAB/rib'
    elif 'TAB' in (a,b) and any(obj.startswith('Link ') for obj in (a,b)):
        scope='Exempt — TAB carrier' if 'Link '+carrier_name(mode) in (a,b) else 'All planes — TAB/link'
    elif ground_support_exempt(mode,a,b,s):scope='Exempt — mounting support projection'
    elif 'Roll cage' in (a,b) and any(obj.startswith('Link ') for obj in (a,b)) and s.get('v19',{}).get('ignore_cage_links',True):scope='Exempt — cage/link'
    else:
        A=set(pa.split(', '));B=set(pb.split(', '));common=B if 'ALL' in A else A if 'ALL' in B else A&B
        scope=', '.join(sorted(common)) if common else 'Separate planes'
    return pa,pb,scope


def failure_rows(hits,values,pairs,s,m):
    rows=[]
    for i,key in enumerate(sorted(hits),1):
        a,b=pairs[key];pts,exact=contact_locations(a,b);pa,pb,scope=contact_planes(key,s,m)
        exact=exact or values[key]<=PIN_CONTACT_TOL
        if not exact:
            pts=[tuple(p.coords[0]) for p in nearest_points(a,b)]
        rows.append(dict(id=i,pair=key,plane_a=pa,plane_b=pb,scope=scope,kind='Contact / overlap' if exact else ('Joint spacing' if key.startswith('Joint ') else 'Low clearance'),gap=values[key],required=required_clearance(key,s),points=[list(p) for p in pts],vehicle_points=[vehicle(p,s.get('v19',DEFAULT19)).tolist() for p in pts]))
    return rows

def pose_contact_report(geo,r,theta,s,m):
    engine=Engine19(geo);engine.mechanism=m
    if m is None:
        class Mode:
            def get(self):return s.get('mode19','4-bar')
        engine.mode=Mode()
    _,hits,values,effective=engine.collision_measure(r,theta,s,m)
    tab=engine.tab_shape(r);ow=float(s.get('obstacle_half_width',0));tab=tab.buffer(ow) if ow else tab
    fixed={k:(g.buffer(ow) if ow else g) for k,g in geo.items() if k!='TAB' and (k!='Unassigned' or s.get('unassigned'))}
    shapes={'TAB':tab,**fixed};links=engine.moving_link_geometries(r,m,s);shapes.update({k:v[1] for k,v in links.items()})
    raw={f'TAB vs {g}':(tab,v) for g,v in fixed.items()}
    for k,(j,shape) in links.items():
        for g,v in fixed.items():raw[f'{k} vs {g}']=(shape,v)
        raw[f'{k} vs TAB']=(shape,tab)
    for i,(k,(_,shape)) in enumerate(links.items()):
        for l,(_,other) in list(links.items())[i+1:]:raw[f'{k} vs {l}']=(shape,other)
    disabled_ribs=set()
    for i,rib in enumerate(s.get('v19',{}).get('ribs',[])):
        key=f'TAB vs Rib {i+1}: {rib.get("name","Mounting bridge")}'
        raw[key]=(tab,Polygon(rib['points']))
        if not rib.get('enabled',True):disabled_ribs.add(key)
    rows=[]
    for key in sorted(set(raw)|set(effective)):
        a,b=key.split(' vs ',1);pair=raw.get(key,effective.get(key));x,y=pair;rg=float(x.distance(y));contact=x.intersects(y) or rg<=1e-7;pts=contact_locations(x,y)[0] if contact else []
        gap=values.get(key);required=required_clearance(key,s) if key in effective else None
        checked=key in effective
        if not checked:
            if key in disabled_ribs:reason='Rib disabled by user'
            elif m and b=='TAB' and a=='Link '+carrier_name(m.mode):reason='Rigid TAB carrier: intentional attachment'
            elif m and ground_support_exempt(m.mode,a,b,s):reason='Ground-mounted link / chassis support projection ignored; TAB/rib and other physical checks retained'
            elif 'Roll cage' in (a,b) and (a.startswith('Link ') or b.startswith('Link ')) and s.get('v19',{}).get('ignore_cage_links',True):reason='Link–roll cage ignored by policy'
            elif abs(theta)<EPS and a=='TAB' and ((b=='BAB' and s.get('seam')) or b in s.get('closed_groups',[])):reason='Closed-pose contact allowance'
            elif not share_plane(s.get('planes',{}),a,b) and not (b=='TAB' and a.startswith('Link ')):reason='Separate planes'
            else:reason='No remaining geometry outside intentional pin zones'
        elif key.startswith('TAB vs Rib '):reason='Fixed mounting rib envelope: TAB only, all planes and poses'
        elif key=='TAB vs Roll cage':reason='Effective roll cage grace envelope'
        elif b=='TAB' and a.startswith('Link '):reason=engine._tab_pin_verdicts.get(key,'Mandatory TAB/link check (all planes)')
        elif contact and values.get(key,0)>1e-7 and not effective[key][0].intersects(effective[key][1]):reason='Raw contact removed by intentional pin relief'
        else:reason='Checked geometry'
        ep=[]
        if checked and (key in hits or effective[key][0].intersects(effective[key][1])):ep=contact_locations(*effective[key])[0]
        pa,pb,scope=contact_planes(key,s,m)
        rows.append(dict(plane_a=pa,plane_b=pb,scope=scope,pair=key,status='FAIL' if key in hits else 'CLEAR' if checked else 'EXEMPT',raw_contact=bool(contact),raw_gap=rg,gap=gap,required=required,reason=reason,raw_points=pts,effective_points=ep,nearest_points=[list(p.coords[0]) for p in nearest_points(*(effective[key] if checked else pair))],raw_wkt=[x.wkt,y.wkt],effective_wkt=[g.wkt for g in effective[key]] if checked else None))
    return rows

def prepare_v31(folder):
    """Create isolated V31 project files and migrate V30 clearance semantics.

    V30 pair rules were lower bounds on a global floor. V31 rules are absolute
    pair clearances. Migration preserves each old effective value before
    switching to replacement semantics. A legacy zero global default becomes
    25.4 mm, per the new project standard; explicit pair zeroes stay zero.
    """
    import shutil
    folder=Path(folder);prepare_v30(folder)
    stems=('TAB_Hinge_Groups_V','TAB_Hinge_Designs_V','TAB_Hinge_Geometry_Presets_V',
           'TAB_Hinge_Boundary_Presets_V','TAB_Hinge_Label_Layout_V','TAB_Hinge_V')
    for stem in stems:
        old=folder/f'{stem}30.json' if stem!='TAB_Hinge_V' else folder/'TAB_Hinge_V30_Settings.json'
        new=folder/f'{stem}31.json' if stem!='TAB_Hinge_V' else folder/'TAB_Hinge_V31_Settings.json'
        if new.exists() or not old.exists():continue
        try:
            if stem=='TAB_Hinge_Groups_V':
                data=json.loads(old.read_text(encoding='utf-8'))
                opts=data.setdefault('scan_ui',{})
                try:old_global=float(opts.get('threshold',0.))
                except (TypeError,ValueError):old_global=0.
                new_global=25.4 if old_global<=1e-12 else old_global
                opts['threshold']=new_global
                rules=data.get('pair_clearances',{})
                if isinstance(rules,dict):
                    for mode,values in rules.items():
                        if not isinstance(values,dict):continue
                        for key,value in list(values.items()):
                            try:number=float(value)
                            except (TypeError,ValueError):continue
                            # Preserve the V30 effective result. TAB/roll-cage
                            # already used a separate grace envelope and ignored
                            # the global floor, so preserve its value unchanged.
                            if key!=clearance_pair_key('TAB','Roll cage'):
                                values[key]=max(old_global,number)
                data['clearance_model']='surface-clearance-pair-overrides-v31'
                App.write_json(new,data)
            elif stem=='TAB_Hinge_Designs_V':
                data=json.loads(old.read_text(encoding='utf-8'))
                for d in data.get('designs',[]):
                    metrics=d.setdefault('metrics',{});saved=metrics.get('settings')
                    if isinstance(saved,dict):
                        try:old_global=float(saved.get('threshold',0.))
                        except (TypeError,ValueError):old_global=0.
                        saved['threshold']=25.4 if old_global<=1e-12 else old_global
                        rules=saved.get('pair_clearances',{})
                        if isinstance(rules,dict):
                            for key,value in list(rules.items()):
                                try:number=float(value)
                                except (TypeError,ValueError):continue
                                if key!=clearance_pair_key('TAB','Roll cage'):
                                    rules[key]=max(old_global,number)
                        saved['clearance_model']='surface-clearance-pair-overrides-v31'
                    d['signature']='V31_CLEARANCE_RESCAN_REQUIRED';metrics.pop('score19',None)
                App.write_json(new,data)
            elif stem=='TAB_Hinge_V':
                data=upgrade27(json.loads(old.read_text(encoding='utf-8')))
                App.write_json(new,data)
            else:
                shutil.copy2(old,new)
        except (OSError,ValueError,TypeError):
            # Do not destroy the previous project if a migration source is malformed.
            raise


class ViewerV30(ViewerV22):
    def __init__(self,root,folder=None):
        folder=Path(folder or Path(__file__).resolve().parent);prepare_v30(folder)
        self._refine_cancel=None
        self._label_offsets={};self._label_drag=None;self._labels_ready=False
        self.label_path=folder/'TAB_Hinge_Label_Layout_V32.json'
        if self.label_path.exists():
            try:self._label_offsets=json.loads(self.label_path.read_text(encoding='utf-8'))
            except (ValueError,OSError):pass
        super().__init__(root,folder)
        self.root.title('Blue Sky Solar | TAB hinge V32.3 — proportional mechanism scaling')
        self._labels_ready=True
        for k,art in self.joint_labels.items():art.set_gid('joint-'+k)
        for i,art in enumerate(self.pool_labels):art.set_gid('pool-'+str(i))
        self._ground_ref=LineCollection([],colors='#888888',linewidths=1.2,linestyles='dashed',zorder=5);self.ax.add_collection(self._ground_ref)
        self.show_ground_ref=tk.BooleanVar(value=True)
        self.contact_artist.set_zorder(80);self.contact_artist.set_markersize(13);self.contact_artist.set_markeredgewidth(2.8)
        self.near_artist.set_zorder(79);self.near_artist.set_markersize(11)
        import matplotlib.patheffects as pe
        self.link_artist.set_zorder(8)
        self.link_artist.set_path_effects([pe.Stroke(linewidth=6.2,foreground='white'),pe.Normal()])
        self.tab_joint_artist.set_markersize(7)
        self.joint_artist.set_markersize(5.5)
        for art in (self.contact_artist,self.near_artist):art.set_path_effects([pe.Stroke(linewidth=4,foreground='white'),pe.Normal()])
        self._inspection_mark,=self.ax.plot([],[],marker='o',ls='none',mfc='none',mec='#7c3aed',mew=2,ms=11,zorder=78,visible=False)
        self._inspection_lines=LineCollection([],colors='#7c3aed',linewidths=2,linestyles='dotted',zorder=77);self.ax.add_collection(self._inspection_lines)
        self._inspection_pair=None
        self._collision_labels=[];self._live_rows=[];self._live_message='Not evaluated';self.show_collision_labels=tk.BooleanVar(value=True)
        self._collision_tables=[self.live_collision_table]
        f=self.row(self.global_plot_panel);self.button(f,'Collisions…',self.collision_window,'Show all current collision pairs and planes').pack(side='left');self.check(f,'Collision labels',self.show_collision_labels,self.refresh,'Show pair and plane labels on graph').pack(side='left',padx=4)
        self.live.set(True);self.invalidate();self.refresh()
        self.status.set('V32: upward initial opening, compact-link objective and proportional scaling. Existing V31 collision rules retained.')
        self.root.report_callback_exception=self.callback_error
    def callback_error(self,typ,value,tb):
        import traceback
        detail=''.join(traceback.format_exception(typ,value,tb));self.log_refine_error(detail)
        self.status.set(f'{typ.__name__}: {value} — see TAB_Hinge_V32_Errors.log')
    def log_refine_error(self,detail):
        try:
            with (self.folder/'TAB_Hinge_V32_Errors.log').open('a',encoding='utf-8') as f:f.write(datetime.now().isoformat()+'\n'+detail+'\n')
        except OSError:print(detail,file=sys.stderr)
    def refine(self):
        if self._refine_cancel is not None:
            self._refine_cancel.set();return self.status.set('Cancelling refinement after current evaluation…')
        if not self.mechanism:return self.status.set('Configure or load a mechanism first.')
        if self._opt is not None:return self.status.set('Cancel global optimization first.')
        try:
            step=float(self.refine_step.get());k=self.selected_joint.get();base=self.mechanism
            if not math.isfinite(step) or step<=0:raise ValueError('Refinement step must be positive (mm).')
            if k not in base.p:raise ValueError('Select a joint of the active mechanism.')
            settings=copy.deepcopy(self.settings());s=dict(settings,step=min(settings['step'],.5));geo=self.collision_geometry();signature=self.signature();serial=base.serial()
            if 'TAB' not in geo:raise ValueError('Assign TAB curves before refinement.')
        except (ValueError,TypeError) as exc:return self.status.set(str(exc))
        self.stop_play();self._refine_cancel=threading.Event();cancel=self._refine_cancel;q=queue.Queue()
        self.status.set(f'Refining {k} — evaluating baseline. Click Try 8 neighbours again to cancel.')
        def worker():
            try:q.put(('done',refine_eight(Mechanism(base.mode,serial),s,geo,k,step,lambda i,n:q.put(('progress',i)),cancel)))
            except Exception:
                import traceback
                q.put(('error',traceback.format_exc()))
        def poll():
            while True:
                try:kind,payload=q.get_nowait()
                except queue.Empty:break
                if kind=='progress':self.status.set(f'Refining {k}: {payload}/8 — click Try 8 neighbours to cancel.');continue
                self._refine_cancel=None
                if kind=='error':self.log_refine_error(payload);return self.status.set('Refinement stopped; details in TAB_Hinge_V32_Errors.log. Geometry unchanged.')
                winner,result,reasons,errors,stopped=payload
                for err in errors:self.log_refine_error(err)
                if stopped:return self.status.set('Refinement cancelled. Geometry unchanged.')
                if self.mechanism is not base or self.signature()!=signature or self.settings_safe()!=settings:return self.status.set('Refinement discarded: mechanism or settings changed during search.')
                if winner is None:
                    self.guidance.set('No feasible improvement. '+('; '.join(dict.fromkeys(reasons)) or 'All feasible trials scored no higher than the baseline.'))
                    return self.status.set(f'No feasible improvement for {k}. Geometry unchanged.'+(' Errors logged.' if errors else ''))
                try:
                    self.install_mechanism(winner);self.step.set(f"{s['step']:g}");self.scan_result=result;self.hit_artist.set_data(*np.array([x[1] for x in result['marks']]).T if result['marks'] else ([],[]));self.guidance.set(self.advice(result));self.refresh();self.status.set(f'Refined {k}: {result["best"]["safe"]:.1f}° safe opening; sampled PASS.')
                except Exception as exc:
                    import traceback
                    self.log_refine_error(traceback.format_exc());self.mechanism=base;self.step.set(str(settings['step']));self.invalidate();self.update_joint_table();self.refresh();self.status.set(f'Refinement could not be applied: {exc}. Original mechanism restored.')
                return
            self.root.after(100,poll)
        threading.Thread(target=worker,daemon=True).start();self.root.after(100,poll)

    def collision_measure(self,r,theta,s,m=None):
        result=super().collision_measure(r,theta,s,m)
        if getattr(self,'_capture_live',False):self._live_result=(result,s,m)
        return result

    def live_check(self,r):
        self._live_result=None;self._capture_live=True
        try:super().live_check(r)
        finally:self._capture_live=False
        if not hasattr(self,'_collision_labels'):return
        self._live_rows=[]
        if self._live_result is not None:
            (_,hits,values,pairs),s,m=self._live_result
            self._live_rows=failure_rows(hits,values,pairs,s,m)
            if hits:self.quick_collision.set(f'FAIL: {len(hits)} pairs — see Collisions…')
            self._live_message=f'{len(hits)} failing pairs at current pose' if hits else ('No failing pairs at current pose' if pairs else 'No eligible collision pairs')
        else:self._live_message=self.quick_collision.get()
        self.draw_collision_labels()
        self.update_collision_tables()

    def draw_collision_labels(self):
        for art in self._collision_labels:art.remove()
        self._collision_labels=[]
        if not self.show_collision_labels.get():return
        # All failing pairs have their own numbered callout, even at the same point.
        # Spread nearby callouts in screen space; users can drag individual labels.
        placed=[]
        for row in self._live_rows:
            pts=row['points']
            if not pts:continue
            anchor=np.asarray(pts[0]);pixel=self.ax.transData.transform(anchor)
            color='#b91c1c' if row['kind']=='Contact / overlap' else '#a15c00'
            a,b=row['pair'].split(' vs ',1);short=lambda x:x.replace('Link ','')
            text=f"{row['id']}. {short(a)} [{row['plane_a']}] / {short(b)} [{row['plane_b']}]"
            if row['scope'].startswith('All planes'):text+='\n'+row['scope']
            offset=(14,16)
            for prior in placed:
                if abs(pixel[0]-prior[0])<210 and abs(pixel[1]+offset[1]*self.fig.dpi/72-prior[1])<42:offset=(14,offset[1]+34)
            placed.append((pixel[0],pixel[1]+offset[1]*self.fig.dpi/72))
            gid='collision-'+row['pair'];offset=self._label_offsets.get(gid,offset)
            art=self.ax.annotate(text,xy=anchor,xytext=offset,textcoords='offset points',fontsize=8,color=color,ha='left',va='bottom',zorder=95,gid=gid,bbox=dict(boxstyle='round,pad=.25',fc='white',ec=color,alpha=.94),arrowprops=dict(arrowstyle='-',color=color,lw=.8),annotation_clip=False)
            self._collision_labels.append(art)
            # Show every representative contact, including both sides of a clearance gap.
            self._collision_labels.extend(self.ax.plot(*np.asarray(pts).T,marker='x',ls='none',color=color,ms=9,mew=2,zorder=91))

    def build_collision_table(self,parent):
        frame=ttk.Frame(parent);frame.pack(fill='both',expand=True,pady=3)
        cols=('id','pair','planes','scope','kind','gap','required','location')
        tree=ttk.Treeview(frame,columns=cols,show='headings',height=6,selectmode='browse')
        for k,n,w in zip(cols,('#','Failing pair','Assigned planes','Check scope','Violation','Gap mm','Required mm','Contact Y,Z mm'),(35,205,110,165,125,75,90,165)):
            tree.heading(k,text=n);tree.column(k,width=w,stretch=False)
        vs=ttk.Scrollbar(frame,orient='vertical',command=tree.yview);hs=ttk.Scrollbar(frame,orient='horizontal',command=tree.xview)
        tree.configure(yscrollcommand=vs.set,xscrollcommand=hs.set);vs.pack(side='right',fill='y');hs.pack(side='bottom',fill='x');tree.pack(fill='both',expand=True)
        tree.tag_configure('contact',foreground='#b91c1c');tree.tag_configure('clearance',foreground='#a15c00')
        def select(_):
            if not tree.selection():return
            key=tree.selection()[0]
            if self._inspection_pair==key:return
            self._inspection_pair=key
            if hasattr(self,'_inspection_mark'):self.highlight_inspection(key)
        tree.bind('<<TreeviewSelect>>',select)
        return tree

    def update_collision_tables(self):
        if hasattr(self,'collision_count'):self.collision_count.set(self._live_message)
        for tree in list(self._collision_tables):
            if not tree.winfo_exists():self._collision_tables.remove(tree);continue
            old=tree.selection();tree.delete(*tree.get_children())
            for row in self._live_rows:
                loc='; '.join(f'{p[0]:.1f}, {p[1]:.1f}' for p in row['vehicle_points'])
                tree.insert('','end',iid=row['pair'],values=(row['id'],row['pair'],row['plane_a']+' / '+row['plane_b'],row['scope'],row['kind'],f'{row["gap"]:.4g}',f'{row["required"]:g}',loc),tags=('contact' if row['kind']=='Contact / overlap' else 'clearance',))
            if old and tree.exists(old[0]):tree.selection_set(old[0])

    def collision_window(self):
        if getattr(self,'_collision_window',None) is not None and self._collision_window.winfo_exists():self._collision_window.lift();return
        w=tk.Toplevel(self.root);self._collision_window=w;w.title('Live collisions — all failing pairs');w.geometry('1090x410');w.transient(self.root)
        ttk.Label(w,textvariable=self.collision_count,font=('Segoe UI',11,'bold')).pack(anchor='w',padx=8,pady=5)
        self.note(w,'Red = contact / overlap; orange = insufficient clearance or joint spacing. Plane assignments are categorical. Mandatory TAB/link and TAB/rib checks ignore plane separation. Select a row to highlight its contacts.')
        self._collision_tables.append(self.build_collision_table(w))
        f=self.row(w);ttk.Button(f,text='All tested / exempt pairs',command=self.inspect_contacts).pack(side='left');ttk.Button(f,text='Full scan failures',command=self.scan_failure_window).pack(side='left',padx=5);ttk.Button(f,text='Clear highlight',command=lambda:self.clear_collision_highlight()).pack(side='left')
        self.update_collision_tables()

    def clear_collision_highlight(self):
        self._inspection_pair=None;self.refresh()

    def scan_failure_window(self):
        r=self.scan_result
        if not r or r.get('settings')!=self.settings_safe():return self.status.set('Run a fresh collision scan first.')
        w=tk.Toplevel(self.root);w.title('All failing pairs over scanned trajectory');w.geometry('980x500');w.transient(self.root)
        self.note(w,'Every failing pair, not just the first failure overall. Select a row and jump to its first failing sampled angle. Counts refer to sampled poses, not separate physical collisions.')
        cols=('pair','planes','scope','first','count','min');t=ttk.Treeview(w,columns=cols,show='headings');t.pack(fill='both',expand=True)
        for k,n,width in zip(cols,('Failing pair','Assigned planes','Check scope','First angle °','Failed samples','Min gap mm'),(230,125,175,95,95,95)):t.heading(k,text=n);t.column(k,width=width)
        ss=r['settings'];fail={}
        for angle,_,hits in r.get('marks',[]):
            for key in hits:fail.setdefault(key,[]).append(angle)
        for key,angles in sorted(fail.items(),key=lambda kv:(min(map(abs,kv[1])),kv[0])):
            a,b,scope=contact_planes(key,ss,self.mechanism);first=min(angles,key=abs);gap=r.get('pair_minima',{}).get(key)
            t.insert('','end',iid=key,values=(key,a+' / '+b,scope,f'{first:.3f}',len(angles),'—' if gap is None else f'{gap:.4g}'))
        def jump(*_):
            if not t.selection():return
            if self.scan_result is not r or ss!=self.settings_safe():return self.status.set('Scan changed; reopen this report after rescanning.')
            key=t.selection()[0];self.stop_play();self.edit.set(False);self.drive.set('Mechanism');self.angle.set(min(fail[key],key=abs));self._inspection_pair=key;self.refresh()
        t.bind('<Double-1>',jump);ttk.Button(w,text='Jump to selected failure',command=jump).pack(anchor='w',pady=4)

    def draw_joints(self,j,m):
        super().draw_joints(j,m)
        if not hasattr(self,'_ground_ref'):return
        mode=m.mode if m else self.mode.get();ground=ground_joint_keys(mode);real=[];colors=[];refs=[]
        for i,(a,b) in enumerate(m.links() if m else []):
            if a not in j or b not in j:continue
            self.link_labels[i].set_gid('link-'+mode+'-'+a+b)
            if a in ground and b in ground:
                refs.append([j[a],j[b]])
                if self.link_labels[i].get_visible():self.link_labels[i].set_text(f'{a}{b} ground ref.')
            else:real.append([j[a],j[b]]);colors.append(edge_color(mode,(a,b)))
        self.link_artist.set_segments(real);self.link_artist.set_color(colors)
        # Render physical bodies above the thin blue skin, with an outline so
        # short links remain visible even when projected onto the same curve.
        self.link_artist.set_linewidths([4.6 if col=='#9333ea' else 3.2 for col in colors])
        self._ground_ref.set_segments(refs);self._ground_ref.set_visible(self.show_links.get() and self.show_ground_ref.get())

    def label_artists(self):
        from matplotlib.text import Annotation
        return [a for a in self.ax.texts if isinstance(a,Annotation) and a.get_gid() and a.get_visible()]

    def refresh(self,*a):
        super().refresh(*a)
        if not getattr(self,'_labels_ready',False):return
        for art in self.label_artists():
            offset=self._label_offsets.get(art.get_gid())
            if isinstance(offset,(list,tuple)) and len(offset)==2:art.set_position(offset)
        if hasattr(self,'_inspection_mark'):
            self._inspection_mark.set_visible(False);self._inspection_lines.set_segments([])
            if self._inspection_pair:self.highlight_inspection(self._inspection_pair,redraw=False)
        self.canvas.draw_idle()

    def click(self,e):
        busy=any(getattr(self,k,None) is not None for k in ('_measure','_region_draw','boundary_pending','pending','pool','pick_track')) or self.pick_pivot
        if self._labels_ready and not busy and e.inaxes==self.ax and e.button==1 and not self.toolbar.mode:
            for art in sorted(self.label_artists(),key=lambda a:a.get_zorder(),reverse=True):
                # Only the visible text rectangle, not the arrow or its anchor.
                from matplotlib.text import Text
                bbox=Text.get_window_extent(art,self.canvas.get_renderer()).expanded(1.12,1.25)
                if bbox.contains(e.x,e.y):
                    self.stop_play();self._label_drag=(art.get_gid(),np.array([e.x,e.y],float),np.array(art.get_position(),float));return
        super().click(e)

    def motion(self,e):
        if self._label_drag is not None:
            key,start,offset=self._label_drag
            if e.x is not None and e.y is not None:
                pos=(offset+(np.array([e.x,e.y])-start)*72/self.fig.dpi).tolist();self._label_offsets[key]=pos
                for art in self.label_artists():
                    if art.get_gid()==key:art.set_position(pos)
                self.canvas.draw_idle()
            return
        super().motion(e)

    def release(self,e):
        if self._label_drag is not None:
            self._label_drag=None;self.save_label_layout();return
        super().release(e)

    def save_label_layout(self):
        try:self.write_json(self.label_path,self._label_offsets)
        except (OSError,ValueError) as e:self.status.set('Label layout not saved: '+str(e))

    def reset_label_layout(self):
        self._label_offsets={}
        for art in self.joint_labels.values():art.set_position((5,5))
        for art in self.link_labels:art.set_position((0,-12))
        for art in self.pool_labels:art.set_position((6,6))
        self.save_label_layout();self.refresh();self.status.set('Label positions reset.')

    def clear_measure(self):
        self._label_offsets={k:v for k,v in self._label_offsets.items() if not k.startswith('measure-')};super().clear_measure();self.save_label_layout()

    def undo_measure(self):
        self._label_offsets.pop('measure-'+str(len(self.measurements)-1),None);super().undo_measure();self.save_label_layout()

    def display_tools(self):
        w=super().display_tools()
        if isinstance(w,tk.Toplevel):
            self.check(w,'Rib envelopes',self.show_ribs,self.refresh,'Visibility only').pack(anchor='w',padx=8)
            self.check(w,'Dashed ground reference (not a physical link)',self.show_ground_ref,self.refresh,'Toggle ground-reference lines').pack(anchor='w',padx=8)
            self.button(w,'Reset label positions',self.reset_label_layout,'Restore default annotation positions').pack(anchor='w',padx=8,pady=4)

    def build_analysis(self):
        super().build_analysis()
        f=self.row(self.analysis)
        self.button(f,'Inspect current contacts…',self.inspect_contacts,'Show tested and exempt contacts at the current pose').pack(side='left')
        self.button(f,'Export diagnostic ZIP',self.export_diagnostics,'Save current geometry, settings, contacts and plot for debugging').pack(side='left',padx=3)
        self.heading(self.analysis,'Current pose — all failing pairs');self.collision_count=tk.StringVar(value='Not evaluated');ttk.Label(self.analysis,textvariable=self.collision_count).pack(anchor='w')
        self.live_collision_table=self.build_collision_table(self.analysis)
        f=self.row(self.analysis);self.button(f,'Expand live collisions…',self.collision_window,'Open live table').pack(side='left');self.button(f,'All scan failures…',self.scan_failure_window,'List every failing pair over the scanned trajectory').pack(side='left',padx=3)

    def advanced_menu(self):
        menu=tk.Menu(self.root,tearoff=False)
        for label,t in [('Files and recording',self.files_id),('Legacy effort tools',self.tab_ids['effort']),('Existing optimizer',self.opt_id)]:menu.add_command(label=label,command=lambda t=t:(self.tabs.add(t),self.tabs.select(t)))
        menu.add_command(label='Expanded comparison',command=self.comparison)
        menu.add_separator();menu.add_command(label='Inspect current contacts',command=self.inspect_contacts);menu.add_command(label='Export diagnostic ZIP',command=self.export_diagnostics)
        menu.add_command(label='Open diagnostics folder',command=lambda:self.open_folder(self.folder/'TAB_Hinge_Diagnostics'))
        menu.tk_popup(self.root.winfo_pointerx(),self.root.winfo_pointery())

    def edit_pair_clearances(self):
        mode=self.mechanism.mode if self.mechanism else self.mode.get()
        w=tk.Toplevel(self.root);w.title(mode+' | Select objects and set clearance');w.transient(self.root);w.geometry('720x660')
        self.note(w,'Click two or more objects. Every eligible pair among the selection is listed below. The global default is 25.4 mm. A custom pair value replaces that default and may be lower or higher. Zero disables the clearance margin for that pair but never permits physical intersection. The TAB/Rib rule applies to every saved rib.')
        default=tk.StringVar(value=self.threshold.get());f=self.row(w);ttk.Label(f,text='Global default [mm]').pack(side='left');ttk.Entry(f,textvariable=default,width=9).pack(side='left',padx=4)
        objects=list(COLORS)+['Rib']+['Link '+k for k in physical_link_segments(mode)];valid=set(clearance_pairs_for_mode(mode));values=dict(self.active_pair_clearances(mode));sel={k:tk.BooleanVar(value=False) for k in objects}
        # The TAB carrier is a rigid attachment; roll cage vs link is disabled by the current policy.
        def eligible(key):
            a,b=key.split(' / ')
            return key in valid and not ground_support_exempt(mode,a,b,{'v19':self.c19}) and not ('Roll cage' in (a,b) and any(x.startswith('Link ') for x in (a,b)) and self.c19.get('ignore_cage_links',True))
        box=ttk.LabelFrame(w,text='1. Select objects',padding=6);box.pack(fill='x',padx=8,pady=4)
        selected_text=tk.StringVar();pair_text=tk.StringVar()
        def keys():
            from itertools import combinations
            return [clearance_pair_key(a,b) for a,b in combinations([k for k in objects if sel[k].get()],2) if eligible(clearance_pair_key(a,b))]
        def redraw():
            selected=keys();selected_text.set(f'{len(selected)} eligible selected pair(s)');tree.delete(*tree.get_children())
            try:global_default=float(default.get())
            except (TypeError,ValueError):global_default=25.4
            for key in sorted(valid):
                val=values.get(key);a,b=key.split(' / ');effective=(0. if key==clearance_pair_key('TAB','Roll cage') and val is None else global_default) if val is None else val
                if key==clearance_pair_key('TAB','Roll cage') and val is None:
                    note='20 mm grace envelope + 0 mm additional gap'
                else:
                    note=(f'Global default {effective:g} mm' if val is None else f'Custom override {val:g} mm')
                if not eligible(key):note+=' / currently excluded'
                elif 'TAB' in (a,b) and any(x.startswith('Link ') for x in (a,b)):note+=' / all planes'
                elif 'Rib' in (a,b):note+=' / all ribs, all planes'
                elif key==clearance_pair_key('TAB','Roll cage'):note+=' / beyond 20 mm grace envelope'
                elif not share_plane(self.active_planes(mode),a,b):note+=' / separate planes'
                tree.insert('','end',iid=key,values=(key,f'{effective:g}',note),tags=('selected',) if key in selected else ())
            pair_text.set('; '.join(selected) if selected else 'Select at least two eligible objects.')
        for i,k in enumerate(objects):ttk.Checkbutton(box,text=k,variable=sel[k],command=redraw).grid(row=i//3,column=i%3,sticky='w',padx=6,pady=3)
        f=self.row(w);ttk.Label(f,textvariable=selected_text).pack(side='left');ttk.Button(f,text='Clear selection',command=lambda:([v.set(False) for v in sel.values()],redraw())).pack(side='right')
        ttk.Label(w,textvariable=pair_text,wraplength=675).pack(anchor='w',padx=8)
        f=self.row(w);ttk.Label(f,text='2. Custom minimum [mm]').pack(side='left');amount=tk.StringVar(value='25.4');ttk.Entry(f,textvariable=amount,width=8).pack(side='left',padx=4)
        def set_selected(remove=False):
            ks=keys()
            if not ks:return messagebox.showwarning('No pair','Select two or more eligible objects.',parent=w)
            try:
                n=0. if remove else float(amount.get())
                if n<0 or not math.isfinite(n):raise ValueError('Enter a finite nonnegative clearance.')
            except ValueError as e:return messagebox.showerror('Clearance',str(e),parent=w)
            for key in ks:
                if remove:values.pop(key,None)
                else:values[key]=n
            redraw()
        ttk.Button(f,text='Set selected pairs',command=set_selected).pack(side='left',padx=3);ttk.Button(f,text='Use default',command=lambda:set_selected(True)).pack(side='left')
        table=ttk.Frame(w);table.pack(fill='both',expand=True,padx=8,pady=5);tree=ttk.Treeview(table,columns=('pair','minimum','state'),show='headings',height=8);scroll=ttk.Scrollbar(table,orient='vertical',command=tree.yview);tree.configure(yscrollcommand=scroll.set);scroll.pack(side='right',fill='y');tree.pack(fill='both',expand=True)
        for k,n,width in [('pair','Object pair',285),('minimum','Custom mm',95),('state','Rule',235)]:tree.heading(k,text=n);tree.column(k,width=width)
        tree.tag_configure('selected',background='#e2efff')
        def select_row(e):
            item=tree.selection()
            if not item:return
            a,b=item[0].split(' / ')
            for k,v in sel.items():v.set(k in (a,b))
            if item[0] in values:amount.set(str(values[item[0]]))
            redraw()
        tree.bind('<Double-1>',select_row)
        self.note(w,'Pair values are absolute surface-to-surface gaps and replace the global default; they can reduce or increase it. TAB / roll cage retains the separate 20 mm grace envelope; an optional pair value is measured beyond that envelope. TAB / Rib applies to all ribs. Different-plane ordinary link pairs remain excluded; non-carrier TAB / link pairs are always checked. Joint spacing is configured separately under Requirements → Mounting.')
        def apply():
            try:
                n=float(default.get())
                if n<0 or not math.isfinite(n):raise ValueError('Global default must be finite and nonnegative.')
                saved=normalize_clearances(mode,values)
            except ValueError as e:return messagebox.showerror('Clearance',str(e),parent=w)
            self.threshold.set(str(n));self.pair_clearances[mode]=saved;self.settings_changed();self.save_state();w.destroy()
        f=self.row(w);ttk.Button(f,text='Cancel',command=w.destroy).pack(side='right');ttk.Button(f,text='Apply clearances',command=apply).pack(side='right',padx=5);redraw();w.grab_set()

    def pose_contact_report(self):
        r=self.current();s=self.settings();m=self.mechanism
        if r is None:raise ValueError('Current angle is unreachable.')
        theta=self.angle.get() if self.drive.get()=='Mechanism' else (0 if all(abs(v.get())<EPS for v in self.manual) else 1)
        return pose_contact_report(self.collision_geometry(),r,theta,s,m)

    def inspect_contacts(self):
        w=tk.Toplevel(self.root);w.title('Current pose collision inspector');w.geometry('1020x580');w.transient(self.root)
        self.note(w,'Raw contact = before local pin allowance. An inward shared-pin touch may be allowed; an outward departure or crossing is a failure. Effective contact = geometry actually checked by the solver. Red X marks violations; purple rings mark the selected pair, including exempt raw contact. Dashed ground references are not physical members.')
        heading=tk.StringVar();ttk.Label(w,textvariable=heading).pack(anchor='w',padx=8)
        cols=('pair','status','planes','scope','raw','distance','required','reason');tree=ttk.Treeview(w,columns=cols,show='headings',height=14);tree.pack(fill='both',expand=True,padx=8,pady=4)
        for k,n,width in zip(cols,('Pair','Verdict','Assigned planes','Check scope','Raw gap mm','Checked gap mm','Required mm','Reason'),(205,90,110,160,90,105,95,300)):tree.heading(k,text=n);tree.column(k,width=width)
        hs=ttk.Scrollbar(w,orient='horizontal',command=tree.xview);hs.pack(fill='x',padx=8);tree.configure(xscrollcommand=hs.set)
        tree.tag_configure('FAIL',foreground='#b91c1c');tree.tag_configure('EXEMPT',foreground='#777777')
        def update():
            tree.delete(*tree.get_children())
            try:rows=self.pose_contact_report();heading.set(f'TAB {self.angle.get():.2f}° | {sum(r["status"]=="FAIL" for r in rows)} failed pairs | {len(rows)} total pairs')
            except Exception as e:heading.set(str(e));return
            fmt=lambda v:'—' if v is None else f'{v:.4g}'
            for row in sorted(rows,key=lambda r:(r['status']!='FAIL',not r['raw_contact'],r['pair'])):
                tree.insert('','end',iid=row['pair'],values=(row['pair'],row['status'],row['plane_a']+' / '+row['plane_b'],row['scope'],fmt(row['raw_gap']),fmt(row['gap']),fmt(row['required']),row['reason']),tags=(row['status'],))
        def select(e):
            item=tree.selection()
            if item:self._inspection_pair=item[0];self.highlight_inspection(item[0])
        def clear():self._inspection_pair=None;self.refresh()
        def close():clear();w.destroy()
        tree.bind('<<TreeviewSelect>>',select);f=self.row(w);ttk.Button(f,text='Refresh current pose',command=update).pack(side='left');ttk.Button(f,text='Clear highlight',command=clear).pack(side='left',padx=5);ttk.Button(f,text='Export diagnostic ZIP',command=self.export_diagnostics).pack(side='left');ttk.Button(f,text='Close',command=close).pack(side='right');w.protocol('WM_DELETE_WINDOW',close);update()

    def highlight_inspection(self,key,redraw=True):
        live=next((r for r in getattr(self,'_live_rows',[]) if r['pair']==key),None)
        if live is not None:
            pts=live['points'];self._inspection_mark.set_data(*np.asarray(pts).T if pts else ([],[]));self._inspection_mark.set_visible(bool(pts));self._inspection_lines.set_segments([pts[:2]] if live['kind']!='Contact / overlap' and len(pts)==2 else [])
            if redraw:self.canvas.draw_idle()
            return
        try:
            row=next(r for r in self.pose_contact_report() if r['pair']==key);pts=(row['effective_points'] or row['nearest_points']) if row['status']=='FAIL' else (row['raw_points'] or row['effective_points'] or row['nearest_points'])
            self._inspection_mark.set_data(*np.asarray(pts).T if pts else ([],[]));self._inspection_mark.set_visible(bool(pts))
            self._inspection_lines.set_segments([pts[:2]] if len(pts)==2 else [])
        except (ValueError,StopIteration):self._inspection_mark.set_visible(False);self._inspection_lines.set_segments([])
        if redraw:self.canvas.draw_idle()

    def export_diagnostics(self):
        import zipfile, platform, traceback
        from importlib.metadata import version,PackageNotFoundError
        self.stop_play()
        base=self.folder/'TAB_Hinge_Diagnostics'
        try:base.mkdir(parents=True,exist_ok=True)
        except OSError as e:return self.status.set('Cannot create diagnostics folder: '+str(e))
        stamp=datetime.now().strftime('%Y%m%d_%H%M%S_%f');out=base/f'TAB_Hinge_Diagnostic_{stamp}.zip'
        # Capture live state even if unapplied or unsaved values are invalid. Do not mutate project saves.
        def capture(fn):
            try:return fn()
            except Exception:return {'error':traceback.format_exc()}
        pose=capture(self.current);m=self.mechanism
        def plain(x):
            if isinstance(x,np.ndarray):return x.tolist()
            if isinstance(x,np.generic):return x.item()
            raise TypeError(type(x).__name__)
        def versions():
            result={}
            for k in ('numpy','pandas','matplotlib','shapely','scipy','pillow'):
                try:result[k]=version(k)
                except PackageNotFoundError:result[k]='not installed'
            return result
        data={'version':'V32.3','timestamp':datetime.now().isoformat(),'python':sys.version,'platform':platform.platform(),'packages':versions(),'scale':SCALE,'origin_csv_mm':self.origin.tolist(),'geometry_hash':self.geometry_hash,'geometry_snapshot':capture(self.snapshot),'settings':capture(self.settings),'requirements_fields':{k:v.get() for k,v in self.fields19.items()},'scan_fields':{k:getattr(self,k).get() for k in ('lo','hi','step','target','threshold','link_half_width','obstacle_half_width','joint_relief_radius','unassigned','seam','live','show_fail_samples')},'mechanism':None if m is None else {'mode':m.mode,'points':m.serial(),'vehicle_points':{k:vehicle(v,self.c19).tolist() for k,v in m.p.items()}},'selected_joint':self.selected_joint.get(),'refine_step':self.refine_step.get(),'drive':self.drive.get(),'angle':self.angle.get(),'manual':capture(lambda:[v.get() for v in self.manual]),'pivot':self.pivot.tolist(),'pose':pose,'scan_result':self.scan_result,'live_status':self.quick_collision.get(),'diagnostic_text':self.collision_label.get(),'current_contacts':capture(self.pose_contact_report),'live_failure_rows':self._live_rows,'collision_geometry_wkt':capture(lambda:{k:g.wkt for k,g in self.collision_geometry().items()}),'label_offsets':self._label_offsets,'measurements':self.measurements,'show_labels':self.show_labels.get(),'show_links':self.show_links.get(),'show_uca':self.show_uca.get(),'show_regions':self.show19.get(),'show_ribs':self.show_ribs.get(),'rib_draft':self.rib_draft(),'rib_contact':self.rib_contact.get(),'show_ground_reference':self.show_ground_ref.get(),'axes_limits':[self.ax.get_xlim(),self.ax.get_ylim()]}
        try:
            with zipfile.ZipFile(out,'w',zipfile.ZIP_DEFLATED) as z:
                z.writestr('diagnostic.json',json.dumps(data,indent=2,default=plain))
                z.writestr('README.txt','V32.3 diagnostic snapshot. diagnostic.json is the live state, including exact current pose and raw/effective contact verdicts. Saved files may differ. Ground reference AD/AG is not a physical link. Review the ZIP before sharing; contains the classified section geometry, joint coordinates and saved candidate/preset files. No automatic upload.\n')
                z.write(self.folder/'TAB_Hinge_Section.csv','TAB_Hinge_Section.csv')
                z.write(Path(__file__),'TAB_Hinge_Viewer_V32_3.py')
                for p in (self.statefile,self.config19,self.designfile,self.presets_file,self.boundary_presets_file,self.label_path,self.folder/'TAB_Hinge_V32_Errors.log'):
                    if p.exists():z.write(p,'saved/'+p.name)
                try:
                    from io import BytesIO
                    buf=BytesIO();self.fig.savefig(buf,format='png',dpi=140);z.writestr('current_plot.png',buf.getvalue())
                except Exception:z.writestr('plot_error.txt',traceback.format_exc())
            self.status.set('Diagnostics exported: '+str(out.resolve()));self.open_folder(base)
        except Exception as e:self.status.set('Diagnostic export failed: '+str(e))

    def close_viewer(self):
        if self._refine_cancel is not None:self._refine_cancel.set()
        super().close_viewer()

def prepare_v32(folder):
    """Create V32 files from V31 without overwriting the V31 baseline."""
    import shutil
    folder=Path(folder);prepare_v31(folder)
    pairs=[
        ('TAB_Hinge_Groups_V31.json','TAB_Hinge_Groups_V32.json'),
        ('TAB_Hinge_Designs_V31.json','TAB_Hinge_Designs_V32.json'),
        ('TAB_Hinge_Geometry_Presets_V31.json','TAB_Hinge_Geometry_Presets_V32.json'),
        ('TAB_Hinge_Boundary_Presets_V31.json','TAB_Hinge_Boundary_Presets_V32.json'),
        ('TAB_Hinge_Label_Layout_V31.json','TAB_Hinge_Label_Layout_V32.json'),
    ]
    for old_name,new_name in pairs:
        old,new=folder/old_name,folder/new_name
        if new.exists() or not old.exists():continue
        if old_name=='TAB_Hinge_Designs_V31.json':
            data=json.loads(old.read_text(encoding='utf-8'))
            for design in data.get('designs',[]):design['signature']='V32_RESCAN_REQUIRED'
            App.write_json(new,data)
        else:shutil.copy2(old,new)
    settings=folder/'TAB_Hinge_V32_Settings.json'
    if not settings.exists():
        old=folder/'TAB_Hinge_V31_Settings.json'
        data=upgrade32(json.loads(old.read_text(encoding='utf-8'))) if old.exists() else upgrade32(copy.deepcopy(DEFAULT19))
        App.write_json(settings,data)


class ViewerV32(ViewerV30):
    def __init__(self,root,folder=None):
        folder=Path(folder or Path(__file__).resolve().parent)
        prepare_v32(folder)
        super().__init__(root,folder)
        self.root.title('Blue Sky Solar | TAB hinge V32.3 — proportional mechanism scaling')
        if self.mechanism is not None:self._adopt_upward_direction(self.mechanism,save=False)
        self.status.set('V32.3: all-pivot scaling with a best-fit TAB path centre; candidate loading fix retained.')
        self.refresh_files()

    def _adopt_upward_direction(self,m,save=False):
        try:metrics=initial_opening_metrics(m,self.c19,self.collision_geometry())
        except (ValueError,KeyError,TypeError):return None
        sign=metrics.get('initial_opening_sign')
        if sign is not None and sign!=self.c19.get('direction'):
            self.c19['direction']=sign
            if hasattr(self,'sync_motion'):self.sync_motion()
            if save:self.changed19()
        return metrics

    def install_mechanism(self,m,repair_joint=None):
        super().install_mechanism(m,repair_joint=repair_joint)
        metrics=self._adopt_upward_direction(m,save=True)
        if metrics is None:return
        if metrics.get('initial_opening_upward'):
            self.status.set(f"{m.mode} configured; opening sign {metrics['initial_opening_sign']:+d} initially raises the TAB by {metrics['initial_opening_dz']:.4g} mm per 0.5°. Run a fresh collision scan.")
        else:self.status.set('Mechanism configured, but neither initial TAB-angle direction raises the TAB. Optimizer will reject it.')

    def scale_current_mechanism(self):
        if self.mechanism is None:return self.status.set('Configure or load a mechanism first.')
        factor=simpledialog.askfloat('Scale mechanism','Uniform factor for ALL joints, including grounded pivots. Example: 0.90 shortens every link by 10%. The vehicle and TAB skin stay full size.',initialvalue=0.90,minvalue=0.10,maxvalue=3.0,parent=self.root)
        if factor is None:return
        try:
            original=self.mechanism
            end=float(self.c19['direction'])*float(self.c19['target'])
            samples=scale_path_samples(original,end)
            use_fit=messagebox.askyesnocancel('Scale centre','Yes: best-fit centre to minimize TAB path displacement, adjusted if necessary for mounting constraints.\nNo: centre of the grounded pivots.\nCancel: leave the mechanism unchanged.',parent=self.root)
            if use_fit is None:return
            geo=self.collision_geometry()
            direction=1 if end>0 else -1
            def validate(candidate):
                settings=self.settings();settings.update(v19=hinge_side_config(self.c19,candidate),mode19=candidate.mode,planes=self.active_planes(candidate.mode))
                self.validate_region(candidate.p,settings)
                metrics=initial_opening_metrics(candidate,self.c19,geo)
                dz=metrics['initial_opening_deltas'].get(str(direction))
                if dz is None or dz<=1e-6:
                    raise ValueError('Scaled mechanism does not initially raise the TAB in the original operating direction.')
            adjusted=False
            if use_fit:anchor,candidate,adjusted=feasible_scale_centre(original,samples,factor,validate)
            else:
                anchor=np.mean([original.p[k] for k in sorted(ground_joint_keys(original.mode))],axis=0)
                candidate=Mechanism(original.mode,scale_mechanism_points(original.mode,original.serial(),factor,anchor))
                validate(candidate)
            dz=initial_opening_metrics(candidate,self.c19,geo)['initial_opening_deltas'][str(direction)]
            deviation=scale_path_deviation(candidate,samples)
            if deviation['count']!=len(samples):raise ValueError('The scaled mechanism lost a sampled pose on the original operating branch.')
            before=moving_link_length(original);after=moving_link_length(candidate)
            change=100.*(after-before)/before if before>EPS else 0.
            anchor_yz=vehicle(anchor,self.c19)
            ground=sorted(ground_joint_keys(candidate.mode))
            displacement=max(float(np.linalg.norm(candidate.p[k]-original.p[k])) for k in ground)
            coverage='Original target sampled.' if samples and abs(samples[-1][0]-end)<1e-7 else 'Original path does not reach target at the sampled angles; comparison covers reachable samples only.'
            detail=(f"Scale factor: {factor:.4g} | all joints scaled\n"
                    f"Centre ({'placement-adjusted fit' if adjusted else 'best-fit' if use_fit else 'ground centroid'}): Y {anchor_yz[0]:.1f}, Z {anchor_yz[1]:.1f} mm\n"
                    f"Ground pivots {', '.join(ground)} move up to {displacement:.2f} mm\n"
                    f"Moving-link centreline length: {before:.2f} → {after:.2f} mm ({change:+.1f}%)\n"
                    f"Initial upward TAB ΔZ: {dz:.4g} mm per 0.5° (same opening sign)\n"
                    f"TAB path deviation: RMS {deviation['rms']:.2f} mm; max {deviation['maximum']:.2f} mm; last sampled pose {deviation['endpoint']:.2f} mm\n"
                    f"{coverage}\n\n"
                    'Link ratios and angular motion are preserved; full-size TAB translation can change. Apply? A fresh collision scan is required.')
            if not messagebox.askyesno('Apply proportional scale',detail,parent=self.root):return
            # Preserve the original opening branch even if both directions rise.
            self.install_mechanism(candidate)
            self.c19['direction']=direction;self.active_design=None;self.sync_motion();self.invalidate();self.update_traces();self.refresh();self.save_state()
            self.status.set(f'Uniform scale {factor:.4g} applied to all pivots. Moving-link length {before:.1f} → {after:.1f} mm. Max sampled TAB path deviation {deviation["maximum"]:.1f} mm. Run a fresh collision scan.')
        except (ValueError,KeyError,TypeError,OSError) as e:messagebox.showerror('Cannot scale mechanism',str(e),parent=self.root)


if __name__=='__main__':
    root=tk.Tk()
    try:app=ViewerV32(root)
    except Exception as exc:
        messagebox.showerror('Viewer startup failed',str(exc),parent=root);root.destroy();raise
    root.mainloop()
