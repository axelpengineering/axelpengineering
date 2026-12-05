"""TAB Hinge V32.15 standalone distribution (+ organized engineering handoff and first-contact GIFs).
All viewer code is embedded below as readable Python source strings.
No previous viewer files are imported from disk. External Python packages and
user-owned project geometry are still required. Keep historic release files
separate; do not edit the embedded source unless rebuilding this distribution.
"""
import argparse
import copy
import csv
import json
import math
import linecache
import os
from pathlib import Path
import sys
import types
import zipfile

_SOURCES = {
    3: (
        "\"\"\"Blue Sky Solar TAB hinge synthesis viewer. Python 3.10+; tkinter, numpy,\n"
        "pandas, matplotlib, shapely. Run alongside TAB_Hinge_Section.csv.\n"
        "V19 displays calibrated vehicle Y,Z in mm; legacy drawing coordinates are retained internally for lossless migration.\n"
        "\"\"\"\n"
        "import csv, json, hashlib, math\n"
        "from pathlib import Path\n"
        "import numpy as np\n"
        "import pandas as pd\n"
        "import tkinter as tk\n"
        "from tkinter import ttk, messagebox, simpledialog\n"
        "from matplotlib.figure import Figure\n"
        "from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg, NavigationToolbar2Tk\n"
        "from matplotlib.collections import LineCollection\n"
        "from matplotlib.ticker import MultipleLocator\n"
        "try:\n"
        "    from shapely.geometry import LineString, MultiLineString, Point, Polygon\n"
        "    from shapely.ops import polygonize, unary_union, nearest_points\n"
        "    from shapely.affinity import affine_transform\n"
        "except ImportError:\n"
        "    MultiLineString = LineString = None\n"
        "\n"
        "SCALE = 2.0  # Provisional CATIA drawing 1:2 scale; verify against a known CAD dimension.\n"
        "BAB_GROUND_CLEARANCE = 77.0  # full-size mm, applied after drawing scaling\n"
        "COLORS = {'Unassigned':'#a0a0a0','TAB':'#2563eb','BAB':'#008578',\n"
        "          'Roll cage':'#d32239','Internal structure':'#b46a00','Chassis':'#64748b'}\n"
        "JOINTS = {'4-bar': ('A','D','B','C'), 'Watt I': ('A','D','B','C','E','F','G'), 'Watt II': ('A','D','B','C','E','F','G'), 'Stephenson III': ('A','D','B','C','E','F','G')}\n"
        "\n"
        "def role(mode,k):\n"
        "    if mode=='Watt I':\n"
        "        return {'A':'fixed input pivot','D':'fixed ternary rocker pivot','B':'input / ternary coupler joint',\n"
        "                'C':'shared joint of both ternary links','E':'TAB pivot on ternary BCE',\n"
        "                'F':'dyad pivot on ternary DCF','G':'TAB / connecting dyad joint'}[k]\n"
        "    if k=='E' and mode=='Watt II': return 'point rigidly attached to rocker CD'\n"
        "    return DESCRIPTIONS[k]\n"
        "DESCRIPTIONS = {'A':'fixed input pivot','D':'fixed output pivot (first loop)',\n"
        "    'B':'input / first coupler joint','C':'first coupler / rocker joint',\n"
        "    'E':'point rigidly attached to first coupler BC',\n"
        "    'F':'second dyad moving joint','G':'fixed second-loop pivot'}\n"
        "def topology_edges(mode):\n"
        "    base=[('A','D'),('A','B'),('B','C'),('C','D')]\n"
        "    if mode=='4-bar': return base\n"
        "    if mode=='Watt I':\n"
        "        return base+[('B','E'),('C','E'),('D','F'),('C','F'),('E','G'),('F','G')]\n"
        "    return base+[('A','G'),('D' if mode=='Watt II' else 'B','E'),('C','E'),('E','F'),('F','G')]\n"
        "\n"
        "def carrier_edge(mode):\n"
        "    return ('B','C') if mode=='4-bar' else ('E','G') if mode=='Watt I' else ('E','F')\n"
        "\n"
        "def physical_link_segments(mode):\n"
        "    \"\"\"Each moving rigid body, including the TAB mounting member.\"\"\"\n"
        "    if mode=='4-bar':\n"
        "        return {'AB':(('A','B'),), 'BC':(('B','C'),), 'CD':(('C','D'),)}\n"
        "    if mode=='Watt I':\n"
        "        return {'AB':(('A','B'),), 'BCE':(('B','C'),('B','E'),('C','E')),\n"
        "                'DCF':(('D','C'),('D','F'),('C','F')), 'EG':(('E','G'),), 'FG':(('F','G'),)}\n"
        "    if mode=='Watt II':\n"
        "        return {'AB':(('A','B'),), 'BC':(('B','C'),),\n"
        "                'DCE':(('D','C'),('D','E'),('C','E')), 'EF':(('E','F'),), 'FG':(('F','G'),)}\n"
        "    return {'AB':(('A','B'),), 'BCE':(('B','C'),('B','E'),('C','E')),\n"
        "            'CD':(('C','D'),), 'EF':(('E','F'),), 'FG':(('F','G'),)}\n"
        "\n"
        "DEFAULT_PLANES={\n"
        "    '4-bar': {'AB':'P1','BC':'P3','CD':'P2'},\n"
        "    'Watt I': {'AB':'P1','BCE':'P2','DCF':'P1','EG':'P1','FG':'P2'},\n"
        "    'Watt II': {'AB':'P1','BC':'P2','DCE':'P1','EF':'P2','FG':'P1'},\n"
        "    'Stephenson III': {'AB':'P1','BCE':'P2','CD':'P1','EF':'P1','FG':'P2'},\n"
        "}\n"
        "\n"
        "def carrier_name(mode):\n"
        "    return ''.join(carrier_edge(mode))\n"
        "\n"
        "def plane_names(value):\n"
        "    if not isinstance(value,str):raise ValueError('Enter plane names as text.')\n"
        "    names={v.strip().upper() for v in value.split(',') if v.strip()}\n"
        "    if not names:raise ValueError('Enter at least one plane, or ALL.')\n"
        "    if any(len(v)>20 or not all(c.isalnum() or c in '_-' for c in v) for v in names):\n"
        "        raise ValueError('Plane names must be letters, numbers, underscores or hyphens.')\n"
        "    return 'ALL' if 'ALL' in names else ', '.join(sorted(names))\n"
        "\n"
        "def default_planes(mode):\n"
        "    return {**{g:'ALL' for g in COLORS},**{'Link '+k:v for k,v in DEFAULT_PLANES[mode].items()}}\n"
        "\n"
        "def normalized_planes(mode,values=None):\n"
        "    result=default_planes(mode)\n"
        "    if isinstance(values,dict):\n"
        "        for k,v in values.items():\n"
        "            if k in result:result[k]=plane_names(v)\n"
        "    return result\n"
        "\n"
        "def share_plane(planes,a,b):\n"
        "    p=set(plane_names(planes.get(a,'ALL')).split(', '))\n"
        "    q=set(plane_names(planes.get(b,'ALL')).split(', '))\n"
        "    return 'ALL' in p or 'ALL' in q or bool(p & q)\n"
        "\n"
        "def crossing_key(a,b):\n"
        "    return ' / '.join(sorted((a,b)))\n"
        "\n"
        "def clearance_pair_key(a,b):\n"
        "    # All named rib envelopes share one configurable TAB/Rib clearance rule.\n"
        "    a='Rib' if str(a).startswith('Rib ') else str(a)\n"
        "    b='Rib' if str(b).startswith('Rib ') else str(b)\n"
        "    return ' / '.join(sorted((a,b)))\n"
        "\n"
        "def clearance_pairs_for_mode(mode):\n"
        "    links=['Link '+name for name in physical_link_segments(mode)]\n"
        "    fixed=[name for name in COLORS if name!='TAB']\n"
        "    pairs=[('TAB',g) for g in fixed]\n"
        "    pairs.append(('TAB','Rib'))  # one override applies to every user-defined rib envelope\n"
        "    pairs.extend((a,g) for a in links for g in COLORS if not (g=='TAB' and a=='Link '+carrier_name(mode)))\n"
        "    pairs.extend((a,b) for i,a in enumerate(links) for b in links[i+1:])\n"
        "    return sorted({clearance_pair_key(a,b) for a,b in pairs})\n"
        "\n"
        "def normalize_clearances(mode,values=None):\n"
        "    result={}\n"
        "    valid=set(clearance_pairs_for_mode(mode))\n"
        "    if values is None:return result\n"
        "    if not isinstance(values,dict):raise ValueError('Invalid pair clearance settings.')\n"
        "    for key,value in values.items():\n"
        "        if key not in valid:continue\n"
        "        number=float(value)\n"
        "        if not math.isfinite(number) or number<0:raise ValueError('Pair clearances must be finite and nonnegative.')\n"
        "        result[key]=number\n"
        "    return result\n"
        "\n"
        "def required_clearance(name,s):\n"
        "    \"\"\"Return required surface-to-surface gap in mm.\n"
        "\n"
        "    Pair overrides are absolute values and replace (not add to or floor against)\n"
        "    the global default. A value of zero still rejects actual intersections.\n"
        "    Roll-cage grace is already represented by shrinking its envelope; its\n"
        "    default additional clearance therefore remains zero unless overridden.\n"
        "    Joint spacing is a separate pivot-centre requirement.\n"
        "    \"\"\"\n"
        "    key=clearance_pair_key(*name.split(' vs ',1))\n"
        "    if 'v19' in s and name.startswith('Joint ') and ' vs Joint ' in name:\n"
        "        return float(s['v19'].get('spacing',0.))\n"
        "    rules=s.get('pair_clearances',{})\n"
        "    if key==clearance_pair_key('TAB','Roll cage'):\n"
        "        return float(rules.get(key,0.))\n"
        "    if key in rules:\n"
        "        return float(rules[key])\n"
        "    return float(s.get('threshold',25.4))\n"
        "\n"
        "def full_range_feasible(result):\n"
        "    \"\"\"Both requested directions must reach their endpoints with no sampled failures.\"\"\"\n"
        "    return bool(result and result.get('total',0)>0 and result.get('pair_minima')\n"
        "                and result.get('hits',0)==0 and len(result.get('branches',[]))==2\n"
        "                and all(not b['stopped'] and b['first'] is None for b in result['branches']))\n"
        "\n"
        "def ground_joint_keys(mode):\n"
        "    return {'A','D'} if mode in ('4-bar','Watt I') else {'A','D','G'}\n"
        "\n"
        "def ground_support_exempt(mode,a,b,s):\n"
        "    \"\"\"Ground-connected moving members may project over mounting supports.\n"
        "    This never exempts TAB, BAB, ribs, moving-member pairs or other obstacles.\n"
        "    \"\"\"\n"
        "    if not s.get('v19',{}).get('ignore_ground_supports',True):return False\n"
        "    if a in ('Chassis','Internal structure'):a,b=b,a\n"
        "    if b not in ('Chassis','Internal structure') or not a.startswith('Link '):return False\n"
        "    edges=physical_link_segments(mode).get(a[5:],())\n"
        "    return bool(ground_joint_keys(mode)&{k for edge in edges for k in edge})\n"
        "\n"
        "\n"
        "def edge_color(mode,edge):\n"
        "    if frozenset(edge)==frozenset(carrier_edge(mode)): return '#9333ea'  # distinct TAB carrier\n"
        "    if edge==('A','D') or (mode!='Watt I' and edge==('A','G')): return '#777777'\n"
        "    if edge==('A','B'): return '#df7900'\n"
        "    if mode=='Watt I':\n"
        "        if edge in [('B','C'),('B','E'),('C','E')]: return '#0891b2'\n"
        "        if edge in [('C','D'),('D','F'),('C','F')]: return '#16834a'\n"
        "        if edge==('E','G'): return '#2563eb'\n"
        "        return '#db2777'\n"
        "    return '#2563eb' if edge in [('B','C'),('B','E'),('C','E'),('E','F')] else '#16834a'\n"
        "\n"
        "TRACE_COLORS = {'B':'#e07800','C':'#15803d','E':'#a16207','F':'#be185d','G':'#7c3aed',\n"
        "                'Left':'#8b35b9','Right':'#008fc2'}\n"
        "EPS = 1e-8\n"
        "\n"
        "def contact_locations(moving, fixed, tolerance=1e-6):\n"
        "    \"\"\"Return representative collision points, or nearest points for clearance-only failures.\"\"\"\n"
        "    pts=[]\n"
        "    def visit(g):\n"
        "        if g.is_empty: return\n"
        "        if g.geom_type == 'Point':\n"
        "            pts.append(tuple(g.coords[0][:2]))\n"
        "        elif g.geom_type in ('LineString','LinearRing'):\n"
        "            pts.extend([tuple(g.coords[0][:2]),tuple(g.coords[-1][:2]),\n"
        "                        tuple(g.interpolate(0.5, normalized=True).coords[0][:2])])\n"
        "        elif g.geom_type == 'Polygon':\n"
        "            q=g.representative_point()\n"
        "            pts.append(tuple(q.coords[0][:2]))\n"
        "        elif hasattr(g,'geoms'):\n"
        "            for part in g.geoms: visit(part)\n"
        "    visit(moving.intersection(fixed))\n"
        "    exact=bool(pts) or moving.distance(fixed)<=1e-7\n"
        "    if not pts:\n"
        "        pts.append(tuple(nearest_points(moving,fixed)[0].coords[0][:2]))\n"
        "    unique=[]\n"
        "    for p in pts:\n"
        "        if not any(math.hypot(p[0]-q[0],p[1]-q[1])<=tolerance for q in unique):\n"
        "            unique.append(p)\n"
        "    return unique,exact\n"
        "\n"
        "# Shared-pin contact is a topological/directional exception, not a blanket hole\n"
        "# around the joint. Geometry is evaluated in the closed TAB frame for stability.\n"
        "PIN_CONTACT_TOL = 1e-7  # mm, numerical tolerance only\n"
        "PIN_NUMERICAL_CUT = 1e-3  # mm, used only AFTER proving contact is at an inward pin\n"
        "\n"
        "\n"
        "def tab_interior_reference(geo, settings):\n"
        "    \"\"\"Reconstruct the closed shell for inside/outside classification only.\n"
        "\n"
        "    Small endpoint gaps (<=2 mm) in DXF linework may be bridged here. Never\n"
        "    add those bridges to the actual collision geometry. A manually drawn\n"
        "    interior is a fallback, not a replacement for a reconstructible shell.\n"
        "    \"\"\"\n"
        "    from shapely.ops import linemerge\n"
        "    def line_parts(g):\n"
        "        if g is None or g.is_empty:return\n"
        "        if g.geom_type == 'Polygon':yield from line_parts(g.boundary)\n"
        "        elif g.geom_type in ('LineString','LinearRing'):yield LineString(g.coords)\n"
        "        elif hasattr(g,'geoms'):\n"
        "            for part in g.geoms:yield from line_parts(part)\n"
        "    parts=[p for k in ('TAB','BAB') for p in line_parts(geo.get(k))]\n"
        "    if parts and 'BAB' in geo:\n"
        "        merged=unary_union(parts)\n"
        "        if merged.geom_type != 'LineString':merged=linemerge(merged)\n"
        "        ends=[np.array(q) for line in line_parts(merged) if not line.is_ring for q in (line.coords[0],line.coords[-1])]\n"
        "        possible=sorted((float(np.linalg.norm(a-b)),i,j) for i,a in enumerate(ends) for j,b in enumerate(ends) if j>i and PIN_CONTACT_TOL<float(np.linalg.norm(a-b))<=2.)\n"
        "        used=set(); bridges=[]\n"
        "        for _,i,j in possible:\n"
        "            if i not in used and j not in used:\n"
        "                bridges.append(LineString([ends[i],ends[j]]));used.update((i,j))\n"
        "        polys=list(polygonize(unary_union([*parts,*bridges])))\n"
        "        if polys:\n"
        "            return max(polys,key=lambda p:p.area)\n"
        "    cfg=settings.get('v19',{}); vertices=cfg.get('interior') or settings.get('boundary')\n"
        "    if vertices:\n"
        "        poly=Polygon(vertices)\n"
        "        if poly.is_valid and poly.area>EPS:return poly\n"
        "    return None\n"
        "\n"
        "\n"
        "def tab_pin_departure(pin,other,skin,interior):\n"
        "    \"\"\"True only when a shared endpoint departs into the closed shell interior.\n"
        "\n"
        "    The small probe is relative to the material surface, not global up/down;\n"
        "    both hinge sides and rotated poses use the same rule. A tangent/ambiguous\n"
        "    departure is conservative. Solid TAB material is never an allowed side.\n"
        "    \"\"\"\n"
        "    pin=np.asarray(pin,float);other=np.asarray(other,float);v=other-pin;length=np.linalg.norm(v)\n"
        "    if length<=PIN_CONTACT_TOL:return False\n"
        "    anchor=np.array(nearest_points(Point(pin),skin)[1].coords[0]);u=v/length\n"
        "    if interior is not None and interior.boundary.distance(Point(anchor))<=1e-5:\n"
        "        # Probe very locally so a remote second surface does not determine side.\n"
        "        q=Point(anchor+u*min(.01,length*.1))\n"
        "        return bool(interior.contains(q) and not skin.covers(q))\n"
        "    if skin.geom_type in ('Polygon','MultiPolygon'):\n"
        "        # A filled material region has an unambiguous free side even when\n"
        "        # the enclosing body outline is not available.\n"
        "        q=Point(anchor+u*min(.01,length*.1))\n"
        "        return not skin.covers(q)\n"
        "    return False\n"
        "\n"
        "\n"
        "def tab_link_contact_shape(name,shape,tab,r,m,s,skin,interior):\n"
        "    \"\"\"Relieve local inward attachment footprints, including recessed pins.\n"
        "\n"
        "    Test every centreline against the real skin before any trimming. Only\n"
        "    exact shared-pin inward contact is permitted; recessed pins must be on\n"
        "    the interior side. No relief may hide a centreline crossing or overlap.\n"
        "    \"\"\"\n"
        "    R,T,_,j,_=r; carrier=set(carrier_edge(m.mode)); allowed=set()\n"
        "    edges=physical_link_segments(m.mode)[name.removeprefix('Link ')]\n"
        "    width=float(s.get('link_half_width',0));ow=float(s.get('obstacle_half_width',0))\n"
        "    clearance=required_clearance(f'{name} vs TAB',s)\n"
        "    radius=max(PIN_NUMERICAL_CUT,width+ow+float(s.get('joint_relief_radius',0))+clearance+PIN_NUMERICAL_CUT)\n"
        "    for a,b in edges:\n"
        "        pts={k:np.asarray(m.p[k] if k in carrier else R.T@(j[k]-T),float) for k in (a,b)}\n"
        "        line=LineString([pts[a],pts[b]])\n"
        "        hits=line.intersection(skin)\n"
        "        exact=[]\n"
        "        for k,l in ((a,b),(b,a)):\n"
        "            if k not in carrier:continue\n"
        "            pin=Point(pts[k]);distance=skin.distance(pin)\n"
        "            if distance<=PIN_CONTACT_TOL:\n"
        "                if not tab_pin_departure(pts[k],pts[l],skin,interior):\n"
        "                    return shape,'Shared pin departs through TAB to exterior (or side cannot be resolved)'\n"
        "                exact.append(pin);allowed.add(k)\n"
        "            elif distance<=radius and interior is not None and interior.contains(pin) and not skin.covers(pin):\n"
        "                # Local finite-width/clearance interference at an inward,\n"
        "                # recessed mounting pin is intentional, not a skin crossing.\n"
        "                allowed.add(k)\n"
        "        if not hits.is_empty:\n"
        "            if not exact:return shape,'Physical TAB crossing or non-shared contact'\n"
        "            mask=unary_union([p.buffer(PIN_CONTACT_TOL) for p in exact])\n"
        "            if not hits.difference(mask).is_empty:\n"
        "                return shape,'Physical TAB crossing or overlap beyond shared pin'\n"
        "    if not allowed:return shape,'Mandatory TAB/link check (all planes)'\n"
        "    effective=shape.difference(unary_union([Point(j[k]).buffer(radius,resolution=24) for k in allowed]))\n"
        "    if effective.is_empty:\n"
        "        return shape,'Link entirely inside pin footprint; cannot verify remaining clearance'\n"
        "    return effective,'Inward attachment footprint allowed (surface or recessed pin); remaining link checked'\n"
        "\n"
        "\n"
        "class Mechanism:\n"
        "    \"\"\"4-bar: TAB on BC; Watt I: TAB on EG, two moving ternaries BCE/DCF.\n"
        "    Legacy six-bars: TAB on EF. Circle closures preserve assembly branches.\"\"\"\n"
        "    def __init__(self, mode, points):\n"
        "        mode = 'Stephenson III' if mode == '6-bar' else mode  # migrate V6\n"
        "        self.mode = mode\n"
        "        self.p = {k:np.asarray(points[k],float) for k in JOINTS[mode]}\n"
        "        if any(v.shape != (2,) or not np.isfinite(v).all() for v in self.p.values()):\n"
        "            raise ValueError('All points must have finite X,Y coordinates.')\n"
        "        for a,b in self.links():\n"
        "            if np.linalg.norm(self.p[a]-self.p[b]) < 1e-5:\n"
        "                raise ValueError(f'Coincident joints {a}, {b}.')\n"
        "        self.side1 = self.side('B','D','C')\n"
        "        if mode == 'Watt I':\n"
        "            self.side2 = self.side('E','F','G')\n"
        "        elif mode != '4-bar':\n"
        "            self.side2 = self.side('E','G','F')\n"
        "            if np.linalg.norm(self.p['G']-self.p['A']) < 1e-5 or np.linalg.norm(self.p['G']-self.p['D']) < 1e-5:\n"
        "                raise ValueError('Use distinct fixed pivots A, D, G for this topology.')\n"
        "    def links(self):\n"
        "        return topology_edges(self.mode)\n"
        "    def side(self,a,b,c):\n"
        "        v=self.p[b]-self.p[a]; w=self.p[c]-self.p[a]\n"
        "        cross=v[0]*w[1]-v[1]*w[0]\n"
        "        if np.linalg.norm(v)<EPS or abs(cross)/(np.linalg.norm(v)*np.linalg.norm(w))<1e-6:\n"
        "            raise ValueError(f'Closed geometry is singular at {a}-{c}-{b}; move a joint.')\n"
        "        return 1 if cross>0 else -1\n"
        "    @staticmethod\n"
        "    def circle(a,b,r,s,side):\n"
        "        v=b-a; d=np.linalg.norm(v)\n"
        "        if d<EPS or d>r+s+EPS or d<abs(r-s)-EPS: return None\n"
        "        u=v/d; x=(r*r-s*s+d*d)/(2*d); h2=r*r-x*x\n"
        "        if h2<=EPS: return None  # stop at toggle; never jump assembly branch\n"
        "        return a+x*u+side*np.sqrt(h2)*np.array([-u[1],u[0]])\n"
        "    @staticmethod\n"
        "    def rigid(a0,b0,a,b):\n"
        "        v=b0-a0; w=b-a\n"
        "        angle=np.arctan2(v[0]*w[1]-v[1]*w[0],np.dot(v,w))\n"
        "        c,s=np.cos(angle),np.sin(angle)\n"
        "        R=np.array([[c,-s],[s,c]])\n"
        "        return R,a-R@a0,float(np.rad2deg(angle))\n"
        "    @staticmethod\n"
        "    def quality(a,b,c):\n"
        "        u=a-b; v=c-b\n"
        "        t=np.rad2deg(np.arccos(np.clip(np.dot(u,v)/np.linalg.norm(u)/np.linalg.norm(v),-1,1)))\n"
        "        return min(t,180-t)\n"
        "    def solve(self,theta):\n"
        "        p=self.p; A,D,B0,C0=(p[k] for k in ('A','D','B','C'))\n"
        "        t=np.deg2rad(theta); c,s=np.cos(t),np.sin(t)\n"
        "        B=A+np.array([[c,-s],[s,c]])@(B0-A)\n"
        "        C=self.circle(B,D,np.linalg.norm(C0-B0),np.linalg.norm(C0-D),self.side1)\n"
        "        if C is None: return None\n"
        "        R,T,rot=self.rigid(B0,C0,B,C)\n"
        "        j={'A':A,'D':D,'B':B,'C':C}; quality=self.quality(B,C,D)\n"
        "        if self.mode=='Watt I':\n"
        "            # First four-bar closes at C; both ternary links are rigid.\n"
        "            E=R@p['E']+T\n"
        "            rocker_R,rocker_T,_=self.rigid(D,C0,D,C)\n"
        "            F=rocker_R@p['F']+rocker_T\n"
        "            # Second loop C-E-G-F closes on the moving TAB carrier EG.\n"
        "            G=self.circle(E,F,np.linalg.norm(p['G']-p['E']),np.linalg.norm(p['G']-p['F']),self.side2)\n"
        "            if G is None: return None\n"
        "            R,T,rot=self.rigid(p['E'],p['G'],E,G)\n"
        "            quality=min(quality,self.quality(E,G,F)); j.update(E=E,F=F,G=G)\n"
        "        elif self.mode!='4-bar':\n"
        "            if self.mode=='Watt II':\n"
        "                rocker_R,rocker_T,_=self.rigid(p['D'],C0,D,C)\n"
        "                E=rocker_R@p['E']+rocker_T\n"
        "            else: E=R@p['E']+T\n"
        "            G=p['G']\n"
        "            F=self.circle(E,G,np.linalg.norm(p['F']-p['E']),np.linalg.norm(p['F']-G),self.side2)\n"
        "            if F is None: return None\n"
        "            R,T,rot=self.rigid(p['E'],p['F'],E,F)\n"
        "            quality=min(quality,self.quality(E,F,G)); j.update(E=E,F=F,G=G)\n"
        "        if abs(theta)<EPS: R=np.eye(2); T=np.zeros(2); rot=0.; j={k:v.copy() for k,v in p.items()}\n"
        "        return R,T,rot,j,quality\n"
        "    def tab_branches(self):\n"
        "        \"\"\"Cache monotonic, closed-connected inverse branches (TAB angle -> AB angle).\n"
        "        A TAB-driven branch ends at a closure limit or first output reversal.\n"
        "        Internal samples are 0.25 degrees; no assembly-branch switching.\n"
        "        \"\"\"\n"
        "        cache=getattr(self,'_tab_branch_cache',None)\n"
        "        if cache is not None:return cache\n"
        "        branches={-1:None,1:None}\n"
        "        for sense in (1,-1):\n"
        "            tab=[0.]; crank=[0.]; direction=0; last_raw=0.; unwrapped=0.\n"
        "            for i in range(1,1441):\n"
        "                theta=sense*i*.25\n"
        "                pose=self.solve(theta)\n"
        "                if pose is None:break\n"
        "                raw=pose[2]\n"
        "                unwrapped+=(raw-last_raw+180.)%360.-180.;last_raw=raw\n"
        "                if not direction:\n"
        "                    if abs(unwrapped)<1e-7:break  # no locally invertible TAB motion (e.g. parallelogram)\n"
        "                    direction=1 if unwrapped>0 else -1\n"
        "                if direction*(unwrapped-tab[-1])<=1e-9:break\n"
        "                tab.append(unwrapped);crank.append(theta)\n"
        "                if abs(unwrapped)>=180.:break\n"
        "            if direction and len(tab)>1:\n"
        "                old=branches[direction]\n"
        "                if old is None or abs(tab[-1])>abs(old[0][-1])+1e-7:\n"
        "                    branches[direction]=(np.asarray(tab),np.asarray(crank))\n"
        "        self._tab_branch_cache=branches\n"
        "        return branches\n"
        "\n"
        "    def solve_tab(self,phi):\n"
        "        \"\"\"Return (internal AB angle, pose) for a prescribed TAB rotation.\"\"\"\n"
        "        phi=float(phi)\n"
        "        if not math.isfinite(phi) or abs(phi)>180.+1e-8:return None\n"
        "        if abs(phi)<EPS:return 0.,self.solve(0.)\n"
        "        direction=1 if phi>0 else -1\n"
        "        branch=self.tab_branches()[direction]\n"
        "        if branch is None:return None\n"
        "        tab,crank=branch\n"
        "        if direction*phi>direction*tab[-1]+1e-8:return None\n"
        "        idx=int(np.searchsorted(direction*tab,direction*phi,side='left'))\n"
        "        idx=max(1,min(idx,len(tab)-1))\n"
        "        left,right=float(crank[idx-1]),float(crank[idx]); ref=float(tab[idx-1])\n"
        "        for _ in range(42):\n"
        "            mid=(left+right)/2.\n"
        "            pose=self.solve(mid)\n"
        "            if pose is None:return None\n"
        "            actual=ref+(pose[2]-ref+180.)%360.-180.\n"
        "            if abs(actual-phi)<1e-8:return mid,(pose[0],pose[1],actual,pose[3],pose[4])\n"
        "            if direction*(actual-phi)<0:left=mid\n"
        "            else:right=mid\n"
        "        mid=(left+right)/2.;pose=self.solve(mid)\n"
        "        if pose is None:return None\n"
        "        actual=ref+(pose[2]-ref+180.)%360.-180.\n"
        "        if abs(actual-phi)>1e-6:return None\n"
        "        return mid,(pose[0],pose[1],actual,pose[3],pose[4])\n"
        "\n"
        "    def serial(self): return {k:v.tolist() for k,v in self.p.items()}\n"
        "\n"
        "def scale_mechanism_points(mode, points, factor, anchor=None):\n"
        "    \"\"\"Uniform similarity transform of every joint, including ground pivots.\"\"\"\n"
        "    factor=float(factor)\n"
        "    if not math.isfinite(factor) or factor<=0:\n"
        "        raise ValueError('Scale factor must be finite and greater than zero.')\n"
        "    fixed=ground_joint_keys(mode)\n"
        "    if not fixed.issubset(points):\n"
        "        raise ValueError('The mechanism is missing one or more fixed pivots.')\n"
        "    if anchor is None:\n"
        "        anchor=np.mean([np.asarray(points[k],float) for k in sorted(fixed)],axis=0)\n"
        "    anchor=np.asarray(anchor,float)\n"
        "    if anchor.shape!=(2,) or not np.isfinite(anchor).all():\n"
        "        raise ValueError('Scale centre must be a finite two-dimensional point.')\n"
        "    return {k:(anchor+factor*(np.asarray(points[k],float)-anchor)).tolist() for k in JOINTS[mode]}\n"
        "\n"
        "\n"
        "def scale_path_samples(m, end, count=41):\n"
        "    \"\"\"Sample the existing closed-connected TAB branch, not an alternate branch.\"\"\"\n"
        "    samples=[]\n"
        "    for angle in np.linspace(0.,float(end),count):\n"
        "        solved=m.solve_tab(angle)\n"
        "        if solved is None:break\n"
        "        samples.append((float(angle),solved[1]))\n"
        "    return samples\n"
        "\n"
        "\n"
        "def path_fit_scale_centre(m, samples):\n"
        "    \"\"\"Least-squares centre minimizing full-size TAB translation error.\n"
        "\n"
        "    Under similarity scaling, T_new=s*T+(1-s)*(I-R)*centre. The TAB skin\n"
        "    itself is not scaled, so at a given angle its displacement error is\n"
        "    identical at every point on it. Fit over the sampled operating branch.\n"
        "    \"\"\"\n"
        "    anchor=np.mean([m.p[k] for k in sorted(ground_joint_keys(m.mode))],axis=0)\n"
        "    if len(samples)<2:return anchor\n"
        "    A=np.vstack([np.eye(2)-pose[0] for _,pose in samples])\n"
        "    b=np.concatenate([pose[1] for _,pose in samples])\n"
        "    fit,_,rank,_=np.linalg.lstsq(A,b,rcond=None)\n"
        "    return fit if rank==2 and np.isfinite(fit).all() else anchor\n"
        "\n"
        "\n"
        "def feasible_scale_centre(m, samples, factor, validate):\n"
        "    \"\"\"Find the closest tested path-fit centre satisfying placement constraints.\n"
        "\n"
        "    Search from the unconstrained least-squares centre toward the ground\n"
        "    centroid, then refine the first feasible interval. This is a bounded\n"
        "    line search, not a global feasibility or collision optimization.\n"
        "    \"\"\"\n"
        "    fit=path_fit_scale_centre(m,samples)\n"
        "    centroid=np.mean([m.p[k] for k in sorted(ground_joint_keys(m.mode))],axis=0)\n"
        "    last_error=None\n"
        "    def trial(t):\n"
        "        nonlocal last_error\n"
        "        anchor=centroid+t*(fit-centroid)\n"
        "        try:\n"
        "            candidate=Mechanism(m.mode,scale_mechanism_points(m.mode,m.serial(),factor,anchor))\n"
        "            validate(candidate)\n"
        "            return anchor,candidate\n"
        "        except ValueError as e:\n"
        "            last_error=e\n"
        "            return None\n"
        "    upper=1.\n"
        "    for t in np.linspace(1.,0.,21):\n"
        "        t=float(t);valid=trial(t)\n"
        "        if valid is not None:\n"
        "            if t==1.:return *valid,False\n"
        "            lower=t\n"
        "            for _ in range(10):\n"
        "                mid=(lower+upper)/2.;test=trial(mid)\n"
        "                if test is not None:lower=mid;valid=test\n"
        "                else:upper=mid\n"
        "            return *valid,True\n"
        "        upper=t\n"
        "    raise ValueError(f'No valid scale centre found between best-fit and ground centroid: {last_error}. Try another scale factor.')\n"
        "\n"
        "\n"
        "def scale_path_deviation(candidate, samples):\n"
        "    \"\"\"Displacement of the unscaled TAB at corresponding rotation angles.\"\"\"\n"
        "    gaps=[]\n"
        "    for angle,old in samples:\n"
        "        solved=candidate.solve_tab(angle)\n"
        "        if solved is None:break\n"
        "        gaps.append(float(np.linalg.norm(solved[1][1]-old[1])))\n"
        "    return dict(count=len(gaps), rms=float(np.sqrt(np.mean(np.square(gaps)))) if gaps else None,\n"
        "                maximum=max(gaps) if gaps else None, endpoint=gaps[-1] if gaps else None)\n"
        "\n"
        "\n"
        "def moving_link_length(m):\n"
        "    ground=ground_joint_keys(m.mode)\n"
        "    return float(sum(np.linalg.norm(m.p[a]-m.p[b]) for a,b in m.links() if not (a in ground and b in ground)))\n"
        "\n"
        "def loop_info(m):\n"
        "    edges=m.links()[:4]\n"
        "    ranked=sorted(edges,key=lambda e:np.linalg.norm(m.p[e[0]]-m.p[e[1]]))\n"
        "    labels=dict(zip(ranked,('s','p','q','l')))\n"
        "    lengths={labels[e]:float(np.linalg.norm(m.p[e[0]]-m.p[e[1]])) for e in edges}\n"
        "    g=lengths['p']+lengths['q']-lengths['s']-lengths['l']\n"
        "    tol=1e-6*lengths['l']; shortest=ranked[0]\n"
        "    tied=abs(lengths['p']-lengths['s'])<=tol\n"
        "    kind=('Change-point (equal sums)' if abs(g)<=tol else 'Non-Grashof / triple rocker' if g<0 else 'Grashof / tied shortest' if tied else {('A','D'):'Grashof / double crank',('A','B'):'Grashof / crank-rocker',('B','C'):'Grashof / double rocker',('C','D'):'Grashof / rocker-crank'}[shortest])\n"
        "    return labels,lengths,g,kind\n"
        "\n"
        "def crossing_pairs(m,j):\n"
        "    \"\"\"Strict interior crossings between distinct rigid bodies, not drawing edges.\"\"\"\n"
        "    def cross(a,b,c):\n"
        "        u=b-a; v=c-a; return float(u[0]*v[1]-u[1]*v[0])\n"
        "    bodies=list(physical_link_segments(m.mode).items()); out=[]\n"
        "    for i,(name_a,edges_a) in enumerate(bodies):\n"
        "        for name_b,edges_b in bodies[i+1:]:\n"
        "            crossed=False\n"
        "            for a,b in edges_a:\n"
        "                for c,d in edges_b:\n"
        "                    if len({a,b,c,d})<4 or not all(k in j for k in (a,b,c,d)):continue\n"
        "                    if cross(j[a],j[b],j[c])*cross(j[a],j[b],j[d])<0 and cross(j[c],j[d],j[a])*cross(j[c],j[d],j[b])<0:crossed=True\n"
        "            if crossed:out.append(crossing_key(name_a,name_b))\n"
        "    return out\n"
        "\n"
        "def effort_at(m,angle,com=None,mass=None,handle=None):\n"
        "    # Derivatives w.r.t. input radians. Central differences never cross a detected closure failure.\n"
        "    h=.01; r=m.solve(angle); a=m.solve(angle-h); b=m.solve(angle+h)\n"
        "    if r is None or a is None or b is None:return None\n"
        "    dphi=math.atan2((b[0]@a[0].T)[1,0],(b[0]@a[0].T)[0,0])/math.radians(2*h)\n"
        "    dy=None if com is None else float(((b[0]@com+b[1])-(a[0]@com+a[1]))[1]/1000/math.radians(2*h))\n"
        "    torque=None if mass is None or dy is None else mass*9.80665*dy\n"
        "    return dphi,dy,torque,None if torque is None or handle is None else torque/handle\n"
        "\n"
        "EXAMPLES={\n"
        " 'Crank-rocker':('4-bar',{'A':(0,0),'D':(4,0),'B':(0,1),'C':(3,2)}),\n"
        " 'Double rocker (non-Grashof)':('4-bar',{'A':(0,0),'D':(4,0),'B':(.5,3),'C':(3.5,2.7)}),\n"
        " 'Double crank':('4-bar',{'A':(0,0),'D':(1,0),'B':(-1,2.5),'C':(2,3)}),\n"
        " 'Crossed four-bar':('4-bar',{'A':(0,0),'D':(4,0),'B':(3,2),'C':(1,2.5)}),\n"
        " 'Parallelogram (lift)':('4-bar',{'A':(0,0),'D':(3,0),'B':(.7,2),'C':(3.7,2)}),\n"
        " 'Watt I (concealed hinge)':('Watt I',{'A':(0,0),'D':(2,0),'B':(.5,-1),'C':(2.4,-.7),'E':(4,.1),'F':(4,-2),'G':(5,-.1)}),\n"
        " 'Watt II':('Watt II',{'A':(0,0),'D':(2,0),'B':(.2,2),'C':(2.1,1.7),'E':(2.8,2.3),'F':(4,2.4),'G':(4.4,0)}),\n"
        " 'Stephenson III':('Stephenson III',{'A':(0,0),'D':(2,0),'B':(.2,2),'C':(2.1,1.7),'E':(1.5,2.7),'F':(4,2.4),'G':(4.4,0)})}\n"
        "\n"
        "class Tip:\n"
        "    def __init__(self,w,text,status):\n"
        "        self.w=w; self.text=text; self.status=status; self.job=None; self.win=None\n"
        "        w.bind('<Enter>',self.enter,add='+'); w.bind('<Leave>',self.leave,add='+'); w.bind('<ButtonPress>',self.leave,add='+')\n"
        "    def enter(self,e):\n"
        "        self.status.set(self.text); self.job=self.w.after(650,self.show)\n"
        "    def show(self):\n"
        "        self.job=None\n"
        "        if not self.w.winfo_exists(): return\n"
        "        self.win=tk.Toplevel(self.w); self.win.wm_overrideredirect(True)\n"
        "        x=min(self.w.winfo_pointerx()+12,self.w.winfo_screenwidth()-360); y=min(self.w.winfo_pointery()+20,self.w.winfo_screenheight()-120)\n"
        "        self.win.wm_geometry(f'+{max(0,x)}+{max(0,y)}')\n"
        "        tk.Label(self.win,text=self.text,background='#fff5d6',justify='left',wraplength=335,relief='solid',borderwidth=1,padx=8,pady=5).pack()\n"
        "    def leave(self,e=None):\n"
        "        if self.job is not None: self.w.after_cancel(self.job); self.job=None\n"
        "        if self.win is not None: self.win.destroy(); self.win=None\n"
        "\n"
        "class App:\n"
        "    def __init__(self,root,folder=None):\n"
        "        self.root=root; self.folder=Path(folder or Path(__file__).resolve().parent)\n"
        "        self.statefile=self.folder/'TAB_Hinge_Groups_V32.json'; self.designfile=self.folder/'TAB_Hinge_Designs_V32.json'; self.manual_limits=(-180.,180.)\n"
        "        df=pd.read_csv(self.folder/'TAB_Hinge_Section.csv'); xy=df[['X','Y']].to_numpy(float)*SCALE\n"
        "        if len(xy)==0 or not np.isfinite(xy).all(): raise ValueError('CSV is empty or contains non-finite coordinates.')\n"
        "        self.origin=np.array([(xy[:,0].min()+xy[:,0].max())/2,xy[:,1].min()]); df[['X','Y']]=xy-self.origin\n"
        "        self.curves={str(k):g[['X','Y']].to_numpy(float) for k,g in df.groupby('CurveID',sort=False)}\n"
        "        self.all_curves=self.curves.copy(); self.deleted=set(); self.undo_stack=[]; self.boundary=None; self.exclusion=None; self.exclusion_enabled=False; self.boundary_pending=None; self.boundary_kind=\"allow\"; self.closed_groups=[]; self.closed_signature=None; self.constraints_enabled=False\n"
        "        self.span=max(1.,float(np.ptp(xy,axis=0).max())); self.assignment=dict.fromkeys(self.curves,'Unassigned'); self.selected=set()\n"
        "        self.geometry_hash=hashlib.sha256((self.folder/'TAB_Hinge_Section.csv').read_bytes()).hexdigest()\n"
        "        self.pivot=np.zeros(2); self.track=None; self.mechanism=None; self.designs=[]; self.drag=None; self.pending=None; self.pick_track=None; self.pick_pivot=False\n"
        "        self.plane_assignments={}; self.pair_clearances={}; self.pool=None; self.pool_mode=None; self.effort_inputs=[\"\",\"\",\"\",\"\"]; self.scan_result=None; self.collision_cache=None; self.last_valid=None; self.active_design=None; self.job=None\n"
        "        self.load_initial()\n"
        "        self.effort_vars=[tk.StringVar(value=v) for v in self.effort_inputs]\n"
        "        self.show_labels=tk.BooleanVar(value=True); self.show_link_labels=self.show_labels; self.show_com=tk.BooleanVar(value=False); self.effort_manual=tk.BooleanVar(value=True)\n"
        "        root.title('Blue Sky Solar | TAB hinge synthesis V18')\n"
        "        sw,sh=root.winfo_screenwidth(),root.winfo_screenheight()\n"
        "        root.geometry(f'{min(1450,max(800,sw-60))}x{min(860,max(570,sh-110))}')\n"
        "        root.minsize(min(980,max(700,sw-60)),min(620,max(480,sh-110)))\n"
        "        self.status=tk.StringVar(value='Classify the geometry, then configure a mechanism.'); self.help=tk.StringVar(value='Hover over controls for instructions.')\n"
        "        self.mode=tk.StringVar(value=self.mechanism.mode if self.mechanism else '4-bar'); self.drive=tk.StringVar(value='Mechanism' if self.mechanism else 'Manual')\n"
        "        self.snap=tk.BooleanVar(value=False); self.snap_refine=tk.BooleanVar(value=False); self.restrict=tk.BooleanVar(value=self.constraints_enabled); self.show_boundary=tk.BooleanVar(value=True); self.restrict_exclusion=tk.BooleanVar(value=self.exclusion_enabled); self.edit=tk.BooleanVar(value=False); self.show_links=tk.BooleanVar(value=True); self.vis={g:tk.BooleanVar(value=True) for g in COLORS}\n"
        "        self.trace={k:tk.BooleanVar(value=False) for k in ['B','C','E','F','G','Left','Right','Sweep']}\n"
        "        self.drive_lo=tk.StringVar(value=f'{self.manual_limits[0]:g}'); self.drive_hi=tk.StringVar(value=f'{self.manual_limits[1]:g}'); self.angle=tk.DoubleVar(value=0); self.manual=[tk.DoubleVar(value=0) for _ in range(3)]\n"
        "        self.lo=tk.StringVar(value='0'); self.hi=tk.StringVar(value='95'); self.step=tk.StringVar(value='1'); self.target=tk.StringVar(value='95'); self.threshold=tk.StringVar(value='25.4'); self.link_half_width=tk.StringVar(value='0'); self.obstacle_half_width=tk.StringVar(value='0'); self.joint_relief_radius=tk.StringVar(value='0'); self.unassigned=tk.BooleanVar(value=True); self.seam=tk.BooleanVar(value=True); self.live=tk.BooleanVar(value=True); self.show_fail_samples=tk.BooleanVar(value=False)\n"
        "        self.selected_joint=tk.StringVar(value='A'); self.x_entry=tk.StringVar(); self.y_entry=tk.StringVar(); self.name=tk.StringVar(value='Candidate 01'); self.refine_step=tk.StringVar(value='10')\n"
        "        self.quick_collision=tk.StringVar(value='No collision check yet.'); self.collision_label=tk.StringVar(value='No collision scan yet.'); self.guidance=tk.StringVar(value='Run a scan, then save a candidate to compare alternatives.')\n"
        "        # Shared UI state must exist before any tab binds to it.\n"
        "        self.pose_info=tk.StringVar(master=root,value='Closed pose')\n"
        "        self.compact_pose=tk.StringVar(master=root,value='Closed pose')\n"
        "        self.drive_limit_label=tk.StringVar(master=root,value=f'Active limits: {self.manual_limits[0]:g}° to {self.manual_limits[1]:g}°')\n"
        "        self.manual_widgets=[];self.manual_window=None\n"
        "        top=ttk.Frame(root,padding=(8,4)); top.grid(row=0,column=0,sticky='ew'); ttk.Label(top,textvariable=self.status,font=('Segoe UI',11,'bold'),wraplength=1250).pack(anchor='w'); ttk.Label(top,textvariable=self.help,foreground='#44546a',wraplength=1250).pack(anchor='w')\n"
        "        main=ttk.Panedwindow(root,orient='horizontal'); main.grid(row=1,column=0,sticky='nsew',padx=6,pady=3); root.grid_rowconfigure(1,weight=1); root.grid_columnconfigure(0,weight=1)\n"
        "        left=ttk.Frame(main); right=ttk.Frame(main,width=500); main.add(left,weight=3); main.add(right,weight=2); left.grid_columnconfigure(0,weight=1); left.grid_rowconfigure(0,weight=1,minsize=80)\n"
        "        self.fig=Figure(figsize=(5.4,3.2),dpi=100); self.ax=self.fig.add_subplot(111); self.fig.subplots_adjust(left=.10,right=.97,bottom=.10,top=.94)\n"
        "        self.ax.set_aspect('equal',adjustable='box'); self.ax.set_xlabel('X [mm]'); self.ax.set_ylabel('Y [mm]'); self.ax.grid(alpha=.23); self.ax.xaxis.set_major_locator(MultipleLocator(max(10,round(self.span/10/10)*10))); self.ax.yaxis.set_major_locator(MultipleLocator(max(10,round(self.span/10/10)*10)))\n"
        "        self.ax.axhline(0,c='#bbbbbb',lw=.7); self.ax.axvline(0,c='#bbbbbb',lw=.7)\n"
        "        self.lines={k:self.ax.plot(*p.T,lw=1.5)[0] for k,p in self.all_curves.items()}\n"
        "        self.boundary_artist,=self.ax.plot([],[],color='#009b75',ls='-.',lw=1.5,zorder=3,label='Placement boundary')\n"
        "        self.exclusion_artist,=self.ax.plot([],[],color='#c02669',ls='--',lw=1.8,zorder=3,label='Excluded mounting region')\n"
        "        self.com_artist,=self.ax.plot([],[],marker='*',ls='none',color='#6d28d9',ms=12,zorder=13,label='TAB centre of mass')\n"
        "        self.selected_artist,=self.ax.plot([],[],'o',mfc='none',mec='#b600d0',mew=2,ms=14,zorder=13)\n"
        "        self.contact_artist,=self.ax.plot([],[],ls='none',marker='x',color='#e00020',ms=11,mew=2.5,zorder=20)\n"
        "        self.link_artist=LineCollection([],linewidths=2.5,zorder=8); self.ax.add_collection(self.link_artist)\n"
        "        self.joint_artist,=self.ax.plot([],[],'o',mfc='white',mec='#202020',ms=6,zorder=10); self.ground_artist,=self.ax.plot([],[],'s',mfc='#334155',mec='#f59e0b',mew=1.4,ms=8,zorder=11); self.tab_joint_artist,=self.ax.plot([],[],'^',mfc='#2563eb',mec='white',mew=1.1,ms=9,zorder=12); self.joint_labels={k:self.ax.annotate(k,(0,0),xytext=(5,5),textcoords='offset points',weight='bold',zorder=11,visible=False) for k in 'ABCDEFG'}\n"
        "        self.link_labels=[self.ax.annotate('',(0,0),xytext=(0,-12),textcoords='offset points',ha='center',fontsize=8,color='#222222',bbox=dict(fc='white',ec='none',alpha=.8),zorder=12,visible=False) for _ in range(10)]\n"
        "        self.pool_art,=self.ax.plot([],[],'o',mfc='white',mec='#9333ea',ms=7,zorder=13)\n"
        "        self.pool_labels=[self.ax.annotate(str(i+1),(0,0),xytext=(6,6),textcoords='offset points',color='#9333ea',zorder=14,visible=False) for i in range(7)]\n"
        "        self.trace_art={k:self.ax.plot([],[],ls='--',lw=1.8,color=c,zorder=6)[0] for k,c in TRACE_COLORS.items()}\n"
        "        self.sweep=LineCollection([],colors=COLORS['TAB'],alpha=.17,lw=.7,zorder=1); self.ax.add_collection(self.sweep)\n"
        "        self.hit_artist,=self.ax.plot([],[],ls='none',marker='x',c='#d32239',ms=4,mew=1,zorder=9)\n"
        "        self.near_artist,=self.ax.plot([],[],ls='none',marker='x',color='#e07800',ms=9,mew=2,zorder=19)\n"
        "        self.hit_outline=LineCollection([],colors='#e00020',linewidths=3,zorder=7); self.ax.add_collection(self.hit_outline)\n"
        "        self.track_art=[self.ax.plot([],[],'D',c=TRACE_COLORS[k],ms=5,zorder=9)[0] for k in ('Left','Right')]\n"
        "        from matplotlib.lines import Line2D\n"
        "        self.ax.legend(handles=[Line2D([0],[0],color=c,lw=2,label=g) for g,c in COLORS.items()]+[Line2D([0],[0],marker='x',ls='none',color='#e00020',mew=2,label='Collision'),Line2D([0],[0],marker='x',ls='none',color='#e07800',mew=2,label='Low clearance'),Line2D([0],[0],marker='o',mfc='white',mec='#202020',ls='none',label='Moving joint'),Line2D([0],[0],marker='s',mfc='#334155',mec='#f59e0b',ls='none',label='Ground pivot'),Line2D([0],[0],marker='^',mfc='#2563eb',mec='white',ls='none',label='TAB attachment'),Line2D([0],[0],marker='o',mfc='none',mec='#b600d0',ls='none',label='Selected joint')],loc='upper center',bbox_to_anchor=(.5,1.14),ncol=4,fontsize=8,frameon=False)\n"
        "        self.fig.subplots_adjust(left=.10,right=.97,bottom=.13,top=.82)\n"
        "        self.canvas=FigureCanvasTkAgg(self.fig,master=left); self.canvas.get_tk_widget().grid(row=0,column=0,sticky='nsew'); self.toolbar=NavigationToolbar2Tk(self.canvas,left,pack_toolbar=False); self.toolbar.grid(row=1,column=0,sticky='ew')\n"
        "        global_tools=ttk.Frame(left,padding=(4,1)); global_tools.grid(row=2,column=0,sticky='ew')\n"
        "        self.label_button=self.button(global_tools,'Hide labels',self.toggle_labels,'Clear or restore all joint IDs, link lengths and picked-point numbers. Available on every tab.'); self.label_button.pack(side='left')\n"
        "        self.drag_button=self.button(global_tools,'✥ Drag joints: OFF',self.toggle_drag,'Toggle click-and-drag joint editing from any tab. Automatically resets to the closed pose.'); self.drag_button.pack(side='left',padx=6)\n"
        "        self.edit.trace_add('write',lambda *_:self.update_drag_button())\n"
        "        self.global_plot_panel=ttk.Frame(left,padding=(4,1)); self.global_plot_panel.grid(row=3,column=0,sticky='ew')\n"
        "        self.canvas.mpl_connect('button_press_event',self.click); self.canvas.mpl_connect('motion_notify_event',self.motion); self.canvas.mpl_connect('button_release_event',self.release)\n"
        "        self.tabs=ttk.Notebook(right); self.tabs.pack(fill='both',expand=True)\n"
        "        self.tab_ids={}\n"
        "        for attr,n in [('geo','Geometry'),('mech','Mechanism'),('analysis','Paths / checks'),('library','Designs'),('effort','Effort')]:\n"
        "            outer=ttk.Frame(self.tabs); self.tabs.add(outer,text=n)\n"
        "            f=self.make_scroll_tab(outer)\n"
        "            setattr(self,attr,f); self.tab_ids[attr]=str(outer)\n"
        "        self.build_geometry(); self.build_mechanism(); self.build_analysis(); self.build_library(); self.build_effort(); self.build_global_drive(self.global_plot_panel); self.tabs.bind('<<NotebookTabChanged>>',self.tab_changed)\n"
        "        self.root.bind('<Escape>',self.cancel_picking)\n"
        "        bottom=ttk.Frame(root,padding=(8,5)); bottom.grid(row=2,column=0,sticky='ew'); self.button(bottom,'Fit visible geometry',self.fit,'Fit all currently visible geometry and overlays.').pack(side='left'); self.button(bottom,'Save project',self.save_state,'Save groups, joints and tracking points; candidates are saved separately.').pack(side='left'); ttk.Label(bottom,text=f'CSV: {len(self.curves)} curves | scale {SCALE:g} | width {np.ptp(xy[:,0]):.1f} mm').pack(side='right')\n"
        "        self.update_joint_table(); self.update_library(); self.refresh(); self.fit()\n"
        "        if self.mechanism: self.tabs.select(self.tab_ids['mech'])\n"
        "    def make_scroll_tab(self,outer):\n"
        "        outer.grid_rowconfigure(0,weight=1);outer.grid_columnconfigure(0,weight=1)\n"
        "        c=tk.Canvas(outer,highlightthickness=0,background='#f0f0f0',width=420,height=300)\n"
        "        v=ttk.Scrollbar(outer,orient='vertical',command=c.yview);h=ttk.Scrollbar(outer,orient='horizontal',command=c.xview)\n"
        "        c.grid(row=0,column=0,sticky='nsew');v.grid(row=0,column=1,sticky='ns');h.grid(row=1,column=0,sticky='ew')\n"
        "        c.configure(yscrollcommand=v.set,xscrollcommand=h.set)\n"
        "        f=ttk.Frame(c,padding=7);win=c.create_window((0,0),window=f,anchor='nw')\n"
        "        def resize(event=None):\n"
        "            width=max(180,c.winfo_width()-18)\n"
        "            def wrap(widget):\n"
        "                for child in widget.winfo_children():\n"
        "                    if isinstance(child,ttk.Label):\n"
        "                        try:\n"
        "                            if int(child.cget('wraplength'))>0 and int(child.cget('wraplength'))!=width:child.configure(wraplength=width)\n"
        "                        except (ValueError,tk.TclError):pass\n"
        "                    elif isinstance(child,ttk.Frame):wrap(child)\n"
        "            wrap(f)\n"
        "            desired=max(c.winfo_width(),f.winfo_reqwidth())\n"
        "            if int(float(c.itemcget(win,'width') or 0))!=desired:c.itemconfigure(win,width=desired)\n"
        "            c.configure(scrollregion=c.bbox('all'))\n"
        "        f.bind('<Configure>',resize);c.bind('<Configure>',resize)\n"
        "        def wheel(event):\n"
        "            if getattr(event,'num',0)==4:delta=-1\n"
        "            elif getattr(event,'num',0)==5:delta=1\n"
        "            elif not event.delta:return\n"
        "            else:delta=-int(event.delta/120) if abs(event.delta)>=120 else (-1 if event.delta>0 else 1)\n"
        "            if event.state & 1:c.xview_scroll(delta,'units')\n"
        "            else:c.yview_scroll(delta,'units')\n"
        "            return 'break'\n"
        "        def bind_wheel(widget):\n"
        "            if not isinstance(widget,(ttk.Treeview,tk.Text,ttk.Combobox,ttk.Scale)):\n"
        "                for ev in ('<MouseWheel>','<Button-4>','<Button-5>'):widget.bind(ev,wheel)\n"
        "            for child in widget.winfo_children():bind_wheel(child)\n"
        "        c.bind('<Map>',lambda e:bind_wheel(f),add='+')\n"
        "        for ev in ('<MouseWheel>','<Button-4>','<Button-5>'):c.bind(ev,wheel)\n"
        "        return f\n"
        "\n"
        "    def button(self,parent,label,cmd,tip):\n"
        "        b=ttk.Button(parent,text=label,command=cmd); Tip(b,tip,self.help); return b\n"
        "    def check(self,parent,label,var,cmd,tip):\n"
        "        b=ttk.Checkbutton(parent,text=label,variable=var,command=cmd); Tip(b,tip,self.help); return b\n"
        "    def heading(self,parent,text): ttk.Label(parent,text=text,font=('Segoe UI',11,'bold')).pack(anchor='w',pady=(8,3))\n"
        "    def note(self,parent,text): ttk.Label(parent,text=text,wraplength=445,justify='left').pack(anchor='w',pady=3)\n"
        "    def row(self,parent): f=ttk.Frame(parent); f.pack(fill='x',pady=3); return f\n"
        "    def build_geometry(self):\n"
        "        self.heading(self.geo,'1. Assign curves / colour key'); self.note(self.geo,'Left-click a curve to select; right-click selects all nearby curves. Pink = selected. Assign at the closed pose.')\n"
        "        self.group=tk.StringVar(value='TAB')\n"
        "        for g,c in COLORS.items():\n"
        "            f=self.row(self.geo); tk.Label(f,text='  ',bg=c,width=3).pack(side='left',padx=(0,6)); rb=ttk.Radiobutton(f,text=g,value=g,variable=self.group); rb.pack(side='left'); self.check(f,'Visible',self.vis[g],self.refresh,'Show or hide this component. Collision still uses its physical geometry.').pack(side='right')\n"
        "        f=self.row(self.geo); self.button(f,'Assign selection',self.assign,'Assign all pink curves to the selected component.').pack(side='left'); self.button(f,'Clear selection',self.clear_selection,'Deselect without modifying classifications.').pack(side='left',padx=4)\n"
        "        f=self.row(self.geo); self.button(f,'Show all',lambda:self.set_visibility(True),'Enable all component checkboxes.').pack(side='left'); self.button(f,'Hide all',lambda:self.set_visibility(False),'Disable all component checkboxes; linkage visibility is separate.').pack(side='left',padx=4)\n"
        "        self.group_counts=tk.StringVar(); ttk.Label(self.geo,textvariable=self.group_counts,wraplength=440).pack(anchor='w',pady=5)\n"
        "        f=self.row(self.geo); self.button(f,'Delete selected curves',self.delete_curves,'Exclude selected curves from plotting, snapping and collision; original CSV stays unchanged.').pack(side='left'); self.button(f,'Undo delete',self.undo_delete,'Restore the last deleted batch with its original assignments.').pack(side='left',padx=4); self.button(f,'Restore all',self.restore_curves,'Restore every excluded curve.').pack(side='left')\n"
        "        self.button(self.geo,'Delete ALL unassigned curves',self.delete_unassigned,'Exclude every unassigned curve, even hidden ones. Undo restores the entire batch.').pack(anchor='w',pady=4)\n"
        "        self.button(self.geo,'Mark as closed',self.mark_closed,'Accept existing contacts at the original closed pose only.').pack(anchor='w',pady=4)\n"
        "        self.button(self.geo,'Configure collision planes',self.edit_planes,'Assign geometry groups and physical links to depth planes.').pack(anchor='w',pady=3)\n"
        "        self.build_boundary_controls(self.geo,'2. Closed mounting region')\n"
        "    def build_boundary_controls(self,parent,title):\n"
        "        self.heading(parent,title); f=self.row(parent); self.button(f,'Auto outline',self.auto_boundary,'Build polygon from assigned TAB and BAB; if there are gaps use Draw boundary.').pack(side='left'); self.button(f,'Draw boundary',self.start_boundary,'Click polygon vertices around permissible region; right-click to finish.').pack(side='left',padx=3); self.button(f,'Clear boundary',self.clear_boundary,'Remove placement region and disable its restriction.').pack(side='left')\n"
        "        f=self.row(parent); self.check(f,'Restrict joints inside',self.restrict,self.constraint_changed,'Enforce region for every closed-position joint and optimizer candidate. Moving joints can leave it while opening.').pack(side='left'); self.check(f,'Show both boundaries',self.show_boundary,self.refresh,'Show allowed (green) and excluded (magenta) placement polygons.').pack(side='left',padx=4)\n"
        "        self.heading(parent,'Excluded mounting region (e.g. roll cage)')\n"
        "        f=self.row(parent); self.button(f,'Draw exclusion',lambda:self.start_boundary('exclude'),'Click a forbidden polygon; right-click to finish.').pack(side='left'); self.button(f,'Auto roll cage',self.auto_exclusion,'Build a closed forbidden polygon from roll cage curves.').pack(side='left',padx=4); self.button(f,'Clear exclusion',self.clear_exclusion,'Remove the forbidden polygon.').pack(side='left')\n"
        "        self.check(parent,'Exclude joints inside / on boundary',self.restrict_exclusion,self.constraint_changed,'Reject closed-position joint placement inside or on the forbidden polygon, including optimizer moves.').pack(anchor='w')\n"
        "        if not hasattr(self,'region_status'): self.region_status=tk.StringVar()\n"
        "        ttk.Label(parent,textvariable=self.region_status,wraplength=445,justify='left').pack(anchor='w')\n"
        "    def slider(self,parent,name,var,lo,hi):\n"
        "        f=self.row(parent)\n"
        "        ttk.Label(f,text=name,width=18).pack(side='left')\n"
        "        val=ttk.Label(f,width=8);val.pack(side='right')\n"
        "        s=ttk.Scale(f,from_=lo,to=hi,variable=var,command=lambda _:self.refresh())\n"
        "        s.pack(side='left',fill='x',expand=True)\n"
        "        def update_value(*_):\n"
        "            if val.winfo_exists():val.configure(text=f'{var.get():.1f}')\n"
        "        trace_id=var.trace_add('write',update_value)\n"
        "        def remove_trace(event):\n"
        "            if event.widget is val:\n"
        "                try:var.trace_remove('write',trace_id)\n"
        "                except tk.TclError:pass\n"
        "        val.bind('<Destroy>',remove_trace,add='+')\n"
        "        update_value()\n"
        "        Tip(s,name+'; move the slider to update the current pose.',self.help)\n"
        "        return s\n"
        "    def build_mechanism(self):\n"
        "        self.heading(self.mech,'1. Choose topology'); f=self.row(self.mech)\n"
        "        for m in JOINTS: ttk.Radiobutton(f,text=m,value=m,variable=self.mode,command=self.change_topology).pack(side='left',padx=3)\n"
        "        self.note(self.mech,'Ground pivots are squares; TAB mounting pivots are blue triangles; other moving joints are white circles. Purple link = rigid TAB carrier (exempt from TAB contact). 4-bar: TAB on BC. Watt I: TAB on EG, moving ternaries BCE/DCF; A and D fixed. Watt II / Stephenson III: TAB on EF; A, D, G fixed.')\n"
        "        f=self.row(self.mech); self.button(f,'Pick all joints',self.start_setup,'Click joints in the listed order at the closed pose.').pack(side='left'); self.button(f,'Edit by coordinates',self.start_numeric,'Open the coordinate table for a new or existing mechanism.').pack(side='left',padx=4); self.button(f,'Scale mechanism…',self.scale_current_mechanism,'Uniformly scale all joints, including ground pivots, while preserving link ratios. Preview TAB path deviation.').pack(side='left',padx=4)\n"
        "        f=self.row(self.mech); self.button(f,'Clear all points',self.clear_points,'Remove current linkage and cancel picking; saved candidates and geometry remain.').pack(side='left'); self.check(f,'Snap to aerobody',self.snap,lambda:None,'Optional mouse snap within 12 pixels of assigned TAB/BAB curves; numeric coordinates remain exact.').pack(side='left',padx=4)\n"
        "        self.check(self.mech,'Drag joints (closed pose only)',self.edit,self.set_edit,'Enable editing; drag a joint marker, release to validate and update traces.').pack(anchor='w'); self.check(self.mech,'Show links and joints',self.show_links,self.refresh,'Toggle linkage independently from body geometry.').pack(anchor='w')\n"
        "        f=self.row(self.mech); self.button(f,'Mechanism examples',self.examples,'Preview standard configurations and optionally load a scaled seed.').pack(side='left'); self.button(f,'Pick points, then connect',self.start_pool,'Place unlabeled points in any order, then connect them into a supported topology.').pack(side='left',padx=4)\n"
        "        self.heading(self.mech,'2. Joint coordinates [mm]'); self.joint_table=ttk.Treeview(self.mech,columns=('joint','x','y','role'),show='headings',height=7,selectmode='browse')\n"
        "        for k,n,w in [('joint','Joint',42),('x','X',75),('y','Y',75),('role','Closed-position role',180)]: self.joint_table.heading(k,text=n); self.joint_table.column(k,width=w,stretch=k=='role')\n"
        "        self.joint_table.pack(fill='x'); self.joint_table.bind('<<TreeviewSelect>>',self.select_joint)\n"
        "        f=self.row(self.mech); ttk.Label(f,text='Joint').pack(side='left'); self.joint_combo=ttk.Combobox(f,textvariable=self.selected_joint,values=JOINTS[self.mode.get()],width=4,state='readonly'); self.joint_combo.pack(side='left'); self.joint_combo.bind('<<ComboboxSelected>>',lambda _:self.fill_joint()); ttk.Label(f,text='Y').pack(side='left'); ttk.Entry(f,textvariable=self.x_entry,width=9).pack(side='left'); ttk.Label(f,text='Z').pack(side='left'); ttk.Entry(f,textvariable=self.y_entry,width=9).pack(side='left'); self.button(f,'Apply',self.apply_joint,'Change selected closed joint coordinate and recalculate link lengths.').pack(side='left',padx=3)\n"
        "        self.lengths=tk.StringVar(); ttk.Label(self.mech,textvariable=self.lengths,wraplength=445).pack(anchor='w',pady=4)\n"
        "        self.link_table=ttk.Treeview(self.mech,columns=('edge','rank','len','ratio'),show='headings',height=4)\n"
        "        for k,n,w in [('edge','Segment',75),('rank','Rank',55),('len','Length mm',90),('ratio','Length / s',95)]:self.link_table.heading(k,text=n);self.link_table.column(k,width=w)\n"
        "        self.link_table.pack(fill='x'); self.class_info=tk.StringVar(); ttk.Label(self.mech,textvariable=self.class_info,wraplength=445,justify='left').pack(anchor='w')\n"
        "        self.button(self.mech,'Configure collision planes',self.edit_planes,'Assign the active mechanism links to depth planes.').pack(anchor='w',pady=3)\n"
        "        self.build_boundary_controls(self.mech,'3. Closed mounting region')\n"
        "    def build_global_drive(self,parent):\n"
        "        f=self.row(parent)\n"
        "        for label,cmd,tip in [('Mechanism',lambda:self.set_drive('Mechanism'),'Drive linkage.'),('Manual…',self.open_manual_axes,'Manual TAB translation and rotation.'),('Reset 0°',self.reset,'Return to closed pose.'),('Limits…',self.edit_drive_limits,'Set drive limits.'),('Safe range',self.use_safe_limits,'Use last sampled safe interval.')]:\n"
        "            self.button(f,label,cmd,tip).pack(side='left',padx=1)\n"
        "        self.wrap_control_row(f)\n"
        "        self.input_widget=self.slider(parent,'TAB Δφ [deg]',self.angle,*self.manual_limits)\n"
        "        f=self.row(parent)\n"
        "        for label,cmd,tip in [('Edit XY',self.quick_edit_coordinates,'Edit joint coordinates.'),('Refine',self.refine,'Optimize selected joint.'),('Scan',self.run_scan,'Scan entire motion range.'),('First fail',self.jump_failure,'Inspect first failure.'),('Clearances',self.edit_pair_clearances,'Pair-specific clearance settings.'),('Scan range',self.edit_scan_range,'Configure full motion range.')]:\n"
        "            self.button(f,label,cmd,tip).pack(side='left',padx=1)\n"
        "        self.wrap_control_row(f)\n"
        "        f=self.row(parent)\n"
        "        for label,var,cmd in [('Live',self.live,self.refresh),('Links',self.show_links,self.refresh),('Snap',self.snap,lambda:None),('Bounds',self.show_boundary,self.refresh),('Fails',self.show_fail_samples,self.refresh)]:\n"
        "            self.check(f,label,var,cmd,label).pack(side='left',padx=1)\n"
        "        self.button(f,'Bodies…',self.open_body_visibility,'Toggle body groups and legend.').pack(side='left')\n"
        "        self.wrap_control_row(f)\n"
        "        f=self.row(parent);ttk.Label(f,text='Paths:').pack(side='left')\n"
        "        for key in ('B','C','E','F','G','Left','Right','Sweep'):\n"
        "            self.check(f,{'Left':'L','Right':'R'}.get(key,key),self.trace[key],self.update_traces,'Toggle '+key+' trajectory or sweep.').pack(side='left',padx=1)\n"
        "        self.button(f,'Clear',self.hide_paths,'Hide paths without clearing scans.').pack(side='left')\n"
        "        self.wrap_control_row(f)\n"
        "        ttk.Label(parent,textvariable=self.compact_pose,width=1).pack(anchor='w',fill='x')\n"
        "        ttk.Label(parent,textvariable=self.quick_collision,foreground='#8b2020',width=1).pack(anchor='w',fill='x')\n"
        "\n"
        "    def wrap_control_row(self,row):\n"
        "        children=list(row.winfo_children())\n"
        "        for child in children:child.pack_forget()\n"
        "        last=[None]\n"
        "        def layout(event=None):\n"
        "            width=max(100,row.winfo_width())\n"
        "            sizes=tuple((child.winfo_reqwidth()+4,child.winfo_reqheight()+2) for child in children)\n"
        "            signature=(width,sizes)\n"
        "            if signature==last[0]:return\n"
        "            last[0]=signature\n"
        "            x=y=height=0\n"
        "            for child,(cw,ch) in zip(children,sizes):\n"
        "                if x and x+cw>width:y+=height;x=height=0\n"
        "                child.place(x=x+2,y=y+1);x+=cw;height=max(height,ch)\n"
        "            row.configure(height=max(1,y+height))\n"
        "        row.bind('<Configure>',layout);row.after_idle(layout)\n"
        "\n"
        "    def open_manual_axes(self):\n"
        "        if self.drive.get()!='Manual':self.set_drive('Manual')\n"
        "        if self.manual_window is not None and self.manual_window.winfo_exists():\n"
        "            self.manual_window.lift();return\n"
        "        w=tk.Toplevel(self.root);w.title('Manual TAB motion');w.transient(self.root);self.manual_window=w\n"
        "        self.button(w,'Pick rotation pivot',self.start_pivot,'Select the closed-pose pivot.').pack(anchor='w',padx=6)\n"
        "        self.manual_widgets=[]\n"
        "        for name,var,limits in zip(['X shift [mm]','Y shift [mm]','Rotation [deg]'],self.manual,[(-self.span,self.span),(-self.span,self.span),(-180,180)]):\n"
        "            self.manual_widgets.append(self.slider(w,name,var,*limits))\n"
        "        def close():\n"
        "            self.manual_widgets=[];self.manual_window=None;w.destroy()\n"
        "        w.protocol('WM_DELETE_WINDOW',close)\n"
        "        self.button(w,'Reset',self.reset,'Reset the closed pose.').pack(anchor='w',padx=6,pady=4)\n"
        "        w.geometry('400x190')\n"
        "\n"
        "    def edit_scan_range(self):\n"
        "        w=tk.Toplevel(self.root);w.title('TAB rotation scan range');w.transient(self.root)\n"
        "        for label,var in [('From [deg]',self.lo),('To [deg]',self.hi),('Step [deg]',self.step),('Target TAB [deg]',self.target)]:\n"
        "            f=self.row(w);ttk.Label(f,text=label,width=20).pack(side='left');ttk.Entry(f,textvariable=var,width=9).pack(side='left')\n"
        "        self.button(w,'Apply',self.settings_changed,'Validate and apply scan settings.').pack(side='left',padx=6,pady=5)\n"
        "        self.button(w,'Done',w.destroy,'Close range controls.').pack(side='right',padx=6,pady=5)\n"
        "\n"
        "    def open_body_visibility(self):\n"
        "        w=tk.Toplevel(self.root);w.title('Body visibility');w.transient(self.root)\n"
        "        for name,var in self.vis.items():\n"
        "            self.check(w,name,var,self.refresh,'Visibility only; collision checks are unchanged.').pack(anchor='w',padx=8,pady=2)\n"
        "        def toggle_legend():\n"
        "            legend=self.ax.get_legend();legend.set_visible(not legend.get_visible());self.canvas.draw_idle()\n"
        "        self.button(w,'Toggle legend',toggle_legend,'Toggle plot legend.').pack(anchor='w',padx=8,pady=4)\n"
        "        self.button(w,'Done',w.destroy,'Close visibility panel.').pack(anchor='e',padx=8,pady=4)\n"
        "\n"
        "    def quick_edit_coordinates(self):\n"
        "        if self.mechanism:self.mode.set(self.mechanism.mode)\n"
        "        self.start_numeric()\n"
        "\n"
        "    def hide_paths(self):\n"
        "        for v in self.trace.values():v.set(False)\n"
        "        self.update_traces()\n"
        "\n"
        "    def edit_drive_limits(self):\n"
        "        w=tk.Toplevel(self.root); w.title('Drive limits'); w.transient(self.root)\n"
        "        self.note(w,'TAB rotation slider limits are independent from the full-motion scan range. The reachable interval is calculated from the closed-connected linkage branches.')\n"
        "        f=self.row(w)\n"
        "        for title,var in [('Min °',self.drive_lo),('Max °',self.drive_hi)]:\n"
        "            ttk.Label(f,text=title).pack(side='left'); ttk.Entry(f,textvariable=var,width=8).pack(side='left',padx=3)\n"
        "        self.button(f,'Apply',self.apply_drive_limits,'Set manual drive limits.').pack(side='left')\n"
        "        f=self.row(w)\n"
        "        for label,cmd in [('Use scan range',self.use_scan_limits),('Use safe range',self.use_safe_limits),('Reset limits',self.reset_drive_limits),('Reachable range',self.use_reachable_limits)]:\n"
        "            self.button(f,label,cmd,label).pack(side='left',padx=2)\n"
        "        ttk.Label(w,textvariable=self.drive_limit_label).pack(anchor='w')\n"
        "        ttk.Button(w,text='Done',command=w.destroy).pack(pady=6)\n"
        "\n"
        "    def build_analysis(self):\n"
        "        self.heading(self.analysis,'1. Trajectory overlays'); f=self.row(self.analysis)\n"
        "        for k in ('B','C','E','F','G'): self.check(f,k,self.trace[k],self.update_traces,f'Trace moving joint {k}; E/F exist only in six-bar mode; G moves only in Watt I.').pack(side='left',padx=2)\n"
        "        f=self.row(self.analysis)\n"
        "        for k in ('Left','Right','Sweep'): self.check(f,'TAB '+k,self.trace[k],self.update_traces,'Toggle sampled TAB endpoint path or outline sweep.').pack(side='left',padx=2)\n"
        "        f=self.row(self.analysis); self.button(f,'Pick TAB endpoints',self.start_track,'Click two points on the closed TAB; they will be snapped to its curves.').pack(side='left'); self.button(f,'Auto endpoints',self.auto_track,'Use leftmost and rightmost assigned TAB coordinates.').pack(side='left',padx=4)\n"
        "        self.heading(self.analysis,'2. TAB rotation range / evaluation settings'); f=self.row(self.analysis)\n"
        "        for title,var in [('TAB from °',self.lo),('To °',self.hi),('Step °',self.step)]: ttk.Label(f,text=title).pack(side='left'); ttk.Entry(f,textvariable=var,width=6).pack(side='left',padx=(2,6))\n"
        "        f=self.row(self.analysis)\n"
        "        for title,var in [('Target TAB °',self.target),('Global clearance mm',self.threshold)]: ttk.Label(f,text=title).pack(side='left'); ttk.Entry(f,textvariable=var,width=8).pack(side='left',padx=3)\n"
        "        f=self.row(self.analysis)\n"
        "        for title,var in [('Link half-width mm',self.link_half_width),('Obstacle half-width mm',self.obstacle_half_width)]: ttk.Label(f,text=title).pack(side='left'); ttk.Entry(f,textvariable=var,width=7).pack(side='left',padx=3)\n"
        "        f=self.row(self.analysis)\n"
        "        for title,var in [('Joint relief radius mm',self.joint_relief_radius)]: ttk.Label(f,text=title).pack(side='left'); ttk.Entry(f,textvariable=var,width=7).pack(side='left',padx=3)\n"
        "        self.note(self.analysis,'Rigid ternary links are grouped as one body. TAB checks every non-carrier link regardless of plane. Other objects sharing any plane are checked; disjoint planes assume adequate out-of-plane separation. TAB, BAB, roll cage, chassis and other obstacle groups default to ALL. Link and obstacle half-widths buffer their respective curves; set them to half the physical member thickness where CAD lines represent centre-lines. Joint relief radius adds to the local inward TAB pin footprint, including recessed pins; real centreline crossings still fail. Ground-mounted links may ignore chassis/internal support projections. Clearance applies outside those zones. Closed TAB/BAB contours are filled as 2D obstacles; roll-cage and other structure curves remain members.')\n"
        "        self.button(self.analysis,'Pair-specific clearances…',self.edit_pair_clearances,'Set absolute surface-to-surface clearances; pair overrides replace the global default.').pack(anchor='w',pady=3)\n"
        "        self.button(self.analysis,'Apply range / settings',self.settings_changed,'Validate settings and refresh overlays. A new scan is required.').pack(anchor='w')\n"
        "        self.button(self.analysis,'Configure collision planes',self.edit_planes,'Assign physical links and body groups to one or multiple depth planes. ALL means every plane.').pack(anchor='w',pady=3)\n"
        "        self.heading(self.analysis,'3. Collision diagnostics'); ttk.Label(self.analysis,textvariable=self.pose_info,wraplength=445,justify='left').pack(anchor='w'); self.check(self.analysis,'Live check at current pose',self.live,self.refresh,'Show actual current TAB clearance and contacting components.').pack(anchor='w'); self.check(self.analysis,'Include unassigned geometry',self.unassigned,self.settings_changed,'Treat unassigned curves as stationary; duplicates may cause false hits.').pack(anchor='w'); self.check(self.analysis,'Permit TAB/BAB seam at exactly 0°',self.seam,self.settings_changed,'Allow the TAB body to touch BAB at the closed reference only. Moving linkage bars are still checked against BAB at 0° and throughout motion.').pack(anchor='w')\n"
        "        self.note(self.analysis,'Scan and drive angles are TAB rotation relative to the closed pose. The solver follows the monotonic branch with the greatest reachable TAB travel for each direction. Separate AB angles are internal kinematic coordinates.')\n"
        "        self.note(self.analysis,'Trace key: B orange, C green, E ochre, F magenta, G violet, TAB left purple, TAB right cyan; sweep blue.')\n"
        "        f=self.row(self.analysis); self.button(f,'Mark as closed',self.mark_closed,'Reset to original pose and explicitly accept existing contact groups at exactly zero input only.').pack(side='left'); self.button(f,'Clear closed allowance',self.clear_closed,'Remove explicitly accepted closed contacts.').pack(side='left',padx=4)\n"
        "        self.check(self.analysis,'Show failed TAB samples',self.show_fail_samples,self.refresh,'Optional small red crosses along the B trajectory; off by default to avoid clutter.').pack(anchor='w')\n"
        "        self.note(self.analysis,'Red X = physical overlap; orange X = clearance violation without intersection. Checks include TAB vs stationary geometry, every moving link vs TAB and every stationary group, regardless of TAB/link planes, and distinct rigid-link pairs that share planes. Ground-reference segments are excluded; the TAB carrier is checked against everything except its attached TAB. Inward TAB pin contact is allowed locally, including recessed pin footprints; centreline crossings remain prohibited. Ground-mounted links can ignore chassis/internal structure projections. Hidden components are still checked.'); self.button(self.analysis,'RUN COLLISION SCAN',self.run_scan,'Scan from closed pose in both directions, stop at a singularity, report first violation and safe rotation.').pack(fill='x',pady=4)\n"
        "        self.button(self.analysis,'Go to first failure',self.jump_failure,'Move the TAB slider to the earliest sampled failure.').pack(anchor='w'); self.button(self.analysis,'Clear overlays / scan markers',self.clear_overlays,'Hide all trajectories and clear scan results.').pack(anchor='w'); ttk.Label(self.analysis,textvariable=self.collision_label,wraplength=445,justify='left',foreground='#8b2020').pack(anchor='w',pady=6)\n"
        "    def build_library(self):\n"
        "        self.heading(self.library,'Candidate comparison'); self.note(self.library,'Save promising designs, select one to load, adjust its joints, and save a new version. Rank current-setting full-motion-feasible designs first, then by safe opening, clearance and transmission angle. * = different settings or geometry; FAIL = current settings but full range fails. Mark three alternatives yourself.')\n"
        "        f=self.row(self.library); ttk.Entry(f,textvariable=self.name).pack(side='left',fill='x',expand=True); self.button(f,'Save candidate',self.add_design,'Evaluate current mechanism and save its coordinates, settings and metrics.').pack(side='left',padx=3)\n"
        "        columns=('name','type','safe','clear','quality','hits','flag','ratios'); frame=ttk.Frame(self.library,width=200,height=190); frame.pack(fill='x'); frame.pack_propagate(False)\n"
        "        self.table=ttk.Treeview(frame,columns=columns,show='headings',height=7,selectmode='browse')\n"
        "        for k,n,w in [('name','Name',115),('type','Type',50),('safe','Safe °',56),('clear','Min mm',62),('quality','Trans °',58),('hits','Fail',45),('flag','Pick',42),('ratios','s:p:q:l',150)]: self.table.heading(k,text=n); self.table.column(k,width=w,minwidth=95 if k=='name' else min(w,40),stretch=False)\n"
        "        scroll=ttk.Scrollbar(frame,orient='horizontal',command=self.table.xview); scroll.pack(side='bottom',fill='x'); vscroll=ttk.Scrollbar(frame,orient='vertical',command=self.table.yview); vscroll.pack(side='right',fill='y'); self.table.pack(side='left',fill='both',expand=True); self.table.configure(xscrollcommand=scroll.set,yscrollcommand=vscroll.set); self.table.bind('<<TreeviewSelect>>',self.design_selected)\n"
        "        f=self.row(self.library)\n"
        "        for label,cmd,tip in [('Load',self.load_design,'Load selected candidate with its saved settings.'),('Shortlist',self.shortlist,'Toggle shortlist mark (up to three).'),('Delete',self.delete_design,'Delete selected candidate after confirmation.'),('Export CSV',self.export_designs,'Export the comparison table and coordinates.')]: self.button(f,label,cmd,tip).pack(side='left',padx=2)\n"
        "        f=self.row(self.library); ttk.Label(f,text='Refine joint').pack(side='left'); self.refine_combo=ttk.Combobox(f,textvariable=self.selected_joint,values=JOINTS[self.mode.get()],width=4,state='readonly'); self.refine_combo.pack(side='left',padx=2); self.refine_combo.bind('<<ComboboxSelected>>',lambda _:self.fill_joint()); ttk.Label(f,text='Step mm').pack(side='left'); ttk.Entry(f,textvariable=self.refine_step,width=6).pack(side='left',padx=3); self.button(f,'Try 8 neighbours',self.refine,'Test eight offsets and reject any trial failing the entire sampled motion. Optionally snap each trial to TAB/BAB.').pack(side='left')\n"
        "        self.note(self.library,'Refinement rejects every trial that intersects, violates any clearance, or cannot complete the entire configured TAB rotation range in both directions. Set From=0 or To=0 for one-direction operation. The global default is 25.4 mm; an individual pair override replaces it and may be lower or higher. Zero still rejects physical intersections.')\n"
        "        f=self.row(self.library); ttk.Label(f,text='Global default clearance [mm]').pack(side='left'); ttk.Entry(f,textvariable=self.threshold,width=8).pack(side='left',padx=4); self.button(f,'Specific pairs…',self.edit_pair_clearances,'Set an absolute surface-to-surface clearance for selected object pairs; overrides may be lower or higher than the global default.').pack(side='left')\n"
        "        self.refine_info=tk.StringVar(value='Joint A'); ttk.Label(self.library,textvariable=self.refine_info,foreground='#8b009a',wraplength=445).pack(anchor='w'); self.heading(self.library,'Optimization guidance'); ttk.Label(self.library,textvariable=self.guidance,wraplength=445,justify='left').pack(anchor='w',pady=4)\n"
        "        self.note(self.library,'Ranking is screening only: compare designs under identical scan settings; transmission angle is the acute angle at each circle-closure joint. A good numerical rank is not a validated hinge.')\n"
        "    def load_initial(self):\n"
        "        state_path=next((p for p in (self.statefile,self.folder/'TAB_Hinge_Groups_V19.json',self.folder/'TAB_Hinge_Groups_V18.json',self.folder/'TAB_Hinge_Groups_V17.json',self.folder/'TAB_Hinge_Groups_V16.json',self.folder/'TAB_Hinge_Groups_V15.json',self.folder/'TAB_Hinge_Groups_V14.json',self.folder/'TAB_Hinge_Groups_V13.json',self.folder/'TAB_Hinge_Groups_V12.json',self.folder/'TAB_Hinge_Groups_V11.json',self.folder/'TAB_Hinge_Groups_V10.json',self.folder/'TAB_Hinge_Groups_V9.json',self.folder/'TAB_Hinge_Groups_V8.json',self.folder/'TAB_Hinge_Groups_V7_1.json',self.folder/'TAB_Hinge_Groups_V7.json',self.folder/'TAB_Hinge_Groups.json') if p.exists()),self.statefile)\n"
        "        if state_path.exists():\n"
        "            try:\n"
        "                s=json.loads(state_path.read_text());\n"
        "                if s.get('geometry_hash') not in (None,self.geometry_hash) or s.get('scale',SCALE)!=SCALE: raise ValueError('Saved project belongs to different geometry or scale; not loaded.')\n"
        "                self.assignment.update({str(k):v for k,v in s.get('assignments',{}).items() if str(k) in self.curves and v in COLORS})\n"
        "                if s.get('scale')==SCALE:\n"
        "                    if s.get('geometry_hash')==self.geometry_hash:\n"
        "                        self.deleted={str(k) for k in s.get('deleted',[]) if str(k) in self.all_curves}; self.curves={k:v for k,v in self.all_curves.items() if k not in self.deleted}\n"
        "                        self.effort_inputs=s.get('effort_inputs',[\"\",\"\",\"\",\"\"]); self.boundary=s.get('boundary'); self.constraints_enabled=bool(s.get('restrict',False) and self.boundary); self.exclusion=s.get('exclusion'); self.exclusion_enabled=bool(s.get('restrict_exclusion',False) and self.exclusion); self.closed_groups=s.get('closed_groups',[]); self.closed_signature=s.get('closed_signature')\n"
        "                        bounds=s.get('tab_drive_limits',[-180,180])\n"
        "                        if len(bounds)==2 and -180<=bounds[0]<=0<=bounds[1]<=180 and bounds[0]<bounds[1]: self.manual_limits=tuple(map(float,bounds))\n"
        "                    p=np.asarray(s.get('pivot',[0,0]),float)\n"
        "                    if p.shape==(2,) and np.isfinite(p).all(): self.pivot=p\n"
        "                    p=np.asarray(s.get('track_points'),float)\n"
        "                    if p.shape==(2,2) and np.isfinite(p).all(): self.track=p\n"
        "                    if s.get('mechanism'): self.mechanism=Mechanism(s['mechanism']['mode'],s['mechanism']['points'])\n"
        "                    elif s.get('fourbar') is not None: self.mechanism=Mechanism('4-bar',dict(zip(JOINTS['4-bar'],s['fourbar'])))\n"
        "            except (ValueError,TypeError,KeyError,OSError) as e: print('Project load warning:',e)\n"
        "        design_path=self.designfile\n"
        "        if design_path.exists():\n"
        "            try:\n"
        "                self.designs=json.loads(design_path.read_text()).get('designs',[])\n"
        "                for d in self.designs:\n"
        "                    if d['mode']=='6-bar': d['mode']='Stephenson III'\n"
        "                    d.get('metrics',{}).get('settings',{}).setdefault('exclusion',None)\n"
        "            except (ValueError,OSError): print('Candidate file could not be loaded.')\n"
        "    def save_state(self):\n"
        "        s={'scale':SCALE,'origin_csv_mm':self.origin.tolist(),'assignments':self.assignment,'pivot':self.pivot.tolist(),'track_points':None if self.track is None else self.track.tolist(),'mechanism':None if not self.mechanism else {'mode':self.mechanism.mode,'points':self.mechanism.serial()},'fourbar':None if not self.mechanism or self.mechanism.mode!='4-bar' else [self.mechanism.p[k].tolist() for k in JOINTS['4-bar']]}\n"
        "        s.update(effort_inputs=[v.get() for v in self.effort_vars],tab_drive_limits=list(self.manual_limits),drive_coordinate='TAB',geometry_hash=self.geometry_hash,deleted=sorted(self.deleted),boundary=self.boundary,restrict=self.restrict.get(),exclusion=self.exclusion,restrict_exclusion=self.restrict_exclusion.get(),closed_groups=self.closed_groups,closed_signature=self.closed_signature)\n"
        "        self.write_json(self.statefile,s); self.status.set('Project saved: '+self.statefile.name)\n"
        "    @staticmethod\n"
        "    def write_json(path,obj):\n"
        "        tmp=path.with_suffix(path.suffix+'.tmp'); tmp.write_text(json.dumps(obj,indent=2,allow_nan=False)); tmp.replace(path)\n"
        "    def signature(self): return hashlib.sha256(json.dumps([self.geometry_hash,SCALE,self.assignment,sorted(self.deleted)],sort_keys=True).encode()).hexdigest()\n"
        "    def tab_changed(self,_=None):\n"
        "        tab=self.tabs.select()\n"
        "        if tab!=self.tab_ids['geo']: self.selected.clear(); self.pick_pivot=False\n"
        "        if tab!=self.tab_ids['mech']: self.pending=None; self.pool=None\n"
        "        if tab not in (self.tab_ids['geo'],self.tab_ids['mech'],getattr(self,'req_id',None)): self.boundary_pending=None\n"
        "        self.drag=None\n"
        "        if tab!=self.tab_ids['analysis']: self.pick_track=None\n"
        "        self.refresh()\n"
        "    def cancel_picking(self,_=None):\n"
        "        self.pending=None; self.pool=None; self.drag=None; self.pick_track=None; self.pick_pivot=False; self.boundary_pending=None; self.refresh(); self.status.set('Picking cancelled.')\n"
        "    def clear_points(self):\n"
        "        self.mechanism=None; self.pending=None; self.pool=None; self.drag=None; self.boundary_pending=None; self.pick_track=None; self.pick_pivot=False; self.edit.set(False); self.active_design=None; self.drive.set('Manual'); self.reset(); self.invalidate(); self.update_joint_table(); self.update_traces(); self.status.set('All linkage points cleared. Saved candidates retained.')\n"
        "    def geometry_changed(self):\n"
        "        self.selected.clear(); self.track=None; self.closed_groups=[]; self.closed_signature=None; self.collision_cache=None; self.invalidate(); self.update_library(); self.update_traces(); self.refresh()\n"
        "    def delete_curves(self):\n"
        "        keys=self.selected.intersection(self.curves)\n"
        "        if not keys:return self.status.set('Select curves in Geometry first.')\n"
        "        self.exclude_curves(keys,'selected')\n"
        "    def delete_unassigned(self):\n"
        "        keys={k for k in self.curves if self.assignment[k]=='Unassigned'}\n"
        "        if not keys:return self.status.set('No unassigned curves remain.')\n"
        "        self.exclude_curves(keys,'unassigned (including hidden)')\n"
        "    def exclude_curves(self,keys,label):\n"
        "        if not messagebox.askyesno('Exclude curves',f'Exclude {len(keys)} {label} curves? Original CSV is untouched. Undo restores this batch.',parent=self.root):return\n"
        "        self.undo_stack.append(set(keys)); self.deleted.update(keys)\n"
        "        for k in keys:self.curves.pop(k,None)\n"
        "        self.geometry_changed(); self.status.set(f'Excluded {len(keys)} curves. Geometry auto-saved in V18.')\n"
        "    def undo_delete(self):\n"
        "        if not self.undo_stack:return self.status.set('No deletion to undo this session. Use Restore all if needed.')\n"
        "        keys=self.undo_stack.pop(); self.deleted.difference_update(keys); self.curves={k:v for k,v in self.all_curves.items() if k not in self.deleted}; self.geometry_changed(); self.status.set(f'Restored {len(keys)} curves.')\n"
        "    def restore_curves(self):\n"
        "        self.deleted.clear(); self.undo_stack.clear(); self.curves=self.all_curves.copy(); self.geometry_changed(); self.status.set('All source curves restored.')\n"
        "    def nearest_aerobody_point(self,p):\n"
        "        \"\"\"Project p onto the nearest segment of any assigned, non-deleted TAB/BAB curve.\"\"\"\n"
        "        p=np.asarray(p,float); best_d2=float('inf'); best=None\n"
        "        for key,curve in self.curves.items():\n"
        "            if self.assignment.get(key) not in ('TAB','BAB') or len(curve)==0: continue\n"
        "            if len(curve)==1:\n"
        "                q=curve[0]; d2=float(np.dot(q-p,q-p))\n"
        "                if d2<best_d2: best_d2=d2; best=q.copy()\n"
        "                continue\n"
        "            a=curve[:-1]; v=curve[1:]-a; den=np.einsum('ij,ij->i',v,v)\n"
        "            t=np.divide(np.einsum('ij,ij->i',p-a,v),den,out=np.zeros_like(den),where=den>EPS)\n"
        "            t=np.clip(t,0.,1.); q=a+t[:,None]*v\n"
        "            d2=np.einsum('ij,ij->i',q-p,q-p); i=int(np.argmin(d2))\n"
        "            if float(d2[i])<best_d2: best_d2=float(d2[i]); best=q[i].copy()\n"
        "        if best is None: raise ValueError('Snap-to-aerobody optimization requires assigned TAB or BAB curves.')\n"
        "        return best\n"
        "    def snap_point(self,p,e):\n"
        "        # Joint placement is free within applicable regions, never projected onto a curve.\n"
        "        return p\n"
        "    def validate_region(self,points,settings=None):\n"
        "        # Explicit snapshots must never fall back to a different checkbox state.\n"
        "        if settings is None:\n"
        "            allowed=self.boundary if self.restrict.get() else None\n"
        "            excluded=self.exclusion if self.restrict_exclusion.get() else None\n"
        "            if self.restrict.get() and not allowed:raise ValueError('Define an allowed polygon first.')\n"
        "            if self.restrict_exclusion.get() and not excluded:raise ValueError('Define an excluded polygon first.')\n"
        "        else:\n"
        "            allowed=settings.get('boundary'); excluded=settings.get('exclusion')\n"
        "        if not allowed and not excluded:return\n"
        "        if MultiLineString is None:raise ValueError('Install shapely to enforce placement constraints.')\n"
        "        outer=Polygon(allowed) if allowed else None; hole=Polygon(excluded) if excluded else None\n"
        "        if any(not poly.is_valid or poly.area<=EPS for poly in (outer,hole) if poly is not None):raise ValueError('Invalid placement polygon.')\n"
        "        for k,v in points.items():\n"
        "            pt=Point(v)\n"
        "            if outer is not None and not outer.buffer(1e-6).covers(pt):raise ValueError(f'Joint {k} is outside the allowed closed-position region.')\n"
        "            if hole is not None and hole.buffer(1e-6).covers(pt):raise ValueError(f'Joint {k} is inside/on the excluded closed-position region.')\n"
        "    def set_boundary(self,vertices,kind='allow'):\n"
        "        if MultiLineString is None:raise ValueError('Install shapely to define the mounting region.')\n"
        "        poly=Polygon(vertices)\n"
        "        if not poly.is_valid or poly.area<=EPS:raise ValueError('Boundary must be a non-self-intersecting polygon with positive area.')\n"
        "        v=[list(x) for x in list(poly.exterior.coords)[:-1]]\n"
        "        if kind=='exclude':self.exclusion=v; self.restrict_exclusion.set(True)\n"
        "        else:self.boundary=v; self.restrict.set(True)\n"
        "        self.boundary_pending=None; self.show_boundary.set(True); self.constraint_changed()\n"
        "    def auto_exclusion(self):\n"
        "        try:\n"
        "            if MultiLineString is None:raise ValueError('Install shapely first.')\n"
        "            self.reset(); parts=[p for k,p in self.curves.items() if self.assignment[k]=='Roll cage' and len(p)>1]\n"
        "            if not parts:raise ValueError('Assign roll cage curves first.')\n"
        "            # Roll cage section is typically open at the bottom: use convex hull,\n"
        "            # not an invented closure path. Explicitly label conservative shape.\n"
        "            poly=unary_union(MultiLineString(parts)).convex_hull\n"
        "            if poly.geom_type!='Polygon':raise ValueError('Roll cage does not enclose an area; draw exclusion manually.')\n"
        "            self.set_boundary(list(poly.exterior.coords)[:-1],'exclude')\n"
        "            self.status.set('Roll cage convex hull exclusion enabled. Inspect it; draw manually for a tighter region.')\n"
        "        except ValueError as e:self.status.set(str(e))\n"
        "    def auto_boundary(self):\n"
        "        try:\n"
        "            if MultiLineString is None:raise ValueError('Install shapely first.')\n"
        "            self.reset(); parts=[p for k,p in self.curves.items() if self.assignment[k] in ('TAB','BAB') and len(p)>1]\n"
        "            polys=list(polygonize(unary_union(MultiLineString(parts)))) if parts else []\n"
        "            if not polys:raise ValueError('TAB/BAB do not form a closed outline. Use Draw boundary.')\n"
        "            self.set_boundary(list(max(polys,key=lambda p:p.area).exterior.coords)[:-1])\n"
        "            self.status.set('Largest closed TAB/BAB polygon enabled. Inspect outline and placement status.')\n"
        "        except ValueError as e:self.status.set(str(e))\n"
        "    def start_boundary(self,kind='allow'):\n"
        "        self.edit.set(False); self.cancel_picking(); self.reset(); self.boundary_kind=kind; self.boundary_pending=[]; self.status.set('Click '+kind+' polygon vertices in order; right-click to finish; Esc cancels.')\n"
        "    def finish_boundary(self):\n"
        "        if len(self.boundary_pending)<3:return self.status.set('Need at least three boundary vertices.')\n"
        "        try:self.set_boundary(self.boundary_pending,self.boundary_kind)\n"
        "        except ValueError as e:self.status.set(str(e)+' Press Esc to cancel.')\n"
        "    def clear_boundary(self):\n"
        "        self.boundary=None; self.boundary_pending=None; self.restrict.set(False); self.constraint_changed()\n"
        "    def clear_exclusion(self):\n"
        "        self.exclusion=None; self.boundary_pending=None; self.restrict_exclusion.set(False); self.constraint_changed()\n"
        "    def region_violations(self,points):\n"
        "        bad=[]\n"
        "        for k,v in points.items():\n"
        "            try:self.validate_region({k:v})\n"
        "            except ValueError as e:bad.append(str(e))\n"
        "        return bad\n"
        "    def constraint_changed(self):\n"
        "        # Do not silently disable enforcement when the existing mechanism violates it.\n"
        "        if self.restrict.get() and not self.boundary:self.restrict.set(False);self.status.set('Draw an allowed polygon first.')\n"
        "        if self.restrict_exclusion.get() and not self.exclusion:self.restrict_exclusion.set(False);self.status.set('Draw an excluded polygon first.')\n"
        "        self.invalidate(); self.update_library(); self.refresh()\n"
        "        bad=self.region_violations(self.mechanism.p if self.mechanism else {})\n"
        "        if bad:self.status.set('Constraint remains enabled. Correct invalid joints before scanning: '+'; '.join(bad))\n"
        "        elif self.restrict.get() or self.restrict_exclusion.get():self.status.set('Placement constraints enabled. All current joints valid.')\n"
        "    def mark_closed(self):\n"
        "        self.reset()\n"
        "        try:\n"
        "            geo=self.collision_geometry()\n"
        "            if 'TAB' not in geo:raise ValueError('Assign TAB first.')\n"
        "            groups=[g for g,a in geo.items() if g!='TAB' and (g!='Unassigned' or self.unassigned.get()) and geo['TAB'].distance(a)<=1e-7]\n"
        "            if groups and not messagebox.askyesno('Accept closed reference','Accept existing zero-position contact with '+', '.join(groups)+'? This does not permit contact once opening begins.',parent=self.root):return\n"
        "            self.closed_groups=groups; self.closed_signature=self.signature(); self.settings_changed(); self.status.set('Closed contact allowance: '+(', '.join(groups) if groups else 'none needed')+'. Only at zero pose.')\n"
        "        except ValueError as e:self.status.set(str(e))\n"
        "    def clear_closed(self):\n"
        "        self.closed_groups=[]; self.closed_signature=None; self.settings_changed(); self.status.set('Explicit closed allowance cleared. BAB seam checkbox remains independent.')\n"
        "    def clear_selection(self): self.selected.clear(); self.refresh()\n"
        "    def set_visibility(self,value):\n"
        "        for v in self.vis.values(): v.set(value)\n"
        "        self.refresh()\n"
        "    def assign(self):\n"
        "        if abs(self.angle.get())>EPS or any(abs(v.get())>EPS for v in self.manual): self.status.set('Reset to closed pose before assigning.'); return\n"
        "        n=len(self.selected)\n"
        "        self.closed_groups=[]; self.closed_signature=None\n"
        "        for k in self.selected: self.assignment[k]=self.group.get()\n"
        "        self.selected.clear(); self.track=None; self.collision_cache=None; self.invalidate(); self.update_library(); self.update_traces(); self.refresh(); self.status.set(f'Assigned {n} curves to {self.group.get()}.')\n"
        "    def set_drive(self,mode):\n"
        "        if mode=='Mechanism' and not self.mechanism: self.status.set('Configure joints first.'); return\n"
        "        self.edit.set(False); self.pending=None; self.pick_track=None; self.pick_pivot=False; self.drive.set(mode); self.reset(); self.update_traces()\n"
        "    def apply_drive_limits(self):\n"
        "        try:\n"
        "            lo,hi=float(self.drive_lo.get()),float(self.drive_hi.get())\n"
        "            if not (math.isfinite(lo) and math.isfinite(hi) and -180<=lo<=0<=hi<=180 and lo<hi):\n"
        "                raise ValueError('Manual limits must contain 0°, be distinct, and stay within ±180°.')\n"
        "        except ValueError as e:\n"
        "            self.status.set(str(e)); return False\n"
        "        self.manual_limits=(lo,hi); self.input_widget.configure(from_=lo,to=hi)\n"
        "        self.angle.set(min(hi,max(lo,self.angle.get())))\n"
        "        self.drive_limit_label.set(f'Active limits: {lo:g}° to {hi:g}°'); self.refresh(); self.status.set('TAB drive limits applied; scan settings unchanged.'); return True\n"
        "    def set_drive_limits(self,lo,hi):\n"
        "        self.drive_lo.set(f'{lo:.12g}'); self.drive_hi.set(f'{hi:.12g}'); return self.apply_drive_limits()\n"
        "    def reset_drive_limits(self): self.set_drive_limits(-180,180)\n"
        "    def use_reachable_limits(self):\n"
        "        if not self.mechanism:return self.status.set('Configure a mechanism first.')\n"
        "        branches=self.mechanism.tab_branches()\n"
        "        ends={k:(0. if v is None else max(-180.,min(180.,float(v[0][-1])))) for k,v in branches.items()}\n"
        "        if ends[-1]>=ends[1]:return self.status.set('No nonzero TAB rotation on the closed-connected branches.')\n"
        "        self.set_drive_limits(ends[-1],ends[1])\n"
        "        self.status.set('Drive limited to sampled kinematic TAB range; collision scan is still required.')\n"
        "\n"
        "    def use_scan_limits(self):\n"
        "        try:s=self.settings()\n"
        "        except ValueError as e:return self.status.set(str(e))\n"
        "        self.set_drive_limits(s['lo'],s['hi'])\n"
        "    def use_safe_limits(self):\n"
        "        if not self.scan_result:return self.status.set('Run a fresh collision scan first.')\n"
        "        if self.scan_result['settings']!=self.settings_safe():return self.status.set('Scan settings changed; run a fresh scan first.')\n"
        "        b=self.scan_result['branches']; lo,hi=b[0]['safe_reach'],b[1]['safe_reach']\n"
        "        if lo==hi:return self.status.set('No nonzero collision-free sampled TAB range. Refine mechanism or closed contacts.')\n"
        "        self.set_drive_limits(lo,hi)\n"
        "        self.status.set('Manual limits set to last safe samples. Sampled clearance is not a continuous safety guarantee.')\n"
        "    def reset(self):\n"
        "        self.angle.set(0)\n"
        "        for v in self.manual: v.set(0)\n"
        "        self.refresh()\n"
        "    def update_drag_button(self):\n"
        "        if hasattr(self,'drag_button'):\n"
        "            self.drag_button.configure(text='✥ Drag joints: '+('ON' if self.edit.get() else 'OFF'))\n"
        "\n"
        "    def toggle_drag(self):\n"
        "        self.edit.set(not self.edit.get()); self.set_edit()\n"
        "\n"
        "    def set_edit(self):\n"
        "        if self.edit.get():\n"
        "            if not self.mechanism:\n"
        "                self.edit.set(False); self.status.set('Configure a mechanism before dragging.'); return\n"
        "            self.cancel_picking()\n"
        "            if self.toolbar.mode:\n"
        "                if 'pan' in str(self.toolbar.mode).lower(): self.toolbar.pan()\n"
        "                elif 'zoom' in str(self.toolbar.mode).lower(): self.toolbar.zoom()\n"
        "            self.drive.set('Mechanism'); self.show_links.set(True); self.reset()\n"
        "            self.status.set('Drag a joint marker at the closed pose; release to validate.')\n"
        "        else:\n"
        "            self.drag=None; self.status.set('Joint dragging off.')\n"
        "        self.refresh()\n"
        "    def change_topology(self):\n"
        "        if self.mechanism and self.mode.get()!=self.mechanism.mode:\n"
        "            self.status.set('Choose Pick all joints or Edit by coordinates to configure the new topology. Existing mechanism remains active until applied.')\n"
        "        self.joint_combo.configure(values=JOINTS[self.mode.get()]); self.update_joint_table()\n"
        "    def start_setup(self):\n"
        "        self.reset(); self.pool=None; self.pending={}; self.pick_track=None; self.pick_pivot=False; self.edit.set(False); self.show_links.set(True); self.status.set('Click A — '+DESCRIPTIONS['A']); self.refresh()\n"
        "    def start_numeric(self):\n"
        "        self.reset(); self.pool=None; mode=self.mode.get(); w=tk.Toplevel(self.root); w.title(mode+' | Closed joint coordinates'); w.transient(self.root); fields={}\n"
        "        ttk.Label(w,text='Coordinates in mm relative to the plotted origin.').grid(row=0,column=0,columnspan=4,padx=8,pady=8)\n"
        "        for i,k in enumerate(JOINTS[mode],1):\n"
        "            p=self.mechanism.p.get(k) if self.mechanism else None; xv=tk.StringVar(value='' if p is None else f'{p[0]:.6g}'); yv=tk.StringVar(value='' if p is None else f'{p[1]:.6g}'); fields[k]=(xv,yv)\n"
        "            ttk.Label(w,text=k+' — '+role(mode,k)).grid(row=i,column=0,sticky='w',padx=8,pady=3); ttk.Entry(w,textvariable=xv,width=12).grid(row=i,column=1); ttk.Entry(w,textvariable=yv,width=12).grid(row=i,column=2,padx=5)\n"
        "        def apply():\n"
        "            try: m=Mechanism(mode,{k:[float(x.get()),float(y.get())] for k,(x,y) in fields.items()}); self.install_mechanism(m); w.destroy()\n"
        "            except ValueError as e: messagebox.showerror('Invalid geometry',str(e),parent=w)\n"
        "        ttk.Button(w,text='Apply mechanism',command=apply).grid(row=len(fields)+1,column=0,columnspan=3,pady=9); w.grab_set()\n"
        "    def install_mechanism(self,m,repair_joint=None):\n"
        "        self.validate_region(m.p if repair_joint is None else {repair_joint:m.p[repair_joint]}); self.mechanism=m; self.pool=None; self.mode.set(m.mode); self.drive.set('Mechanism'); self.pending=None; self.drag=None; self.pick_track=None; self.pick_pivot=False; self.last_valid=None; self.reset(); self.invalidate(); self.update_joint_table(); self.update_traces(); self.refresh(); self.status.set(m.mode+' configured. Drive TAB rotation or run a collision scan.')\n"
        "    def update_joint_table(self):\n"
        "        if not hasattr(self,'joint_table'): return\n"
        "        self.joint_combo.configure(values=JOINTS[self.mode.get()]); self.joint_table.delete(*self.joint_table.get_children())\n"
        "        p=self.mechanism.p if self.mechanism and self.mechanism.mode==self.mode.get() else {}\n"
        "        for k in JOINTS[self.mode.get()]:\n"
        "            v=p.get(k); self.joint_table.insert('', 'end',iid=k,values=(k,'—' if v is None else f'{v[0]:.2f}','—' if v is None else f'{v[1]:.2f}',role(self.mode.get(),k)))\n"
        "        if self.selected_joint.get() not in JOINTS[self.mode.get()]: self.selected_joint.set('A')\n"
        "        if hasattr(self,'refine_combo'): self.refine_combo.configure(values=JOINTS[self.mode.get()])\n"
        "        self.joint_table.selection_set(self.selected_joint.get()); self.fill_joint(); self.update_link_table(); self.lengths.set('Link dimensions [mm]: '+(' | '.join(f'{a}{b} {np.linalg.norm(p[a]-p[b]):.1f}' for a,b in self.mechanism.links()) if p else 'not configured'))\n"
        "    def select_joint(self,_):\n"
        "        s=self.joint_table.selection()\n"
        "        if s: self.selected_joint.set(s[0]); self.fill_joint()\n"
        "    def fill_joint(self):\n"
        "        p=self.mechanism.p.get(self.selected_joint.get()) if self.mechanism else None\n"
        "        self.x_entry.set('' if p is None else f'{p[0]:.6g}'); self.y_entry.set('' if p is None else f'{p[1]:.6g}')\n"
        "        if hasattr(self,'refine_info'): self.refine_info.set('Selected joint: '+self.selected_joint.get()+(' | not configured' if p is None else f' | X {p[0]:.2f}, Y {p[1]:.2f} mm'))\n"
        "        if hasattr(self,'joint_table') and self.joint_table.exists(self.selected_joint.get()) and self.joint_table.selection()!=(self.selected_joint.get(),): self.joint_table.selection_set(self.selected_joint.get())\n"
        "        self.refresh()\n"
        "    def apply_joint(self):\n"
        "        if not self.mechanism or self.mode.get()!=self.mechanism.mode: self.start_numeric(); return\n"
        "        try:\n"
        "            p=self.mechanism.serial(); p[self.selected_joint.get()]=[float(self.x_entry.get()),float(self.y_entry.get())]; self.install_mechanism(Mechanism(self.mechanism.mode,p),repair_joint=self.selected_joint.get())\n"
        "        except ValueError as e: self.status.set(str(e))\n"
        "    def start_pivot(self): self.set_drive('Manual'); self.pick_pivot=True; self.status.set('Click manual rotation pivot.')\n"
        "    def start_track(self): self.reset(); self.pending=None; self.pick_pivot=False; self.pick_track=[]; self.status.set('Click left TAB tracking point, then right.'); self.vis['TAB'].set(True); self.refresh()\n"
        "    def auto_track(self): self.track=None; self.pick_track=None; self.update_traces()\n"
        "    def tracking(self):\n"
        "        if self.track is not None: return self.track\n"
        "        pp=[p for k,p in self.curves.items() if self.assignment[k]=='TAB']\n"
        "        if not pp: return None\n"
        "        p=np.vstack(pp); return np.array([p[np.argmin(p[:,0])],p[np.argmax(p[:,0])]])\n"
        "    def closest(self,p,event):\n"
        "        pix=self.ax.transData.transform(p); q=np.array([event.x,event.y]); a=pix[:-1]; v=pix[1:]-a\n"
        "        if len(pix)==1: return np.linalg.norm(pix[0]-q),p[0]\n"
        "        den=np.sum(v*v,axis=1); t=np.divide(np.sum((q-a)*v,axis=1),den,out=np.zeros_like(den),where=den>0); candidates=a+np.clip(t,0,1)[:,None]*v; d=np.linalg.norm(candidates-q,axis=1); i=np.argmin(d); return d[i],self.ax.transData.inverted().transform(candidates[i])\n"
        "    def click(self,e):\n"
        "        if e.inaxes!=self.ax or e.button not in (1,3) or self.toolbar.mode: return\n"
        "        p=np.array([e.xdata,e.ydata])\n"
        "        if self.boundary_pending is not None:\n"
        "            if e.button==3: self.finish_boundary()\n"
        "            else: self.boundary_pending.append(p.tolist()); self.refresh(); self.status.set(f'{len(self.boundary_pending)} boundary vertices. Right-click to finish.')\n"
        "            return\n"
        "        if self.pool is not None:\n"
        "            if e.button==3:\n"
        "                if self.pool:self.pool.pop(); self.refresh()\n"
        "                return\n"
        "            p=self.snap_point(p,e)\n"
        "            try:self.validate_region({'point':p})\n"
        "            except ValueError as ex:return self.status.set(str(ex))\n"
        "            if any(np.linalg.norm(p-v)<1e-5 for v in self.pool):return self.status.set('Choose a distinct point.')\n"
        "            self.pool.append(p); self.refresh()\n"
        "            if len(self.pool)==len(JOINTS[self.pool_mode]): self.connect_pool()\n"
        "            else:self.status.set(f'Point {len(self.pool)} placed. Place {len(JOINTS[self.pool_mode])-len(self.pool)} more; right-click undoes last.')\n"
        "            return\n"
        "        if self.pending is not None and e.button==1:\n"
        "            keys=JOINTS[self.mode.get()]; k=keys[len(self.pending)]; p=self.snap_point(p,e)\n"
        "            try:self.validate_region({k:p})\n"
        "            except ValueError as ex:self.status.set(str(ex));return\n"
        "            self.pending[k]=p\n"
        "            if len(self.pending)==len(keys):\n"
        "                try: self.install_mechanism(Mechanism(self.mode.get(),self.pending))\n"
        "                except ValueError as ex: self.pending=None; self.status.set(str(ex)+' Restart setup.'); self.refresh()\n"
        "            else: k=keys[len(self.pending)]; self.status.set('Click '+k+' — '+role(self.mode.get(),k)); self.refresh()\n"
        "            return\n"
        "        if self.pick_pivot: self.pivot=p; self.pick_pivot=False; self.status.set(f'Pivot: {p[0]:.2f}, {p[1]:.2f}'); self.refresh(); return\n"
        "        if self.pick_track is not None:\n"
        "            hits=[self.closest(a,e) for k,a in self.curves.items() if self.assignment[k]=='TAB']\n"
        "            if not hits or min(x[0] for x in hits)>10: self.status.set('Click closer to an assigned TAB curve.'); return\n"
        "            self.pick_track.append(min(hits,key=lambda x:x[0])[1]); self.status.set('Click right tracking point.')\n"
        "            if len(self.pick_track)==2: self.track=np.array(self.pick_track); self.pick_track=None; self.update_traces(); self.status.set('Custom tracking points set.')\n"
        "            return\n"
        "        if self.edit.get() and self.mechanism and e.button==1:\n"
        "            if abs(self.angle.get())>EPS or any(abs(v.get())>EPS for v in self.manual): self.status.set('Reset to closed pose before dragging.'); return\n"
        "            pairs=[(np.linalg.norm(self.ax.transData.transform(v)-[e.x,e.y]),k) for k,v in self.mechanism.p.items()]; d,k=min(pairs)\n"
        "            if d<=12: self.selected_joint.set(k); self.fill_joint(); self.drag=(k,self.mechanism.serial()); self.status.set('Dragging '+k+'; release to apply.'); return\n"
        "        if self.tabs.select()!=self.tab_ids['geo']:\n"
        "            if self.mechanism and e.button==1:\n"
        "                r=self.current(); j=r[3] if r is not None else {}\n"
        "                if j:\n"
        "                    d,k=min((np.linalg.norm(self.ax.transData.transform(v)-[e.x,e.y]),k) for k,v in j.items())\n"
        "                    if d<=12:self.selected_joint.set(k);self.fill_joint();self.status.set('Selected joint '+k+' for editing/refinement.')\n"
        "            return\n"
        "        hits=sorted((self.closest(np.column_stack(l.get_data()),e)[0],k) for k,l in self.lines.items() if l.get_visible())\n"
        "        if not hits or hits[0][0]>9:return\n"
        "        if e.button==3: keys={k for d,k in hits if d<=9}\n"
        "        else: keys={min((h for h in hits if h[0]<=hits[0][0]+.5),key=lambda h:(self.assignment[h[1]]!='Unassigned',h[0]))[1]}\n"
        "        if keys<=self.selected:self.selected-=keys\n"
        "        else:self.selected|=keys\n"
        "        self.status.set(f'{len(self.selected)} curves selected.'); self.refresh()\n"
        "    def motion(self,e):\n"
        "        if e.inaxes!=self.ax or e.xdata is None:return\n"
        "        if self.drag:\n"
        "            k,p=self.drag; p[k]=self.snap_point(np.array([e.xdata,e.ydata]),e).tolist(); self.draw_joints({a:np.array(b) for a,b in p.items()},self.mechanism); self.canvas.draw_idle()\n"
        "        else:self.help.set(f'Cursor X {e.xdata:.2f} mm | Y {e.ydata:.2f} mm. '+('Left click selects curves; right click selects overlaps.' if self.tabs.select()==self.tab_ids['geo'] else 'Click a joint to select it; geometry selection is locked.'))\n"
        "    def release(self,e):\n"
        "        if not self.drag:return\n"
        "        k,p=self.drag; self.drag=None\n"
        "        if e.inaxes!=self.ax: self.refresh(); return\n"
        "        try:self.install_mechanism(Mechanism(self.mechanism.mode,p),repair_joint=k); self.selected_joint.set(k); self.fill_joint()\n"
        "        except ValueError as ex:self.status.set('Drag rejected: '+str(ex)); self.refresh()\n"
        "    def current(self):\n"
        "        if self.drive.get()=='Mechanism' and self.mechanism:\n"
        "            solved=self.mechanism.solve_tab(self.angle.get()); return None if solved is None else solved[1]\n"
        "        x,y,a=[v.get() for v in self.manual]; t=np.deg2rad(a); R=np.array([[np.cos(t),-np.sin(t)],[np.sin(t),np.cos(t)]]); return R,self.pivot-R@self.pivot+np.array([x,y]),a,{},None\n"
        "    def draw_joints(self,j,m):\n"
        "        show=self.show_links.get() and bool(j)\n"
        "        mode=self.mode.get() if self.pending is not None else (m.mode if m is not None else self.mode.get())\n"
        "        ground=ground_joint_keys(mode); tab=set(carrier_edge(mode))\n"
        "        def marker_data(artist,keys):\n"
        "            pts=np.asarray([j[k] for k in keys if k in j],float)\n"
        "            artist.set_data(pts[:,0],pts[:,1]) if len(pts) else artist.set_data([],[])\n"
        "            artist.set_visible(show and bool(len(pts)))\n"
        "        marker_data(self.ground_artist,ground)\n"
        "        marker_data(self.tab_joint_artist,tab)\n"
        "        marker_data(self.joint_artist,set(j)-ground-tab)\n"
        "        links=[]; cs=[]\n"
        "        for a,b in (m.links() if m else []):\n"
        "            if a in j and b in j: links.append([j[a],j[b]]); cs.append(edge_color(mode,(a,b)))\n"
        "        for i,art in enumerate(self.link_labels):\n"
        "            art.set_visible(False)\n"
        "            if m and i<len(m.links()):\n"
        "                a,b=m.links()[i]\n"
        "                if a in j and b in j and show and self.show_labels.get():\n"
        "                    ranks,_,_,_=loop_info(m); rank=ranks.get((a,b),''); length=np.linalg.norm(j[a]-j[b]); art.xy=(j[a]+j[b])/2; art.set_text(f'{a}{b} {rank} {length:.1f}'); art.set_visible(True)\n"
        "        self.link_artist.set_segments(links); self.link_artist.set_color(cs); self.link_artist.set_visible(show)\n"
        "        for k,l in self.joint_labels.items():\n"
        "            l.set_visible(show and self.show_labels.get() and k in j)\n"
        "            if k in j:l.xy=j[k]; l.set_text(k)\n"
        "        k=self.selected_joint.get(); self.selected_artist.set_visible(show and k in j)\n"
        "        if k in j:self.selected_artist.set_data([j[k][0]],[j[k][1]])\n"
        "    def toggle_labels(self):\n"
        "        self.show_labels.set(not self.show_labels.get())\n"
        "        self.label_button.configure(text='Hide labels' if self.show_labels.get() else 'Show labels')\n"
        "        self.refresh()\n"
        "    def refresh(self,*_):\n"
        "        if not hasattr(self,'input_widget'): return\n"
        "        mech=self.drive.get()=='Mechanism' and self.mechanism is not None\n"
        "        self.input_widget.configure(state='normal' if mech and not self.edit.get() else 'disabled')\n"
        "        for w in self.manual_widgets:\n"
        "            if w.winfo_exists():w.configure(state='disabled' if mech else 'normal')\n"
        "        r=self.current(); valid=r is not None\n"
        "        if r is None: r=(np.eye(2),np.zeros(2),0,{},None)\n"
        "        R,T,rot,j,q=r\n"
        "        ab=''\n"
        "        if valid and mech:\n"
        "            solved=self.mechanism.solve_tab(self.angle.get())\n"
        "            if solved is not None:ab=f' | AB {solved[0]:.2f}°'\n"
        "        self.pose_info.set(f'{self.drive.get()} | TAB rotation {rot:.2f}°'+ab+(f' | Transmission {q:.1f}°' if q is not None else '') if valid else 'TAB angle unreachable on selected closed-connected branch.')\n"
        "        self.compact_pose.set(self.pose_info.get().split('\\n')[0])\n"
        "        for k in self.deleted:self.lines[k].set_visible(False)\n"
        "        for k,p in self.curves.items():\n"
        "            g=self.assignment[k]; l=self.lines[k]; l.set_data(*(p@R.T+T if g=='TAB' else p).T); l.set_visible(self.vis[g].get()); l.set_color('#e11d94' if k in self.selected else COLORS[g]); l.set_linewidth(3 if k in self.selected else 1.6); l.set_zorder(7 if k in self.selected else 4 if g!='Unassigned' else 2)\n"
        "        self.group_counts.set(' | '.join(f'{g}: {sum(self.assignment[k]==g for k in self.curves)}' for g in COLORS))\n"
        "        self.pool_art.set_data(*np.array(self.pool).T if self.pool else ([],[]))\n"
        "        for i,art in enumerate(self.pool_labels):\n"
        "            art.set_visible(self.show_labels.get() and self.pool is not None and i<len(self.pool));\n"
        "            if self.pool is not None and i<len(self.pool):art.xy=self.pool[i]\n"
        "        self.draw_joints(self.pending if self.pending is not None else j if j else (self.mechanism.p if self.edit.get() and self.mechanism else {}),self.mechanism)\n"
        "        self.update_effort_live(r if valid else None)\n"
        "        pts=self.tracking()\n"
        "        for i,k in enumerate(('Left','Right')):\n"
        "            a=self.track_art[i]; a.set_visible(valid and self.vis['TAB'].get() and pts is not None and self.trace[k].get());\n"
        "            if pts is not None:a.set_data(*np.array([R@pts[i]+T]).T)\n"
        "        for k,a in self.trace_art.items():a.set_visible(self.trace[k].get() and mech and (self.vis['TAB'].get() if k in ('Left','Right') else self.show_links.get()))\n"
        "        self.sweep.set_visible(self.trace['Sweep'].get() and mech and self.vis['TAB'].get()); self.hit_artist.set_visible(self.show_fail_samples.get() and mech and self.scan_result is not None and self.vis['TAB'].get())\n"
        "        for kind,vertices,artist in [('allow',self.boundary,self.boundary_artist),('exclude',self.exclusion,self.exclusion_artist)]:\n"
        "            pending=self.boundary_pending is not None and self.boundary_kind==kind\n"
        "            b=self.boundary_pending if pending else vertices\n"
        "            artist.set_data(*np.array(b+([] if pending else [b[0]])).T if b else ([],[]))\n"
        "            artist.set_visible(bool(b) and (self.show_boundary.get() or pending))\n"
        "        bad=self.region_violations(self.mechanism.p if self.mechanism else {})\n"
        "        self.region_status.set(f'Allowed (green): {\"ON\" if self.restrict.get() else \"OFF\"} | Exclusion (magenta): {\"ON\" if self.restrict_exclusion.get() else \"OFF\"}'+('\\n'+'\\n'.join(bad) if bad else '\\nAll configured joints valid.'))\n"
        "        self.com_artist.set_visible(False)\n"
        "        if valid and self.show_com.get():\n"
        "            try:\n"
        "                com,_,_=self.effort_parameters()\n"
        "                if com is not None:self.com_artist.set_data(*np.array([R@com+T]).T);self.com_artist.set_visible(True)\n"
        "            except ValueError:pass\n"
        "        self.live_check(r if valid else None); self.canvas.draw_idle()\n"
        "    def fit(self):\n"
        "        pts=[np.column_stack(l.get_data()) for l in [*self.lines.values(),*self.trace_art.values(),self.joint_artist,self.ground_artist,self.tab_joint_artist,self.hit_artist,self.boundary_artist,self.exclusion_artist,self.com_artist] if l.get_visible() and len(l.get_xdata())];\n"
        "        if self.sweep.get_visible():pts.extend(self.sweep.get_segments())\n"
        "        if not pts:return\n"
        "        a=np.vstack(pts); m=.08*self.span; self.ax.set_xlim(a[:,0].min()-m,a[:,0].max()+m); self.ax.set_ylim(a[:,1].min()-m,a[:,1].max()+m); self.canvas.draw_idle()\n"
        "    def settings(self):\n"
        "        lo,hi,step,target,threshold=map(float,[self.lo.get(),self.hi.get(),self.step.get(),self.target.get(),self.threshold.get()])\n"
        "        link_half_width=float(self.link_half_width.get()); obstacle_half_width=float(self.obstacle_half_width.get()); joint_relief_radius=float(self.joint_relief_radius.get())\n"
        "        values=[lo,hi,step,target,threshold,link_half_width,obstacle_half_width,joint_relief_radius]\n"
        "        if not all(map(math.isfinite,values)) or not (-180<=lo<=0<=hi<=180) or not (.1<=step<=10) or not (0<target<=180) or threshold<0 or link_half_width<0 or obstacle_half_width<0 or joint_relief_radius<0:\n"
        "            raise ValueError('Range must contain 0°, stay within ±180°; step 0.1–10°, target 0–180°, clearance, link and obstacle half-widths, and joint relief radius must be ≥0.')\n"
        "        return dict(lo=lo,hi=hi,step=step,target=target,threshold=threshold,\n"
        "                    link_half_width=link_half_width,obstacle_half_width=obstacle_half_width,joint_relief_radius=joint_relief_radius,\n"
        "                    collision_model='surface-clearance-pair-overrides-v31',drive_coordinate='TAB',\n"
        "                    planes=self.active_planes(),\n"
        "                    pair_clearances=self.active_pair_clearances(),\n"
        "                    unassigned=self.unassigned.get(),seam=self.seam.get(),\n"
        "                    closed_groups=self.closed_groups if self.closed_signature==self.signature() else [],\n"
        "                    boundary=self.boundary if self.restrict.get() else None,\n"
        "                    exclusion=self.exclusion if self.restrict_exclusion.get() else None)\n"
        "    def active_pair_clearances(self,mode=None):\n"
        "        mode=mode or (self.mechanism.mode if self.mechanism else self.mode.get())\n"
        "        return normalize_clearances(mode,self.pair_clearances.get(mode))\n"
        "\n"
        "    def edit_pair_clearances(self):\n"
        "        mode=self.mechanism.mode if self.mechanism else self.mode.get()\n"
        "        w=tk.Toplevel(self.root); w.title(mode+' | Specific minimum clearances'); w.transient(self.root)\n"
        "        self.note(w,'The global value is a default. A pair override replaces it and can be lower or higher. Zero still rejects physical intersections. Rules apply to full scans, live checks and optimization.')\n"
        "        f=self.row(w); ttk.Label(f,text='Global default mm').pack(side='left')\n"
        "        global_value=tk.StringVar(value=self.threshold.get()); ttk.Entry(f,textvariable=global_value,width=10).pack(side='left',padx=4)\n"
        "        keys=clearance_pairs_for_mode(mode)\n"
        "        values=dict(self.active_pair_clearances(mode))\n"
        "        key_var=tk.StringVar(value=keys[0]); value_var=tk.StringVar()\n"
        "        f=self.row(w); combo=ttk.Combobox(f,textvariable=key_var,values=keys,state='readonly',width=37); combo.pack(side='left',fill='x',expand=True)\n"
        "        ttk.Entry(f,textvariable=value_var,width=9).pack(side='left',padx=4)\n"
        "        tree=ttk.Treeview(w,columns=('pair','mm'),show='headings',height=8,selectmode='browse')\n"
        "        tree.heading('pair',text='Specific object pair');tree.column('pair',width=300)\n"
        "        tree.heading('mm',text='Minimum mm');tree.column('mm',width=90);tree.pack(fill='both',expand=True,padx=8,pady=4)\n"
        "        def redraw():\n"
        "            tree.delete(*tree.get_children())\n"
        "            for key,value in sorted(values.items()):tree.insert('','end',iid=key,values=(key,f'{value:g}'))\n"
        "        def load_value(*_):\n"
        "            v=values.get(key_var.get());value_var.set('' if v is None else f'{v:g}')\n"
        "        def selected(_):\n"
        "            item=tree.selection()\n"
        "            if item:key_var.set(item[0]);load_value()\n"
        "        combo.bind('<<ComboboxSelected>>',load_value);tree.bind('<<TreeviewSelect>>',selected);load_value()\n"
        "        def set_pair():\n"
        "            try:\n"
        "                value=float(value_var.get())\n"
        "                if not math.isfinite(value) or value<0:raise ValueError('Enter a finite nonnegative distance.')\n"
        "                values[key_var.get()]=value;redraw()\n"
        "            except ValueError as e:messagebox.showerror('Invalid clearance',str(e),parent=w)\n"
        "        def remove_pair():\n"
        "            values.pop(key_var.get(),None);load_value();redraw()\n"
        "        def apply():\n"
        "            try:\n"
        "                minimum=float(global_value.get())\n"
        "                if not math.isfinite(minimum) or minimum<0:raise ValueError('Global default must be finite and nonnegative.')\n"
        "                saved=normalize_clearances(mode,values)\n"
        "            except ValueError as e:messagebox.showerror('Invalid clearance',str(e),parent=w);return\n"
        "            self.threshold.set(f'{minimum:g}'); self.pair_clearances[mode]=saved\n"
        "            self.settings_changed()\n"
        "            try:self.save_state()\n"
        "            except (OSError,ValueError):pass\n"
        "            w.destroy()\n"
        "        f=self.row(w)\n"
        "        ttk.Button(f,text='Set / update pair',command=set_pair).pack(side='left')\n"
        "        ttk.Button(f,text='Remove rule',command=remove_pair).pack(side='left',padx=4)\n"
        "        ttk.Button(f,text='Apply clearances',command=apply).pack(side='right')\n"
        "        redraw();w.grab_set()\n"
        "\n"
        "    def active_planes(self,mode=None):\n"
        "        mode=mode or (self.mechanism.mode if self.mechanism else self.mode.get())\n"
        "        return normalized_planes(mode,self.plane_assignments.get(mode))\n"
        "\n"
        "    def edit_planes(self):\n"
        "        mode=self.mechanism.mode if self.mechanism else self.mode.get()\n"
        "        w=tk.Toplevel(self.root); w.title(mode+' | Collision planes'); w.transient(self.root)\n"
        "        ttk.Label(w,text='Enter one plane (P1), multiple planes (P1, P2), or ALL. Custom names are supported. Disjoint planes assume enough physical depth separation except TAB vs non-carrier links, which are always checked.',wraplength=520,justify='left').pack(padx=12,pady=8)\n"
        "        table=ttk.Frame(w,padding=8); table.pack(fill='x')\n"
        "        ttk.Label(table,text='Physical object').grid(row=0,column=0,sticky='w')\n"
        "        ttk.Label(table,text='Occupied planes').grid(row=0,column=1,sticky='w')\n"
        "        vars={}\n"
        "        for i,(name,value) in enumerate(self.active_planes(mode).items(),1):\n"
        "            v=tk.StringVar(value=value); vars[name]=v\n"
        "            ttk.Label(table,text=name+(' (TAB carrier)' if name=='Link '+carrier_name(mode) else '')).grid(row=i,column=0,sticky='w',padx=4,pady=2)\n"
        "            ttk.Entry(table,textvariable=v,width=24).grid(row=i,column=1,sticky='ew',padx=4)\n"
        "        def reset_layout(flat=False):\n"
        "            for name,value in default_planes(mode).items():vars[name].set('P1' if flat and name.startswith('Link ') else value)\n"
        "        def apply():\n"
        "            try: layout=normalized_planes(mode,{name:v.get() for name,v in vars.items()})\n"
        "            except ValueError as e:messagebox.showerror('Invalid plane',str(e),parent=w);return\n"
        "            self.plane_assignments[mode]=layout\n"
        "            self.settings_changed()\n"
        "            try:self.save_state()\n"
        "            except (OSError,ValueError):pass\n"
        "            w.destroy()\n"
        "        f=ttk.Frame(w,padding=8); f.pack(fill='x')\n"
        "        ttk.Button(f,text='Suggested layout',command=reset_layout).pack(side='left')\n"
        "        ttk.Button(f,text='All links same plane',command=lambda:reset_layout(True)).pack(side='left',padx=5)\n"
        "        ttk.Button(f,text='Apply planes',command=apply).pack(side='right')\n"
        "        w.grab_set()\n"
        "    def invalidate(self):\n"
        "        self.scan_result=None; self.hit_artist.set_data([],[]); self.collision_label.set('Scan outdated. Run collision scan again.')\n"
        "    def settings_changed(self):\n"
        "        try:self.settings()\n"
        "        except ValueError as e:self.status.set(str(e));return\n"
        "        self.invalidate(); self.update_traces(); self.update_library()\n"
        "    def branches(self,m,s):\n"
        "        out=[]\n"
        "        for end in (s['lo'],s['hi']):\n"
        "            samples=[]; n=int(np.ceil(abs(end)/s['step'])); angles=np.linspace(0,end,n+1)\n"
        "            for a in angles:\n"
        "                solved=m.solve_tab(float(a))\n"
        "                if solved is None:break\n"
        "                samples.append((float(a),solved[1]))\n"
        "            out.append(samples)\n"
        "        return out\n"
        "    def update_traces(self):\n"
        "        if not self.mechanism or not any(v.get() for v in self.trace.values()):\n"
        "            for a in self.trace_art.values():a.set_data([],[])\n"
        "            self.sweep.set_segments([]); self.refresh(); return\n"
        "        try:s=self.settings()\n"
        "        except ValueError as e:self.status.set(str(e));return\n"
        "        neg,pos=self.branches(self.mechanism,s); samples=neg[:0:-1]+pos; pts=self.tracking()\n"
        "        for k,a in self.trace_art.items():\n"
        "            data=[]\n"
        "            if self.trace[k].get():\n"
        "                for _,(R,T,rot,j,q) in samples:\n"
        "                    if k in j:data.append(j[k])\n"
        "                    elif k in ('Left','Right') and pts is not None:data.append(R@pts[0 if k=='Left' else 1]+T)\n"
        "            a.set_data(*np.array(data).T if data else ([],[]))\n"
        "        segments=[]\n"
        "        if self.trace['Sweep'].get():\n"
        "            stride=max(1,math.ceil(len(samples)/70)); chosen=samples[::stride]\n"
        "            if samples and chosen[-1][0]!=samples[-1][0]:chosen.append(samples[-1])\n"
        "            for _,(R,T,*_) in chosen:segments.extend(p@R.T+T for k,p in self.curves.items() if self.assignment[k]=='TAB')\n"
        "        self.sweep.set_segments(segments); self.refresh()\n"
        "    def collision_geometry(self):\n"
        "        \"\"\"Build linework and fill any closed contours so enclosed areas are obstacles too.\"\"\"\n"
        "        if MultiLineString is None or LineString is None:\n"
        "            raise ValueError('Shapely unavailable. Install it: python -m pip install shapely')\n"
        "        if self.collision_cache is None:\n"
        "            geo={}\n"
        "            for group in COLORS:\n"
        "                parts=[p for k,p in self.curves.items()\n"
        "                       if self.assignment[k]==group and len(p)>1\n"
        "                       and np.any(np.linalg.norm(np.diff(p,axis=0),axis=1)>EPS)]\n"
        "                if parts:\n"
        "                    linework=unary_union(MultiLineString(parts))\n"
        "                    faces=list(polygonize(linework)) if group in ('TAB','BAB') else []\n"
        "                    geo[group]=unary_union([linework,*faces]) if faces else linework\n"
        "            self.collision_cache=geo\n"
        "        return self.collision_cache\n"
        "    @staticmethod\n"
        "    def trim_joint_zones(shape,points,radius):\n"
        "        \"\"\"Remove only the local pin/joint footprint where two members are intentionally connected.\"\"\"\n"
        "        if shape is None or shape.is_empty or not points:return shape\n"
        "        masks=[Point(p).buffer(max(float(radius),1e-4),resolution=24) for p in points]\n"
        "        return shape.difference(unary_union(masks))\n"
        "    def moving_link_geometries(self,r,m,s):\n"
        "        \"\"\"One union of member envelopes per physical rigid body, not per drawn edge.\"\"\"\n"
        "        if m is None or not r[3]:return {}\n"
        "        j=r[3]; width=float(s.get('link_half_width',0.))\n"
        "        bodies={}\n"
        "        for name,segments in physical_link_segments(m.mode).items():\n"
        "            keys=frozenset(k for edge in segments for k in edge)\n"
        "            if not keys.issubset(j):continue\n"
        "            shape=unary_union([LineString([j[a],j[b]]) for a,b in segments])\n"
        "            if width>0:shape=shape.buffer(width,resolution=16)\n"
        "            if not shape.is_empty:bodies[f'Link {name}']=(keys,shape)\n"
        "        return bodies\n"
        "    def collision_pairs(self,r,theta,s,m):\n"
        "        \"\"\"All TAB, linkage-bar, fixed-geometry and link-pair checks.\"\"\"\n"
        "        geo=self.collision_geometry()\n"
        "        if 'TAB' not in geo:\n"
        "            raise ValueError('Assign the TAB curves before collision checking.')\n"
        "        R,T,*_=r\n"
        "        obstacle_width=float(s.get('obstacle_half_width',0.))\n"
        "        tab=affine_transform(geo['TAB'],[R[0,0],R[0,1],R[1,0],R[1,1],T[0],T[1]])\n"
        "        if obstacle_width>0:tab=tab.buffer(obstacle_width,resolution=16)\n"
        "        fixed={g:(a.buffer(obstacle_width,resolution=16) if obstacle_width>0 else a) for g,a in geo.items()\n"
        "               if g!='TAB' and (g!='Unassigned' or s['unassigned'])}\n"
        "        closed=abs(theta)<EPS\n"
        "        mode=m.mode if m else (self.mechanism.mode if self.mechanism else self.mode.get())\n"
        "        planes=normalized_planes(mode,s.get('planes'))\n"
        "        pairs={}\n"
        "        # Closed-pose allowances apply only to the TAB/body seam, never to linkage bars.\n"
        "        for group,obstacle in fixed.items():\n"
        "            if not share_plane(planes,'TAB',group):continue\n"
        "            if closed and ((group=='BAB' and s['seam']) or group in s.get('closed_groups',[])):\n"
        "                continue\n"
        "            pairs[f'TAB vs {group}']=(tab,obstacle)\n"
        "        links=self.moving_link_geometries(r,m,s)\n"
        "        width=float(s.get('link_half_width',0.))\n"
        "        relief=float(s.get('joint_relief_radius',0.))\n"
        "        joint_radius=max(width+relief+0.01,1e-3)\n"
        "        self._tab_pin_verdicts={}\n"
        "        if m is not None and r[3]:\n"
        "            # Cache the closed-side reference for repeated evaluations. The\n"
        "            # actual skin is unchanged; the reference is not an obstacle.\n"
        "            cached=getattr(self,'_tab_side_cache',None)\n"
        "            refkey=(s.get('v19',{}).get('interior'),s.get('boundary'))\n"
        "            if cached is None or cached[0] is not geo.get('TAB') or cached[1] is not geo.get('BAB') or cached[2]!=refkey:\n"
        "                cached=(geo.get('TAB'),geo.get('BAB'),copy.deepcopy(refkey),tab_interior_reference(geo,s));self._tab_side_cache=cached\n"
        "            interior=cached[3]\n"
        "            ground_joints=ground_joint_keys(m.mode)\n"
        "            tab_joints=set(carrier_edge(m.mode))\n"
        "            # Every moving bar against each fixed group and the moving TAB.\n"
        "            for name,(edge,shape) in links.items():\n"
        "                ground_points=[r[3][k] for k in edge if k in ground_joints]\n"
        "                for group,obstacle in fixed.items():\n"
        "                    if ground_support_exempt(mode,name,group,s):continue\n"
        "                    if not share_plane(planes,name,group):continue\n"
        "                    # Ground hardpoints only belong to BAB, not arbitrary obstacles.\n"
        "                    fixed_shape=self.trim_joint_zones(shape,ground_points,joint_radius) if group=='BAB' else shape\n"
        "                    if not fixed_shape.is_empty:\n"
        "                        pairs[f'{name} vs {group}']=(fixed_shape,obstacle)\n"
        "                # Mandatory non-carrier checks, independent of plane. Only a\n"
        "                # shared-pin contact from the interior side may be exempted.\n"
        "                if name!='Link '+carrier_name(m.mode):\n"
        "                    tab_link,reason=tab_link_contact_shape(name,shape,tab,r,m,s,geo['TAB'],interior)\n"
        "                    self._tab_pin_verdicts[f'{name} vs TAB']=reason\n"
        "                    if not tab_link.is_empty:pairs[f'{name} vs TAB']=(tab_link,tab)\n"
        "            # Check all link pairs, removing only each shared pin region.\n"
        "            items=list(links.items())\n"
        "            for i,(name_a,(edge_a,shape_a)) in enumerate(items):\n"
        "                for name_b,(edge_b,shape_b) in items[i+1:]:\n"
        "                    if not share_plane(planes,name_a,name_b):continue\n"
        "                    shared=set(edge_a)&set(edge_b)\n"
        "                    shared_points=[r[3][k] for k in shared]\n"
        "                    a_test=self.trim_joint_zones(shape_a,shared_points,joint_radius)\n"
        "                    b_test=self.trim_joint_zones(shape_b,shared_points,joint_radius)\n"
        "                    if not a_test.is_empty and not b_test.is_empty:\n"
        "                        pairs[f'{name_a} vs {name_b}']=(a_test,b_test)\n"
        "        return pairs\n"
        "    def collision_measure(self,r,theta,s,m=None):\n"
        "        pairs=self.collision_pairs(r,theta,s,m if m is not None else self.mechanism)\n"
        "        values={name:float(a.distance(b)) for name,(a,b) in pairs.items()}\n"
        "        if not values:return None,[],values,pairs\n"
        "        minimum=min(values.values())\n"
        "        hits=[name for name,value in values.items()\n"
        "              if pairs[name][0].intersects(pairs[name][1]) or value<=1e-7 or value+1e-9<required_clearance(name,s)]\n"
        "        return minimum,hits,values,pairs\n"
        "    def distances(self,r,theta,s,m=None):\n"
        "        minimum,hits,_,_=self.collision_measure(r,theta,s,m)\n"
        "        return minimum,hits\n"
        "    def live_check(self,r):\n"
        "        self.hit_outline.set_visible(False); self.contact_artist.set_visible(False); self.near_artist.set_visible(False)\n"
        "        if not self.live.get():\n"
        "            self.quick_collision.set('Live collision check off.'); self.collision_label.set('Live check off.\\n'+(self.scan_text(self.scan_result) if self.scan_result else 'Run collision scan to evaluate the full range.')); return\n"
        "        tail='\\n'+self.scan_text(self.scan_result) if self.scan_result else '\\nRun collision scan to evaluate the full range.'\n"
        "        if r is None:self.quick_collision.set('TAB angle unreachable.');self.collision_label.set('Current pose: no valid assembly.'+tail);return\n"
        "        try:\n"
        "            s=self.settings(); theta=self.angle.get() if self.drive.get()=='Mechanism' else (0 if all(abs(v.get())<EPS for v in self.manual) else 1)\n"
        "            d,hit,values,pairs=self.collision_measure(r,theta,s,self.mechanism)\n"
        "            nearest_pair=min(values,key=values.get) if values else None\n"
        "            text='Current: '+('FAIL — '+', '.join(hit) if hit else 'clear' if values else 'no eligible collision pairs')+(f' | minimum {d:.2f} mm ({nearest_pair})' if d is not None else '')\n"
        "            self.quick_collision.set(('FAIL: '+hit[0]+(f' (+{len(hit)-1} more)' if len(hit)>1 else '')+f' | {values[hit[0]]:.2f} / {required_clearance(hit[0],s):g} mm' if hit else (f'Current clear: min {d:.2f} mm ({nearest_pair})' if d is not None else 'No eligible collision pairs')))\n"
        "            self.collision_label.set(text+tail)\n"
        "            if hit:\n"
        "                contacts=[]; near=[]; counts=[]\n"
        "                for name in hit:\n"
        "                    moving,obstacle=pairs[name]\n"
        "                    pts,exact=contact_locations(moving,obstacle)\n"
        "                    exact=exact or values[name]<=PIN_CONTACT_TOL\n"
        "                    counts.append(f'{name}: {values[name]:.2f} / {required_clearance(name,s):g} mm ('+('overlap' if exact else 'clearance violation')+')')\n"
        "                    (contacts if exact else near).extend(pts)\n"
        "                for artist,pts in ((self.contact_artist,contacts),(self.near_artist,near)):\n"
        "                    artist.set_data(*np.array(pts).T if pts else ([],[])); artist.set_visible(bool(pts))\n"
        "                self.collision_label.set(text+'\\n'+ '; '.join(counts)+tail)\n"
        "        except ValueError as e:self.quick_collision.set(str(e));self.collision_label.set(str(e))\n"
        "    def evaluate(self,m,s):\n"
        "        self.validate_region(m.p,s); branches=self.branches(m,s); results=[]; all_hits=[]; total=0; all_d=[]; pair_minima={}; max_rot=0\n"
        "        for branch,end,direction in zip(branches,(s['lo'],s['hi']),('CW','CCW')):\n"
        "            safe=0.; safe_input=0.; safe_reach=0.; safe_d=[]; qualities=[]; first=None; failed=False; count=0; last=0.; last_rot=0.; prev=0.\n"
        "            for theta,r in branch:\n"
        "                d,hit,pair_values,_=self.collision_measure(r,theta,s,m); total+=1; last=theta\n"
        "                for pair_name_value,pair_distance in pair_values.items():\n"
        "                    pair_minima[pair_name_value]=min(pair_minima.get(pair_name_value,float('inf')),pair_distance)\n"
        "                pair_name=min(pair_values,key=pair_values.get) if pair_values else None\n"
        "                rot=r[2]; prev=rot; last_rot=rot; max_rot=max(max_rot,abs(rot))\n"
        "                if d is not None:all_d.append((d,pair_name))\n"
        "                if hit:\n"
        "                    count+=1; all_hits.append((theta,r[3]['B'].tolist(),hit))\n"
        "                    if not failed:first={'angle':theta,'groups':hit}\n"
        "                    failed=True\n"
        "                if not failed:\n"
        "                    safe_reach=theta\n"
        "                    qualities.append(r[4])\n"
        "                    if d is not None:safe_d.append((d,pair_name))\n"
        "                    if abs(rot)>=safe:safe=abs(rot); safe_input=theta\n"
        "            safe_clear=min(safe_d,key=lambda item:item[0]) if safe_d else (None,None)\n"
        "            results.append(dict(direction=direction,safe=safe,safe_input=safe_input,safe_reach=safe_reach,\n"
        "                                clear=safe_clear[0],clear_pair=safe_clear[1],\n"
        "                                quality=min(qualities) if qualities else None,first=first,\n"
        "                                reach=last,rot=last_rot,stopped=not branch or abs(last-end)>1e-6,hits=count))\n"
        "        # Closed pose appears in both branches; count it only once.\n"
        "        if len(branches[0]) and len(branches[1]):\n"
        "            total-=1\n"
        "            if len(all_hits)>1 and all_hits[0][0]==0:\n"
        "                for i in range(1,len(all_hits)):\n"
        "                    if all_hits[i][0]==0:all_hits.pop(i);break\n"
        "        best=max(results,key=lambda b:(b['safe'],b['clear'] if b['clear'] is not None else -1,b['quality'] if b['quality'] is not None else -1))\n"
        "        global_item=min(all_d,key=lambda item:item[0]) if all_d else (None,None)\n"
        "        result=dict(best=best,branches=results,hits=len(all_hits),total=total,\n"
        "                    global_clear=global_item[0],global_clear_pair=global_item[1],pair_minima=pair_minima,\n"
        "                    max_rot=max_rot,marks=all_hits,settings=s)\n"
        "        result['full_range_feasible']=full_range_feasible(result)\n"
        "        result['clearance_margin']=min((distance-required_clearance(name,s) for name,distance in pair_minima.items()),default=None)\n"
        "        return result\n"
        "    def scan_text(self,r):\n"
        "        if not r:return 'No scan.'\n"
        "        b=r['best']; fmt=lambda n:'n/a' if n is None else f'{n:.2f}'\n"
        "        safe_pair=f\" ({b['clear_pair']})\" if b.get('clear_pair') else ''\n"
        "        global_pair=f\" ({r['global_clear_pair']})\" if r.get('global_clear_pair') else ''\n"
        "        lines=[f\"Best safe opening: {b['safe']:.1f}° ({b['direction']}, TAB {b['safe_input']:.1f}°) | {r['hits']}/{r['total']} failing samples\",\n"
        "               f\"Best branch minimum safe clearance: {fmt(b['clear'])} mm{safe_pair} | transmission: {fmt(b['quality'])}°\",\n"
        "               f\"Full scan minimum clearance: {fmt(r['global_clear'])} mm{global_pair}\"]\n"
        "        if 'full_range_feasible' in r:lines.append('Full requested motion: '+('PASS (sampled)' if r['full_range_feasible'] else 'FAIL or incomplete'))\n"
        "        if r.get('clearance_margin') is not None:lines.append(f\"Worst clearance margin: {r['clearance_margin']:.2f} mm\")\n"
        "        for a in r['branches']:\n"
        "            first=a['first']; lines.append(f\"{a['direction']}: reaches TAB {a['reach']:.1f}°\"+(' (unreachable / reversal / closure limit)' if a['stopped'] else '')+(f\"; first fail {first['angle']:.1f}°: {', '.join(first['groups'])}\" if first else '; no sampled violation'))\n"
        "        layout=r.get('settings',{}).get('planes',{})\n"
        "        if layout:lines.append('Plane layout: '+ ' | '.join(f'{name}: {plane}' for name,plane in layout.items())+' (disjoint planes assumed clear)')\n"
        "        tightest=sorted(r.get('pair_minima',{}).items(),key=lambda item:item[1])[:6]\n"
        "        if tightest:\n"
        "            lines.append('Tightest pair clearances (full scan): '+' | '.join(f'{name}: {value:.2f} / {required_clearance(name,r[\"settings\"]):g} mm' for name,value in tightest))\n"
        "        return '\\n'.join(lines)\n"
        "    def run_scan(self):\n"
        "        if not self.mechanism:self.status.set('Configure a mechanism first.');return None\n"
        "        try:\n"
        "            s=self.settings(); self.status.set('Evaluating sampled configurations…'); self.root.update_idletasks(); r=self.evaluate(self.mechanism,s); self.scan_result=r; self.hit_artist.set_data(*np.array([x[1] for x in r['marks']]).T if r['marks'] else ([],[])); self.collision_label.set(self.scan_text(r)); self.guidance.set(self.advice(r)); self.refresh(); self.status.set('Collision scan complete. Enable failed samples or use Go to first failure to inspect.'); return r\n"
        "        except ValueError as e:self.status.set(str(e));self.collision_label.set(str(e));return None\n"
        "    def jump_failure(self):\n"
        "        if not self.scan_result:return self.status.set('Run collision scan first.')\n"
        "        if self.scan_result['settings']!=self.settings_safe():return self.status.set('Scan settings changed; run a fresh scan first.')\n"
        "        failures=[b['first'] for b in self.scan_result['branches'] if b['first']]\n"
        "        first=min(failures,key=lambda item:abs(item['angle'])) if failures else None\n"
        "        if not first:return self.status.set('No sampled collision/clearance failure in either direction.')\n"
        "        if not self.manual_limits[0]<=first['angle']<=self.manual_limits[1]:return self.status.set(f\"First failure {first['angle']:.2f}° is outside manual limits; widen limits to inspect it.\")\n"
        "        self.drive.set('Mechanism'); self.edit.set(False); self.angle.set(first['angle']); self.refresh(); self.status.set(f\"First failure at {first['angle']:.2f}°: \"+', '.join(first['groups']))\n"
        "    def clear_overlays(self):\n"
        "        for v in self.trace.values():v.set(False)\n"
        "        self.invalidate(); self.update_traces(); self.refresh()\n"
        "    def advice(self,r):\n"
        "        b=r['best']; target=r['settings']['target']; out=[f\"Best direction: {b['direction']}; safe opening {b['safe']:.1f}° / target {target:g}°.\"]\n"
        "        coordinate=r['settings'].get('drive_coordinate','AB')\n"
        "        if b['first']:out.append('First restriction: '+', '.join(b['first']['groups'])+f\" at {coordinate} {b['first']['angle']:.1f}°. Inspect the named link/body pair, then reposition joints or revise link routing to increase separation.\")\n"
        "        if b['stopped']:out.append('Requested range is unreachable on the selected branch: possible linkage closure limit or TAB rotation reversal.')\n"
        "        if b['quality'] is not None and b['quality']<30:out.append('Transmission angle below 30°: try different rocker/coupler geometry. 30° is a screening heuristic, not a requirement.')\n"
        "        if r.get('direction_failed'):out.append('Initial opening direction is not upward in the selected deployment direction; the optimizer will reject this geometry.')\n"
        "        if r.get('full_range_feasible') is False:out.append('Full requested range fails or is incomplete; refinement will not accept this geometry.')\n"
        "        if b['safe']>=target:out.append('Target reached in sampled curve model. Check clearances, link packaging and 3D geometry before shortlisting.')\n"
        "        else:out.append('Save this version, modify one or two pivots by a small increment, rescan and compare under the same settings.')\n"
        "        if r['settings']['unassigned'] and any(self.assignment[k]=='Unassigned' for k in self.curves):out.append('Unassigned curves are included; classify duplicates before trusting collision results.')\n"
        "        return '\\n'.join(out)\n"
        "    def refine(self):\n"
        "        if not self.mechanism:return self.status.set('Configure or load a mechanism first.')\n"
        "        k=self.selected_joint.get()\n"
        "        if k not in self.mechanism.p:return self.status.set('Select an existing joint in the Mechanism tab.')\n"
        "        try:\n"
        "            step=float(self.refine_step.get()); s=self.settings()\n"
        "            if not math.isfinite(step) or step<=0:raise ValueError('Refinement step must be positive.')\n"
        "            base=self.mechanism; target=s['target']; snap_to_body=False\n"
        "            # Finer than a coarse user scan, without changing the UI until a trial is accepted.\n"
        "            s=dict(s); s['step']=min(s['step'],0.5)\n"
        "            if s['lo']==s['hi']:raise ValueError('Specify a nonzero optimization motion range.')\n"
        "            if snap_to_body and not any(self.assignment.get(k) in ('TAB','BAB') for k in self.curves):raise ValueError('Assign TAB or BAB curves before enabling snap-to-aerobody optimization.')\n"
        "            try:original=self.evaluate(base,s)\n"
        "            except ValueError:\n"
        "                if not self.region_violations(base.p):raise\n"
        "                original=None\n"
        "            # Prefer target attainment, then safe clearance and transmission;\n"
        "            # before target, prioritize additional safe rotation. No global optimum claim.\n"
        "            def score(r):\n"
        "                b=r['best'];return (min(target,b['safe']),r.get('score19',0.),r['clearance_margin'] if r['clearance_margin'] is not None else -1.,\n"
        "                                    b['quality'] if b['quality'] is not None else -1.,r['global_clear'] if r['global_clear'] is not None else -1.)\n"
        "            winner=base; result=original if full_range_feasible(original) else None\n"
        "            tried=0; rejected=0; snapped=0; seen=set(); reasons=[]\n"
        "            for dx,dy in [(-1,0),(1,0),(0,-1),(0,1),(-1,-1),(-1,1),(1,-1),(1,1)]:\n"
        "                self.status.set(f'Refining joint {k}: testing {tried+1}/8 neighbours…'); self.root.update_idletasks(); tried+=1\n"
        "                p=base.serial(); candidate=base.p[k]+step*np.array([dx,dy])\n"
        "                if snap_to_body:\n"
        "                    candidate=self.nearest_aerobody_point(candidate); snapped+=1\n"
        "                    token=tuple(np.round(candidate,8))\n"
        "                    if token in seen:continue\n"
        "                    seen.add(token)\n"
        "                p[k]=candidate.tolist()\n"
        "                try:m=Mechanism(base.mode,p); self.validate_region(m.p,s); r=self.evaluate(m,s)\n"
        "                except ValueError as e:rejected+=1;reasons.append(str(e));continue\n"
        "                if not full_range_feasible(r):\n"
        "                    rejected+=1\n"
        "                    fail=[b['first'] for b in r['branches'] if b['first']]\n"
        "                    if fail:\n"
        "                        first=min(fail,key=lambda item:abs(item['angle']))\n"
        "                        reasons.append(f\"{first['angle']:.1f}°: \"+', '.join(first['groups']))\n"
        "                    elif any(b['stopped'] for b in r['branches']):reasons.append('Closure limit before requested endpoint')\n"
        "                    else:reasons.append('No eligible collision measurements')\n"
        "                    continue\n"
        "                if result is None or score(r)>score(result):winner,result=m,r\n"
        "            if winner is base:\n"
        "                self.status.set(f'No feasible improvement for {k}; {rejected}/8 trials rejected. Current geometry unchanged.')\n"
        "                self.guidance.set((self.advice(original)+'\\n' if original else '')+'Full-motion rejection examples: '+('; '.join(dict.fromkeys(reasons)) if reasons else 'No trial improved the feasible baseline.'))\n"
        "                return\n"
        "            self.step.set(f\"{s['step']:g}\"); self.install_mechanism(winner); self.scan_result=result; self.hit_artist.set_data(*np.array([x[1] for x in result['marks']]).T if result['marks'] else ([],[])); self.guidance.set(self.advice(result)); self.refresh()\n"
        "            self.status.set(f'Refined {k}: {result[\"best\"][\"safe\"]:.1f}° safe opening; FULL RANGE PASS at {s[\"step\"]:g}° step; {rejected}/8 rejected'+(f'; {snapped} trials projected onto TAB/BAB' if snap_to_body else '')+'. Save as a new candidate if useful.')\n"
        "        except ValueError as e:self.status.set(str(e))\n"
        "    def add_design(self):\n"
        "        if not self.mechanism:return self.status.set('Configure a mechanism before saving a candidate.')\n"
        "        name=self.name.get().strip()\n"
        "        if not name:return self.status.set('Enter a candidate name.')\n"
        "        if any(d['name']==name for d in self.designs):return self.status.set('Use a new name to preserve the previous candidate.')\n"
        "        r=self.run_scan()\n"
        "        if r is None:return\n"
        "        self.designs.append(dict(name=name,mode=self.mechanism.mode,points=self.mechanism.serial(),metrics=r,signature=self.signature(),shortlist=False,parent=self.active_design)); self.active_design=name; self.save_designs(); self.update_library(); self.name.set(f'Candidate {len(self.designs)+1:02d}'); self.status.set('Candidate saved: '+name)\n"
        "    def save_designs(self):self.write_json(self.designfile,{'designs':self.designs})\n"
        "    def update_library(self):\n"
        "        if not hasattr(self,'table'):return\n"
        "        self.table.delete(*self.table.get_children()); sig=self.signature()\n"
        "        try:settings=self.settings()\n"
        "        except ValueError:settings=None\n"
        "        def rank(i):\n"
        "            d=self.designs[i]; b=d['metrics']['best']; return (d['signature']==sig and d['metrics']['settings']==settings,full_range_feasible(d['metrics']),b['safe'],b['clear'] if b['clear'] is not None else -1,b['quality'] if b['quality'] is not None else -1)\n"
        "        for i in sorted(range(len(self.designs)),key=rank,reverse=True):\n"
        "            d=self.designs[i]; r=d['metrics']; b=r['best']; same=d['signature']==sig and r['settings']==settings; flag=('YES' if d.get('shortlist') else '')+(' *' if not same else '')+(' FAIL' if same and not full_range_feasible(r) else ''); fmt=lambda v:'—' if v is None else f'{v:.1f}'\n"
        "            self.table.insert('','end',iid=str(i),values=(d['name'],d['mode'],fmt(b['safe']),fmt(b['clear']),fmt(b['quality']),r['hits'],flag,self.ratio_string(Mechanism(d['mode'],d['points']))))\n"
        "    def chosen(self):\n"
        "        s=self.table.selection(); return int(s[0]) if s else None\n"
        "    def design_selected(self,_):\n"
        "        i=self.chosen()\n"
        "        if i is None:return\n"
        "        d=self.designs[i]; self.guidance.set(('Stored metrics from different geometry/settings; rescan before comparing.\\n' if d['signature']!=self.signature() or d['metrics']['settings']!=self.settings_safe() else '')+self.advice(d['metrics'])+'\\n'+self.describe_links(Mechanism(d['mode'],d['points'])))\n"
        "    def settings_safe(self):\n"
        "        try:return self.settings()\n"
        "        except ValueError:return None\n"
        "    def load_design(self):\n"
        "        i=self.chosen()\n"
        "        if i is None:return self.status.set('Select a candidate row first.')\n"
        "        d=self.designs[i]; s=d['metrics']['settings']; self.lo.set(str(s['lo'] if s.get('drive_coordinate')=='TAB' else -90));self.hi.set(str(s['hi'] if s.get('drive_coordinate')=='TAB' else 90));self.step.set(str(s['step'] if s.get('drive_coordinate')=='TAB' else 1));self.target.set(str(s['target']));self.threshold.set(str(s['threshold']));self.link_half_width.set(str(s.get('link_half_width',0.)));self.obstacle_half_width.set(str(s.get('obstacle_half_width',0.)));self.joint_relief_radius.set(str(s.get('joint_relief_radius',0.)));self.unassigned.set(s['unassigned']);self.seam.set(s['seam']);\n"
        "        self.plane_assignments[d['mode']]=normalized_planes(d['mode'],s.get('planes'))\n"
        "        self.pair_clearances[d['mode']]=normalize_clearances(d['mode'],s.get('pair_clearances'))\n"
        "        try:self.install_mechanism(Mechanism(d['mode'],d['points']))\n"
        "        except ValueError as e:return self.status.set('Candidate not loaded: '+str(e))\n"
        "        snapshot=d.get('geometry_snapshot') or {}; same_geometry=(snapshot.get('closed_signature')==self.signature() or d['signature']==self.signature()); self.closed_groups=list(s.get('closed_groups',[])) if same_geometry else []; self.closed_signature=self.signature() if self.closed_groups else None; self.invalidate(); self.refresh(); self.active_design=d['name']; self.name.set(d['name']+' revision'); self.update_library(); self.status.set('Loaded '+d['name']+' — edit joints, then save as new candidate.'); self.tabs.select(self.tab_ids['mech']); self._candidate_load_ok=True\n"
        "    def shortlist(self):\n"
        "        i=self.chosen()\n"
        "        if i is None:return self.status.set('Select a candidate first.')\n"
        "        d=self.designs[i]\n"
        "        if not d.get('shortlist') and sum(x.get('shortlist',False) for x in self.designs)>=3:return self.status.set('Three shortlisted already; unmark one first.')\n"
        "        d['shortlist']=not d.get('shortlist',False); self.save_designs(); self.update_library(); self.table.selection_set(str(i))\n"
        "    def delete_design(self):\n"
        "        i=self.chosen()\n"
        "        if i is not None and messagebox.askyesno('Delete candidate','Delete '+self.designs[i]['name']+'?',parent=self.root):self.designs.pop(i);self.save_designs();self.update_library()\n"
        "    def ratio_string(self,m):\n"
        "        _,v,_,_=loop_info(m)\n"
        "        return '1:'+':'.join(f'{v[k]/v[\"s\"]:.2f}' for k in 'pql')\n"
        "    def describe_links(self,m):\n"
        "        _,v,g,kind=loop_info(m)\n"
        "        return f\"First loop: {kind}; p+q−s−l = {g:.2f} mm. Ratios s:p:q:l = 1:{v['p']/v['s']:.3f}:{v['q']/v['s']:.3f}:{v['l']/v['s']:.3f}.\" + (' Six-bar overall motion is not classified by this first-loop test.' if m.mode!='4-bar' else '')\n"
        "    def export_link_info(self,d):\n"
        "        _,v,_,kind=loop_info(Mechanism(d['mode'],d['points']))\n"
        "        return [kind,*[v[k] for k in 'spql'],*[v[k]/v['s'] for k in 'pql']]\n"
        "    def update_link_table(self):\n"
        "        if not hasattr(self,'link_table'):return\n"
        "        self.link_table.delete(*self.link_table.get_children())\n"
        "        m=self.mechanism\n"
        "        if not m:self.class_info.set('No mechanism configured.');return\n"
        "        ranks,v,g,kind=loop_info(m)\n"
        "        for e in m.links():\n"
        "            n=np.linalg.norm(m.p[e[0]]-m.p[e[1]])\n"
        "            self.link_table.insert('','end',values=(''.join(e),ranks.get(e,'—'),f'{n:.2f}',f'{n/v[\"s\"]:.3f}'))\n"
        "        self.link_table.configure(height=min(10,len(m.links())))\n"
        "        self.class_info.set(self.describe_links(m))\n"
        "    def examples(self):\n"
        "        w=tk.Toplevel(self.root); w.title('Mechanism example library'); w.geometry('670x650'); choice=tk.StringVar(value='Crank-rocker');\n"
        "        ttk.Label(w,text='Select a configuration. Examples are normalized seeds, not collision-checked designs.',wraplength=620).pack(pady=6)\n"
        "        box=ttk.Combobox(w,textvariable=choice,values=list(EXAMPLES),state='readonly');box.pack(fill='x',padx=10)\n"
        "        fig=Figure(figsize=(6,4),dpi=100);ax=fig.add_subplot(111); canvas=FigureCanvasTkAgg(fig,master=w);canvas.get_tk_widget().pack(fill='both',expand=True)\n"
        "        info=tk.StringVar();ttk.Label(w,textvariable=info,wraplength=620,justify='left').pack(padx=10,pady=6)\n"
        "        animation={'job':None,'frames':[],'i':0,'playing':False,'m':None,'bounds':None}\n"
        "        playtext=tk.StringVar(value='Play motion'); angletext=tk.StringVar(value='TAB: 0°')\n"
        "        def stop():\n"
        "            if animation['job'] is not None:w.after_cancel(animation['job']);animation['job']=None\n"
        "            animation['playing']=False;playtext.set('Play motion')\n"
        "        def render(a,r):\n"
        "            m=animation['m']; j=r[3]; ax.clear();ax.set_aspect('equal');ax.grid(alpha=.2)\n"
        "            for u,v in m.links():\n"
        "                pts=np.array([j[u],j[v]]); carrier=(u,v)==carrier_edge(m.mode)\n"
        "                ax.plot(*pts.T,'o-',lw=4 if carrier else 2,color=edge_color(m.mode,(u,v)))\n"
        "            for k,v in j.items():ax.annotate(k,v,xytext=(5,5),textcoords='offset points')\n"
        "            lo,hi=animation['bounds'];ax.set_xlim(lo[0],hi[0]);ax.set_ylim(lo[1],hi[1]);angletext.set(f'TAB rotation: {a:.1f}°');canvas.draw_idle()\n"
        "        def tick():\n"
        "            if not animation['playing']:return\n"
        "            frames=animation['frames']; i=animation['i'];render(*frames[i]);animation['i']=(i+1)%len(frames);animation['job']=w.after(60,tick)\n"
        "        def toggle():\n"
        "            if animation['playing']:stop()\n"
        "            else:animation['playing']=True;playtext.set('Pause motion');tick()\n"
        "        def preview(*_):\n"
        "            stop(); mode,p=EXAMPLES[choice.get()];m=Mechanism(mode,p);animation['m']=m\n"
        "            neg,pos=self.branches(m,{'lo':-180,'hi':180,'step':3});frames=neg[:0:-1]+pos\n"
        "            pts=np.array([v for _,r in frames for v in r[3].values()]);lo=pts.min(axis=0);hi=pts.max(axis=0);pad=max(hi-lo)*.15+.1;animation['bounds']=(lo-pad,hi+pad)\n"
        "            animation['frames']=frames+frames[-2:0:-1];animation['i']=len(neg)-1;render(0,m.solve(0))\n"
        "            info.set(self.describe_links(m)+'\\nClosed projected crossing pairs (not a collision verdict): '+(', '.join(crossing_pairs(m,m.p)) or 'none')+'\\nTAB carrier: '+''.join(carrier_edge(mode))+'. Preview follows connected sampled range; not a vehicle collision check.')\n"
        "        f=ttk.Frame(w);f.pack(fill='x',padx=10);ttk.Button(f,textvariable=playtext,command=toggle).pack(side='left');ttk.Button(f,text='Reset preview',command=preview).pack(side='left',padx=5);ttk.Label(f,textvariable=angletext).pack(side='left')\n"
        "        def close():stop();w.destroy()\n"
        "        w.protocol('WM_DELETE_WINDOW',close)\n"
        "        def load():\n"
        "            mode,p=EXAMPLES[choice.get()]; width=self.span; scale=width*.045; origin=np.array([-width*.32,width*.16]); q={k:(origin+scale*np.array(v)).tolist() for k,v in p.items()}\n"
        "            if not messagebox.askyesno('Load seed','Replace the active mechanism with this illustrative seed? Saved candidates are retained.',parent=w):return\n"
        "            try:self.install_mechanism(Mechanism(mode,q));close()\n"
        "            except ValueError as e:messagebox.showerror('Seed rejected',str(e),parent=w)\n"
        "        box.bind('<<ComboboxSelected>>',preview);ttk.Button(w,text='Load scaled seed into viewer',command=load).pack(pady=8);preview()\n"
        "    def start_pool(self):\n"
        "        self.reset();self.pending=None;self.pick_track=None;self.pick_pivot=False;self.boundary_pending=None;self.edit.set(False);self.pool=[];self.pool_mode=self.mode.get();self.status.set(f'Place {len(JOINTS[self.pool_mode])} unlabeled points in any order. Right-click undoes last; Escape cancels.');self.refresh()\n"
        "    def connect_pool(self):\n"
        "        if self.pool is None:return\n"
        "        mode=self.pool_mode; points=np.array(self.pool);w=tk.Toplevel(self.root);w.title('Connect picked points');w.transient(self.root);w.grab_set()\n"
        "        ttk.Label(w,text='Choose the two point numbers for each segment. Shared joints must use the same point number. Grey segments are fixed ground references; Watt I has only AD fixed.',wraplength=520).grid(row=0,column=0,columnspan=4,padx=8,pady=8)\n"
        "        edges=topology_edges(mode); fields=[]\n"
        "        values=[str(i+1) for i in range(len(points))]; roles={}\n"
        "        # Shared role variables ensure edges remain consistent; the user connects named segments using arbitrary picked points.\n"
        "        for k in JOINTS[mode]:roles[k]=tk.StringVar()\n"
        "        for i,(a,b) in enumerate(edges,1):\n"
        "            ttk.Label(w,text=a+b).grid(row=i,column=0,padx=5,pady=3);ttk.Combobox(w,textvariable=roles[a],values=values,state='readonly',width=5).grid(row=i,column=1);ttk.Label(w,text='→').grid(row=i,column=2);ttk.Combobox(w,textvariable=roles[b],values=values,state='readonly',width=5).grid(row=i,column=3,padx=5)\n"
        "        def apply():\n"
        "            try:\n"
        "                ids={k:int(v.get())-1 for k,v in roles.items()}\n"
        "                if len(set(ids.values()))!=len(ids):raise ValueError('Each joint must use a different picked point.')\n"
        "                self.install_mechanism(Mechanism(mode,{k:points[i] for k,i in ids.items()}));w.destroy()\n"
        "            except (ValueError,IndexError) as e:messagebox.showerror('Invalid connections',str(e),parent=w)\n"
        "        def cancel():\n"
        "            self.pool=None;self.refresh();w.destroy()\n"
        "        ttk.Button(w,text='Build mechanism',command=apply).grid(row=len(edges)+1,column=0,columnspan=2,pady=8);ttk.Button(w,text='Cancel',command=cancel).grid(row=len(edges)+1,column=2,columnspan=2);w.protocol('WM_DELETE_WINDOW',cancel)\n"
        "    def build_effort(self):\n"
        "        self.heading(self.effort,'Ideal quasi-static lifting effort');self.note(self.effort,'Enter actual TAB mass, closed-pose centre of mass (plot coordinates), and perpendicular operating handle length. Leave unknown values blank. Positive torque acts CCW; negative acts CW.')\n"
        "        for name,var in zip(['TAB mass [kg]','COM X [mm]','COM Y [mm]','Handle length [mm]'],self.effort_vars):\n"
        "            f=self.row(self.effort);ttk.Label(f,text=name,width=22).pack(side='left');ttk.Entry(f,textvariable=var,width=13).pack(side='left')\n"
        "        self.check(self.effort,'Show centre of mass on plot',self.show_com,self.refresh,'Plot the moving COM in the vehicle frame.').pack(anchor='w')\n"
        "        self.check(self.effort,'Use manual slider limits for effort plot',self.effort_manual,lambda:None,'Restrict the effort graph to the manually allowed angle range.').pack(anchor='w')\n"
        "        self.effort_live=tk.StringVar(value='Configure a mechanism.'); ttk.Label(self.effort,textvariable=self.effort_live,wraplength=445,justify='left').pack(anchor='w',pady=5)\n"
        "        self.button(self.effort,'Apply inputs',self.refresh,'Update current ideal angular ratio and gravitational torque.').pack(anchor='w');self.button(self.effort,'Plot AB effort vs TAB angle',self.effort_plot,'Calculate angular speed ratio and gravity torque across connected scan branches.').pack(anchor='w',pady=4)\n"
        "        self.note(self.effort,'The effort plot uses TAB angle on the horizontal axis; derivatives and torque/handle force remain referenced to the internal AB crank. It is not collision-filtered. Handle length is a lever rigidly attached to input AB, not TAB width. Angular torque ratio applies to a pure output couple, not to a person lifting a TAB edge. Gravity calculation ignores friction, springs, inertia, linkage weight and unequal load sharing. A near-zero angular velocity ratio does not imply zero lifting force.')\n"
        "    def effort_parameters(self):\n"
        "        v=[None if not x.get().strip() else float(x.get()) for x in self.effort_vars]\n"
        "        if any(a is not None and not math.isfinite(a) for a in v) or any(v[i] is not None and v[i]<=0 for i in (0,3)):raise ValueError('Use finite values and positive mass / handle length.')\n"
        "        return (None if None in v[1:3] else np.array(v[1:3]),v[0],None if v[3] is None else v[3]/1000)\n"
        "    def update_effort_live(self,r):\n"
        "        if not hasattr(self,'effort_live'):return\n"
        "        if not self.mechanism or self.drive.get()!='Mechanism' or r is None:self.effort_live.set('Drive a valid mechanism pose.');return\n"
        "        m=self.mechanism; j=r[3]; layout=self.active_planes(m.mode)\n"
        "        crossings=[pair+(' [same plane]' if share_plane(layout,*['Link '+name for name in pair.split(' / ')]) else ' [separate planes]') for pair in crossing_pairs(m,j)]\n"
        "        ground=m.p['D']-m.p['A']; alpha=math.degrees(math.atan2(ground[1],ground[0]));\n"
        "        base=f'Ground orientation: {alpha:.1f}° | first-loop branch: {m.side1:+d}'+(f' | second-loop branch: {m.side2:+d}' if m.mode!='4-bar' else '')+'\\nProjected crossings: '+(', '.join(crossings) or 'none')\n"
        "        self.pose_info.set(self.pose_info.get()+'\\n'+base)\n"
        "        try:\n"
        "            solved=m.solve_tab(self.angle.get())\n"
        "            out=None if solved is None else effort_at(m,solved[0],*self.effort_parameters())\n"
        "        except ValueError as e:self.effort_live.set(str(e));return\n"
        "        if out is None:self.effort_live.set('Derivative unavailable near closure limit.');return\n"
        "        d,dy,t,f=out; ma='near-zero output rotation' if abs(d)<1e-5 else f'{1/abs(d):.3f}'\n"
        "        self.effort_live.set(f'TAB / AB angular ratio dφ/dθ: {d:.4f}\\nIdeal pure-couple torque ratio: {ma}'+('\\nCOM vertical derivative: %.4f m/rad'%dy if dy is not None else '')+('\\nGravity torque at AB: %.3f N·m'%t if t is not None else '')+('\\nEquivalent AB handle force: %.2f N (signed)'%f if f is not None else ''))\n"
        "    def effort_plot(self):\n"
        "        if not self.mechanism:return self.status.set('Configure a mechanism first.')\n"
        "        try:params=self.effort_parameters();s=self.settings()\n"
        "        except ValueError as e:return self.status.set(str(e))\n"
        "        if self.effort_manual.get():s=dict(s,lo=self.manual_limits[0],hi=self.manual_limits[1])\n"
        "        neg,pos=self.branches(self.mechanism,s); data=[]\n"
        "        for a,_ in neg[:0:-1]+pos:\n"
        "            solved=self.mechanism.solve_tab(a)\n"
        "            r=None if solved is None else effort_at(self.mechanism,solved[0],*params);data.append([a,*([np.nan]*4 if r is None else [np.nan if x is None else x for x in r])])\n"
        "        if not data:return self.status.set('No connected samples.')\n"
        "        data=np.array(data);w=tk.Toplevel(self.root);w.title('Ideal lifting effort (not collision-filtered)');w.geometry('730x700');fig=Figure(figsize=(7,6),dpi=100)\n"
        "        series=[(1,'dφ / dθ')]+[(i,n) for i,n in [(2,'COM dy/dθ [m/rad]'),(3,'AB gravity torque [N·m]'),(4,'AB handle force [N]')] if np.isfinite(data[:,i]).any()]\n"
        "        for k,(i,n) in enumerate(series,1):\n"
        "            ax=fig.add_subplot(len(series),1,k);ax.plot(data[:,0],data[:,i]);ax.set_ylabel(n);ax.grid(alpha=.3);ax.axhline(0,color='grey',lw=.6)\n"
        "            if k==len(series):ax.set_xlabel('TAB rotation Δφ [deg]')\n"
        "        fig.tight_layout();canvas=FigureCanvasTkAgg(fig,master=w);canvas.get_tk_widget().pack(fill='both',expand=True);canvas.draw();ttk.Label(w,text='Connected scan range; may include collisions. Force is signed; magnitude is effort.').pack();\n"
        "        if np.isfinite(data[:,4]).any():ttk.Label(w,text=f'Peak sampled absolute handle force: {np.nanmax(np.abs(data[:,4])):.2f} N (includes any colliding poses)').pack()\n"
        "\n"
        "    def export_designs(self):\n"
        "        path=self.folder/'TAB_Hinge_Design_Comparison_V18.csv'\n"
        "        with path.open('w',newline='',encoding='utf-8') as f:\n"
        "            w=csv.writer(f); w.writerow(['Name','Type','Parent','Shortlist','Safe opening deg','Direction','Scan coordinate','Safe endpoint deg','Safe min clearance mm','Safe clearance pair','Full scan minimum clearance mm','Full scan minimum pair','Pair minimum clearances mm','Transmission deg','Fail samples','Total samples','Settings','Geometry signature','Closed joints mm','First loop classification','s mm','p mm','q mm','l mm','p/s','q/s','l/s'])\n"
        "            for d in self.designs:\n"
        "                r=d['metrics'];b=r['best'];w.writerow([d['name'],d['mode'],d.get('parent'),d.get('shortlist'),b['safe'],b['direction'],r['settings'].get('drive_coordinate','AB'),b['safe_input'],b['clear'],b.get('clear_pair'),r.get('global_clear'),r.get('global_clear_pair'),json.dumps(r.get('pair_minima',{}),sort_keys=True),b['quality'],r['hits'],r['total'],json.dumps(r['settings']),d['signature'],json.dumps(d['points']),*self.export_link_info(d)])\n"
        "        self.status.set('Exported '+str(path.resolve()))\n"
        "\n"
        "\n"
        "# V10: named geometry presets, candidate snapshots, and recording.\n"
        "import os, sys, time, subprocess, shutil\n"
        "from datetime import datetime\n"
        "from tkinter import filedialog\n"
        "\n"
        "def validate_candidate_snapshot(viewer,m,d,p):\n"
        "    \"\"\"Check closed placement with the candidate's complete settings and geometry.\"\"\"\n"
        "    from types import SimpleNamespace\n"
        "    saved=d.get('metrics',{}).get('settings',{})\n"
        "    cfg=upgrade32(saved.get('v19'),base=viewer.c19)\n"
        "    cfg=upgrade32(p.get('v19_requirements'),base=cfg)\n"
        "    settings=dict(mode19=m.mode,v19=hinge_side_config(cfg,m),\n"
        "                  planes=normalized_planes(m.mode,saved.get('planes')),\n"
        "                  boundary=p.get('boundary') if p.get('restrict') else None,\n"
        "                  exclusion=p.get('exclusion') if p.get('restrict_exclusion') else None)\n"
        "    source=SimpleNamespace(curves={k:v for k,v in viewer.all_curves.items() if k not in p.get('deleted',[])},\n"
        "                           assignment=p['assignments'],collision_cache=None)\n"
        "    App.validate_region(viewer,m.p,settings)\n"
        "    check19(m.p,m.mode,settings,App.collision_geometry(source))\n"
        "\n"
        "\n"
        "class ViewerV18(App):\n"
        "    def __init__(self, root, folder=None):\n"
        "        self._ready=False\n"
        "        self._restoring=False\n"
        "        self._recording=False\n"
        "        self._timer=None\n"
        "        self._frames=[]\n"
        "        self._samples=[]\n"
        "        super().__init__(root,folder)\n"
        "        self.folder=self.folder.resolve()\n"
        "        self.statefile=self.statefile.resolve()\n"
        "        self.designfile=self.designfile.resolve()\n"
        "        self.presets_file=self.folder/'TAB_Hinge_Geometry_Presets_V32.json'\n"
        "        self.boundary_presets_file=self.folder/'TAB_Hinge_Boundary_Presets_V32.json'\n"
        "        self.boundary_presets={}\n"
        "        if self.boundary_presets_file.exists():\n"
        "            try:\n"
        "                self.boundary_presets=json.loads(self.boundary_presets_file.read_text(encoding='utf-8')).get('presets',{})\n"
        "                if not isinstance(self.boundary_presets,dict):raise ValueError('Invalid boundary presets')\n"
        "            except (OSError,ValueError,TypeError) as e:\n"
        "                self.boundary_presets={}; messagebox.showwarning('Boundary presets',str(e),parent=root)\n"
        "        self.boundary_name=tk.StringVar()\n"
        "        self.boundary_combos=[]\n"
        "        self.build_boundary_preset_controls(self.geo)\n"
        "        self.build_boundary_preset_controls(self.mech)\n"
        "        self.record_dir=self.folder/'TAB_Hinge_Recordings'\n"
        "        self.export_file=self.folder/'TAB_Hinge_Design_Comparison_V18.csv'\n"
        "        self.presets={}\n"
        "        if self.presets_file.exists():\n"
        "            try:\n"
        "                self.presets=json.loads(self.presets_file.read_text(encoding='utf-8')).get('presets',{})\n"
        "                if not isinstance(self.presets,dict): raise ValueError('Invalid preset file')\n"
        "            except (OSError,ValueError,TypeError) as e:\n"
        "                self.presets={}\n"
        "                messagebox.showwarning('Preset file',str(e),parent=root)\n"
        "        self.preset_name=tk.StringVar()\n"
        "        self.heading(self.geo,'3. Reusable geometry presets')\n"
        "        self.note(self.geo,'Presets remember component assignments, deleted curves, visibility, boundaries and tracking points for this exact CSV and scale.')\n"
        "        f=self.row(self.geo)\n"
        "        self.preset_combo=ttk.Combobox(f,textvariable=self.preset_name,values=sorted(self.presets),width=22)\n"
        "        self.preset_combo.pack(side='left',fill='x',expand=True)\n"
        "        self.button(f,'Save preset',self.save_preset,'Name the current geometry configuration.').pack(side='left')\n"
        "        f=self.row(self.geo)\n"
        "        self.button(f,'Load preset',self.load_preset,'Restore saved component groups and deleted curves.').pack(side='left')\n"
        "        self.button(f,'Delete preset',self.delete_preset,'Remove the named preset, not any curves.').pack(side='left',padx=5)\n"
        "        outer_tab=ttk.Frame(self.tabs)\n"
        "        self.tabs.add(outer_tab,text='Files / Rec.'); outer=self.make_scroll_tab(outer_tab)\n"
        "        self.heading(outer,'Motion recording')\n"
        "        self.note(outer,'Start recording, move the input or manual sliders, then stop. Saves the plotted motion as a GIF and timestamped pose data as CSV. Limit: 120 seconds at approximately 5 frames/s. Keep this window open while recording.')\n"
        "        self.rec_status=tk.StringVar(value='Not recording')\n"
        "        self.rec_mp4=tk.BooleanVar(value=False)\n"
        "        self.check(outer,'Also export MP4 (requires ffmpeg on PATH)',self.rec_mp4,lambda:None,'Optional H.264 copy of the GIF.').pack(anchor='w')\n"
        "        f=self.row(outer)\n"
        "        self.start_btn=self.button(f,'Start recording',self.start_record,'Capture the plot and pose data while you operate the viewer.')\n"
        "        self.start_btn.pack(side='left')\n"
        "        self.stop_btn=self.button(f,'Stop and save',self.stop_record,'Save the animation and pose log to the recordings folder.')\n"
        "        self.stop_btn.pack(side='left',padx=5)\n"
        "        self.stop_btn.configure(state='disabled')\n"
        "        ttk.Label(outer,textvariable=self.rec_status,wraplength=445).pack(anchor='w')\n"
        "        self.heading(outer,'Project files and exports')\n"
        "        self.note(outer,'All paths are based on the script / CSV folder, not the VS Code working directory. A missing file has not been saved yet.')\n"
        "        f=self.row(outer)\n"
        "        self.button(f,'Save project now',self.save_state,'Save current groups, deleted curves, settings and mechanism.').pack(side='left')\n"
        "        self.button(f,'Export comparison CSV',self.export_designs,'Write the candidate comparison CSV.').pack(side='left',padx=4)\n"
        "        f=self.row(outer)\n"
        "        self.button(f,'Open project folder',lambda:self.open_folder(self.folder),'Open the exact output location in Explorer.').pack(side='left')\n"
        "        self.button(f,'Open recordings',lambda:self.open_folder(self.record_dir),'Open the recording output directory.').pack(side='left',padx=4)\n"
        "        self.button(outer,'Refresh file list',self.refresh_files,'Check which files exist now.').pack(anchor='w')\n"
        "        self.file_text=tk.Text(outer,height=14,wrap='word',font=('Consolas',9))\n"
        "        self.file_text.pack(fill='both',expand=True,pady=5)\n"
        "        self.tabs.bind('<<NotebookTabChanged>>',lambda e:self.refresh_files(),add='+')\n"
        "        # Restore UI preferences from exact-geometry project, including V9 migration.\n"
        "        for p in (self.statefile,self.folder/'TAB_Hinge_Groups_V19.json',self.folder/'TAB_Hinge_Groups_V18.json',self.folder/'TAB_Hinge_Groups_V17.json',self.folder/'TAB_Hinge_Groups_V16.json',self.folder/'TAB_Hinge_Groups_V15.json',self.folder/'TAB_Hinge_Groups_V14.json',self.folder/'TAB_Hinge_Groups_V13.json',self.folder/'TAB_Hinge_Groups_V12.json',self.folder/'TAB_Hinge_Groups_V11.json',self.folder/'TAB_Hinge_Groups_V10.json',self.folder/'TAB_Hinge_Groups_V9.json'):\n"
        "            if not p.exists(): continue\n"
        "            try:\n"
        "                st=json.loads(p.read_text(encoding='utf-8'))\n"
        "                if st.get('geometry_hash')!=self.geometry_hash or st.get('scale')!=SCALE: break\n"
        "                for g,v in st.get('visibility',{}).items():\n"
        "                    if g in self.vis:self.vis[g].set(bool(v))\n"
        "                for k,v in st.get('trace_visibility',{}).items():\n"
        "                    if k in self.trace:self.trace[k].set(bool(v))\n"
        "                saved_planes=st.get('plane_assignments',{})\n"
        "                if isinstance(saved_planes,dict):\n"
        "                    self.plane_assignments={mode:normalized_planes(mode,values) for mode,values in saved_planes.items() if mode in JOINTS and isinstance(values,dict)}\n"
        "                saved_rules=st.get('pair_clearances',{})\n"
        "                if isinstance(saved_rules,dict):self.pair_clearances={mode:normalize_clearances(mode,values) for mode,values in saved_rules.items() if mode in JOINTS and isinstance(values,dict)}\n"
        "                self.show_boundary.set(bool(st.get('show_boundary',True)))\n"
        "                self.boundary_name.set(st.get('boundary_preset_name',''))\n"
        "                opts=st.get('scan_ui',{})\n"
        "                for k in ('lo','hi','step','target','threshold','link_half_width','obstacle_half_width','joint_relief_radius','unassigned','seam','live','show_fail_samples','snap_refine'):\n"
        "                    if k in opts and (k not in ('lo','hi','step') or st.get('drive_coordinate')=='TAB'):getattr(self,k).set(opts[k])\n"
        "                self.show_labels.set(st.get('show_labels',st.get('show_link_labels',True))); self.label_button.configure(text='Hide labels' if self.show_labels.get() else 'Show labels')\n"
        "                self.preset_name.set(st.get('preset_name',''))\n"
        "            except (ValueError,OSError,TypeError) as e:\n"
        "                self.status.set('UI preference load warning: '+str(e))\n"
        "            break\n"
        "        self._ready=True\n"
        "        self.root.protocol('WM_DELETE_WINDOW',self.close_viewer)\n"
        "        self.update_traces()\n"
        "        self.update_library()\n"
        "        self.refresh_files()\n"
        "        self.refresh()\n"
        "\n"
        "    def snapshot(self):\n"
        "        return dict(geometry_hash=self.geometry_hash,scale=SCALE,\n"
        "            assignments=dict(self.assignment),deleted=sorted(self.deleted),\n"
        "            visibility={g:v.get() for g,v in self.vis.items()},\n"
        "            boundary=self.boundary,restrict=self.restrict.get(),\n"
        "            exclusion=self.exclusion,restrict_exclusion=self.restrict_exclusion.get(),\n"
        "            track_points=None if self.track is None else self.track.tolist(),\n"
        "            closed_groups=list(self.closed_groups),closed_signature=self.closed_signature)\n"
        "\n"
        "    def validate_snapshot(self,p):\n"
        "        if p.get('geometry_hash')!=self.geometry_hash or p.get('scale')!=SCALE:\n"
        "            raise ValueError('Preset/candidate uses a different CSV or scale. Nothing restored.')\n"
        "        a=p.get('assignments',{})\n"
        "        if set(a)!=set(self.all_curves) or any(v not in COLORS for v in a.values()):\n"
        "            raise ValueError('Curve IDs or groups do not match the current drawing.')\n"
        "        if not set(p.get('deleted',[]))<=set(self.all_curves):\n"
        "            raise ValueError('Unknown deleted curve IDs.')\n"
        "        for k in ('boundary','exclusion'):\n"
        "            vertices=p.get(k)\n"
        "            if vertices is not None:\n"
        "                if MultiLineString is None: raise ValueError('Install shapely to restore boundaries.')\n"
        "                poly=Polygon(vertices)\n"
        "                if not poly.is_valid or poly.area<=EPS: raise ValueError('Invalid saved '+k)\n"
        "        track=p.get('track_points')\n"
        "        if track is not None and (np.asarray(track).shape!=(2,2) or not np.isfinite(track).all()):\n"
        "            raise ValueError('Invalid saved tracking points.')\n"
        "\n"
        "    def apply_snapshot(self,p):\n"
        "        self.validate_snapshot(p)\n"
        "        self._restoring=True\n"
        "        try:\n"
        "            self.reset()\n"
        "            self.assignment=dict(p['assignments'])\n"
        "            self.deleted=set(p.get('deleted',[]))\n"
        "            self.curves={k:v for k,v in self.all_curves.items() if k not in self.deleted}\n"
        "            self.undo_stack=[]\n"
        "            self.boundary=p.get('boundary'); self.exclusion=p.get('exclusion')\n"
        "            self.restrict.set(bool(p.get('restrict') and self.boundary))\n"
        "            self.restrict_exclusion.set(bool(p.get('restrict_exclusion') and self.exclusion))\n"
        "            self.constraints_enabled=self.restrict.get(); self.exclusion_enabled=self.restrict_exclusion.get()\n"
        "            for g,v in p.get('visibility',{}).items():\n"
        "                if g in self.vis:self.vis[g].set(bool(v))\n"
        "            self.geometry_changed()\n"
        "            self.track=None if p.get('track_points') is None else np.asarray(p['track_points'],float)\n"
        "            if p.get('closed_signature')==self.signature():\n"
        "                self.closed_groups=list(p.get('closed_groups',[]))\n"
        "                self.closed_signature=self.signature()\n"
        "            self.update_traces()\n"
        "            self.update_library()\n"
        "            self.refresh()\n"
        "        finally:\n"
        "            self._restoring=False\n"
        "\n"
        "    def save_preset(self):\n"
        "        n=self.preset_name.get().strip()\n"
        "        if not n:return self.status.set('Enter a preset name first.')\n"
        "        if n in self.presets and not messagebox.askyesno('Overwrite preset','Replace '+n+'?',parent=self.root):return\n"
        "        self.presets[n]=self.snapshot()\n"
        "        self.write_json(self.presets_file,{'presets':self.presets})\n"
        "        self.preset_combo.configure(values=sorted(self.presets))\n"
        "        self.save_state()\n"
        "        self.status.set('Preset saved: '+n+' | '+str(self.presets_file))\n"
        "\n"
        "    def load_preset(self):\n"
        "        n=self.preset_name.get().strip()\n"
        "        if n not in self.presets:return self.status.set('Choose a saved preset.')\n"
        "        try:self.apply_snapshot(self.presets[n])\n"
        "        except (ValueError,TypeError,KeyError) as e:return self.status.set(str(e))\n"
        "        self.save_state()\n"
        "        self.status.set('Preset restored: '+n)\n"
        "\n"
        "    def delete_preset(self):\n"
        "        n=self.preset_name.get().strip()\n"
        "        if n in self.presets and messagebox.askyesno('Delete preset','Delete '+n+'?',parent=self.root):\n"
        "            del self.presets[n]\n"
        "            self.write_json(self.presets_file,{'presets':self.presets})\n"
        "            self.preset_name.set('')\n"
        "            self.preset_combo.configure(values=sorted(self.presets))\n"
        "            self.save_state()\n"
        "\n"
        "    def save_state(self):\n"
        "        try:\n"
        "            super().save_state()\n"
        "            p=json.loads(self.statefile.read_text(encoding='utf-8'))\n"
        "            p.update(visibility={g:v.get() for g,v in self.vis.items()},\n"
        "                trace_visibility={g:v.get() for g,v in self.trace.items()},\n"
        "                scan_ui={k:getattr(self,k).get() for k in ('lo','hi','step','target','threshold','link_half_width','obstacle_half_width','joint_relief_radius','unassigned','seam','live','show_fail_samples','snap_refine')},\n"
        "                plane_assignments=self.plane_assignments,pair_clearances=self.pair_clearances,\n"
        "                show_boundary=self.show_boundary.get(),boundary_preset_name=self.boundary_name.get() if hasattr(self,'boundary_name') else '',\n"
        "                show_labels=self.show_labels.get(),show_link_labels=self.show_labels.get(),\n"
        "                preset_name=self.preset_name.get() if hasattr(self,'preset_name') else '')\n"
        "            self.write_json(self.statefile,p)\n"
        "            self.status.set('Project saved: '+str(self.statefile.resolve()))\n"
        "            self.refresh_files()\n"
        "        except (OSError,ValueError) as e:\n"
        "            self.status.set('SAVE FAILED: '+str(e))\n"
        "            raise\n"
        "\n"
        "    def constraint_changed(self):\n"
        "        super().constraint_changed()\n"
        "        self.autosave_geometry()\n"
        "\n"
        "    def build_boundary_preset_controls(self,parent):\n"
        "        self.heading(parent,'Named mounting boundaries')\n"
        "        self.note(parent,'Save or restore just the allowed and excluded polygons, without changing the linkage or curve assignments. Draw/clear actions also autosave the active project.')\n"
        "        bf=self.row(parent)\n"
        "        combo=ttk.Combobox(bf,textvariable=self.boundary_name,values=sorted(self.boundary_presets),width=22)\n"
        "        combo.pack(side='left',fill='x',expand=True); self.boundary_combos.append(combo)\n"
        "        self.button(bf,'Save boundaries',self.save_boundary_preset,'Save both polygons and their enable states by name.').pack(side='left')\n"
        "        bf=self.row(parent)\n"
        "        self.button(bf,'Load boundaries',self.load_boundary_preset,'Restore both saved mounting polygons.').pack(side='left')\n"
        "        self.button(bf,'Delete preset',self.delete_boundary_preset,'Remove only the named boundary preset.').pack(side='left',padx=4)\n"
        "    def update_boundary_combos(self):\n"
        "        for combo in self.boundary_combos:combo.configure(values=sorted(self.boundary_presets))\n"
        "\n"
        "    def save_boundary_preset(self):\n"
        "        name=self.boundary_name.get().strip()\n"
        "        if not name:return self.status.set('Enter a boundary preset name.')\n"
        "        if name in self.boundary_presets and not messagebox.askyesno('Overwrite boundary preset','Replace '+name+'?',parent=self.root):return\n"
        "        item=dict(geometry_hash=self.geometry_hash,scale=SCALE,boundary=self.boundary,\n"
        "                  exclusion=self.exclusion,restrict=self.restrict.get(),restrict_exclusion=self.restrict_exclusion.get(),\n"
        "                  show_boundary=self.show_boundary.get())\n"
        "        updated=dict(self.boundary_presets); updated[name]=item\n"
        "        try:self.write_json(self.boundary_presets_file,{'presets':updated})\n"
        "        except (OSError,ValueError) as e:return self.status.set('Boundary save failed: '+str(e))\n"
        "        self.boundary_presets=updated; self.update_boundary_combos()\n"
        "        self.autosave_geometry(); self.status.set('Boundary preset saved: '+name)\n"
        "\n"
        "    def load_boundary_preset(self):\n"
        "        name=self.boundary_name.get().strip(); item=self.boundary_presets.get(name)\n"
        "        if item is None:return self.status.set('Choose a saved boundary preset.')\n"
        "        try:\n"
        "            if item.get('geometry_hash')!=self.geometry_hash or item.get('scale')!=SCALE:raise ValueError('Boundary preset uses a different drawing or scale.')\n"
        "            for key in ('boundary','exclusion'):\n"
        "                if item.get(key) is not None:\n"
        "                    if MultiLineString is None:raise ValueError('Install shapely to restore boundaries.')\n"
        "                    poly=Polygon(item[key])\n"
        "                    if not poly.is_valid or poly.area<=EPS:raise ValueError('Invalid saved '+key)\n"
        "        except (ValueError,TypeError,KeyError) as e:return self.status.set(str(e))\n"
        "        self.boundary=item.get('boundary'); self.exclusion=item.get('exclusion')\n"
        "        self.boundary_pending=None; self.restrict.set(bool(item.get('restrict') and self.boundary))\n"
        "        self.restrict_exclusion.set(bool(item.get('restrict_exclusion') and self.exclusion))\n"
        "        self.show_boundary.set(bool(item.get('show_boundary',True)))\n"
        "        self.constraint_changed()\n"
        "        bad=self.region_violations(self.mechanism.p if self.mechanism else {})\n"
        "        self.status.set('Boundary preset loaded: '+name+(' | '+ '; '.join(bad) if bad else ''))\n"
        "\n"
        "    def delete_boundary_preset(self):\n"
        "        name=self.boundary_name.get().strip()\n"
        "        if name not in self.boundary_presets:return\n"
        "        if not messagebox.askyesno('Delete boundary preset','Remove '+name+'?',parent=self.root):return\n"
        "        updated=dict(self.boundary_presets); updated.pop(name)\n"
        "        try:self.write_json(self.boundary_presets_file,{'presets':updated})\n"
        "        except (OSError,ValueError) as e:return self.status.set('Boundary deletion failed: '+str(e))\n"
        "        self.boundary_presets=updated; self.boundary_name.set(''); self.update_boundary_combos();self.autosave_geometry()\n"
        "\n"
        "    def autosave_geometry(self):\n"
        "        if self._ready and not self._restoring:\n"
        "            try:self.save_state()\n"
        "            except (OSError,ValueError):pass\n"
        "\n"
        "    def assign(self):\n"
        "        sig=self.signature()\n"
        "        super().assign()\n"
        "        if sig!=self.signature():self.autosave_geometry()\n"
        "\n"
        "    def geometry_changed(self):\n"
        "        super().geometry_changed()\n"
        "        self.autosave_geometry()\n"
        "\n"
        "    def add_design(self):\n"
        "        n=len(self.designs)\n"
        "        super().add_design()\n"
        "        if len(self.designs)>n:\n"
        "            self.designs[-1]['geometry_snapshot']=self.snapshot()\n"
        "            self.save_designs()\n"
        "            self.save_state()\n"
        "            self.status.set('Candidate and geometry saved: '+str(self.designfile))\n"
        "\n"
        "    def load_design(self):\n"
        "        i=self.chosen()\n"
        "        if i is None:return self.status.set('Select a candidate row first.')\n"
        "        d=self.designs[i]; p=d.get('geometry_snapshot')\n"
        "        if p is not None:\n"
        "            try:\n"
        "                self.validate_snapshot(p)\n"
        "                m=Mechanism(d['mode'],d['points'])\n"
        "                validate_candidate_snapshot(self,m,d,p)\n"
        "                self.apply_snapshot(p)\n"
        "            except (ValueError,TypeError,KeyError) as e:return self.status.set('Candidate not loaded: '+str(e))\n"
        "            # The tree may have been rebuilt by geometry_changed.\n"
        "            self.table.selection_set(str(i))\n"
        "        elif d.get('signature')!=self.signature():\n"
        "            if not messagebox.askyesno('Legacy candidate','This older candidate has no geometry snapshot and the current geometry differs. Load only its mechanism?',parent=self.root):return\n"
        "        super().load_design()\n"
        "        # Save only after the outer loader has synchronized the motion range.\n"
        "        if self._candidate_load_ok and not hasattr(self,'sync_motion'):self.save_state()\n"
        "\n"
        "    def refresh_files(self):\n"
        "        if not hasattr(self,'file_text'):return\n"
        "        items=[('Input CSV',self.folder/'TAB_Hinge_Section.csv'),('Project / assignments',self.statefile),\n"
        "               ('Saved candidates',self.designfile),('Named presets',self.presets_file),('Boundary presets',self.boundary_presets_file),\n"
        "               ('Comparison export',self.export_file),('Motion recordings',self.record_dir)]\n"
        "        out=['PROJECT DIRECTORY\\n'+str(self.folder),'']\n"
        "        for name,path in items:\n"
        "            state='EXISTS' if path.exists() else 'NOT SAVED YET'\n"
        "            out.append(name+' ['+state+']\\n'+str(path.resolve())+'\\n')\n"
        "        if self.record_dir.exists():\n"
        "            out.append('Recent recordings:')\n"
        "            out.extend(p.name for p in sorted(self.record_dir.iterdir(),key=lambda p:p.stat().st_mtime,reverse=True)[:12])\n"
        "        self.file_text.configure(state='normal')\n"
        "        self.file_text.delete('1.0','end')\n"
        "        self.file_text.insert('1.0','\\n'.join(out))\n"
        "        self.file_text.configure(state='disabled')\n"
        "\n"
        "    def export_designs(self):\n"
        "        try:\n"
        "            super().export_designs()\n"
        "            self.refresh_files()\n"
        "        except OSError as e:self.status.set('CSV export failed: '+str(e))\n"
        "\n"
        "    def open_folder(self,p):\n"
        "        try:\n"
        "            p.mkdir(parents=True,exist_ok=True)\n"
        "            if sys.platform=='win32':os.startfile(str(p))\n"
        "            else:subprocess.Popen(['open' if sys.platform=='darwin' else 'xdg-open',str(p)])\n"
        "            self.refresh_files()\n"
        "        except OSError as e:self.status.set(str(e))\n"
        "\n"
        "    def start_record(self):\n"
        "        if self._recording:return\n"
        "        if self._frames and not messagebox.askyesno('Unsaved recording','Discard unsaved frames and start again?',parent=self.root):return\n"
        "        try:\n"
        "            from PIL import Image\n"
        "        except ImportError:return self.rec_status.set('Install Pillow: python -m pip install pillow')\n"
        "        self._recording=True\n"
        "        self._frames=[];self._samples=[]\n"
        "        self._start_time=time.monotonic()\n"
        "        self._record_snapshot=self.snapshot()\n"
        "        self._record_mechanism=None if self.mechanism is None else {'mode':self.mechanism.mode,'points':self.mechanism.serial()}\n"
        "        self.start_btn.configure(state='disabled');self.stop_btn.configure(state='normal')\n"
        "        self.capture_frame()\n"
        "\n"
        "    def capture_frame(self):\n"
        "        self._timer=None\n"
        "        if not self._recording:return\n"
        "        try:\n"
        "            from PIL import Image\n"
        "            self.canvas.draw()\n"
        "            img=Image.fromarray(np.asarray(self.canvas.buffer_rgba()).copy()).convert('RGB')\n"
        "            img.thumbnail((900,700))\n"
        "            # Keep a fixed frame size even if the window is resized during recording.\n"
        "            if self._frames:\n"
        "                img=img.resize(self._frames[0].size)\n"
        "            self._frames.append(img.quantize(colors=96))\n"
        "            elapsed=time.monotonic()-self._start_time\n"
        "            pose=self.current()\n"
        "            solved=self.mechanism.solve_tab(self.angle.get()) if self.drive.get()=='Mechanism' and self.mechanism else None\n"
        "            row=[round(elapsed,3),self.drive.get(),self.angle.get(),'' if solved is None else solved[0],*[v.get() for v in self.manual],pose is not None]\n"
        "            if pose is None:row.extend(['','',''])\n"
        "            else:row.extend([float(pose[1][0]),float(pose[1][1]),float(pose[2])])\n"
        "            self._samples.append(row)\n"
        "            self.rec_status.set(f'Recording: {elapsed:.1f} s | {len(self._frames)} frames')\n"
        "            if elapsed>=120 or len(self._frames)>=600:self.stop_record();return\n"
        "            self._timer=self.root.after(200,self.capture_frame)\n"
        "        except Exception as e:\n"
        "            self._recording=False\n"
        "            self.start_btn.configure(state='normal');self.stop_btn.configure(state='normal' if self._frames else 'disabled')\n"
        "            self.rec_status.set('Recording error: '+str(e)+' | Stop and save to recover captured frames.')\n"
        "\n"
        "    def stop_record(self):\n"
        "        if not self._recording and not self._frames:return\n"
        "        self._recording=False\n"
        "        if self._timer is not None:\n"
        "            self.root.after_cancel(self._timer);self._timer=None\n"
        "        self.start_btn.configure(state='normal');self.stop_btn.configure(state='disabled')\n"
        "        if not self._frames:return\n"
        "        try:\n"
        "            self.record_dir.mkdir(parents=True,exist_ok=True)\n"
        "            stem=self.record_dir/('Motion_'+datetime.now().strftime('%Y%m%d_%H%M%S_%f'))\n"
        "            gif=stem.with_suffix('.gif'); csvpath=stem.with_suffix('.csv')\n"
        "            durations=[max(10,round((b[0]-a[0])*1000/10)*10) for a,b in zip(self._samples,self._samples[1:])]+[200]\n"
        "            self._frames[0].save(gif,save_all=True,append_images=self._frames[1:],duration=durations,loop=0,optimize=False)\n"
        "            with csvpath.open('w',newline='',encoding='utf-8') as f:\n"
        "                w=csv.writer(f);w.writerow(['Elapsed_s','Drive_mode','Requested_TAB_deg','Internal_AB_deg','Manual_dx_mm','Manual_dy_mm','Manual_rotation_deg','Valid_pose','TAB_transform_tx_mm','TAB_transform_ty_mm','TAB_rotation_deg']);w.writerows(self._samples)\n"
        "            self.write_json(stem.with_suffix('.json'),{'geometry':self._record_snapshot,'mechanism':self._record_mechanism,'units':'mm, degrees, seconds'})\n"
        "            msg='Saved GIF, CSV and JSON: '+str(stem)\n"
        "            if self.rec_mp4.get():\n"
        "                if shutil.which('ffmpeg'):\n"
        "                    try:\n"
        "                        subprocess.run(['ffmpeg','-y','-v','error','-i',str(gif),'-vf','pad=ceil(iw/2)*2:ceil(ih/2)*2','-pix_fmt','yuv420p','-movflags','+faststart',str(stem.with_suffix('.mp4'))],check=True,timeout=90,stdout=subprocess.DEVNULL,stderr=subprocess.PIPE)\n"
        "                        msg+=' | MP4 saved'\n"
        "                    except (subprocess.SubprocessError,OSError) as e:msg+=' | MP4 failed: '+str(e)\n"
        "                else:msg+=' | MP4 skipped: ffmpeg unavailable'\n"
        "            self.rec_status.set(msg)\n"
        "            self.status.set(msg)\n"
        "            self._frames=[];self._samples=[]\n"
        "            self.refresh_files()\n"
        "        except (OSError,ValueError) as e:\n"
        "            self.stop_btn.configure(state='normal')\n"
        "            self.rec_status.set('Save failed; frames retained. Retry Stop and save: '+str(e))\n"
        "\n"
        "    def close_viewer(self):\n"
        "        if self._recording:self.stop_record()\n"
        "        if self._frames and not messagebox.askyesno('Unsaved recording','Close and discard unsaved recording frames?',parent=self.root):return\n"
        "        try:self.save_state()\n"
        "        except (OSError,ValueError):\n"
        "            if not messagebox.askyesno('Save failed','Close without saving?',parent=self.root):return\n"
        "        self.root.destroy()\n"
        "\n"
        "\n"
        "# V19: planar synthesis extensions. Internal drawing coordinates remain stable for V18 migration.\n"
        "import copy, threading, queue\n"
        "from matplotlib.ticker import FuncFormatter, MultipleLocator\n"
        "from matplotlib.patches import Polygon as PlotPolygon\n"
        "from shapely.geometry import box as geom_box\n"
        "\n"
        "CV3 = {'inner':[229.603,487.845], 'outer':[393.327,478.308]}\n"
        "DEFAULT19 = dict(offset=[0.,BAB_GROUND_CLEARANCE], signs=[1,1], station=0., calibrated=False,\n"
        "    inner=CV3['inner'],outer=CV3['outer'], fraction=.5, side=1, access_hard=False,\n"
        "    service=None, access_model='hinge-edge-90-v22', tab_depth=150.,bab_depth=150.,mount=False,interior=None,regions=[],\n"
        "    grace=20.,ignore_cage_links=True,ignore_ground_supports=True,cage_envelope=None,spacing=0.,min_link=0.,max_link=0.,\n"
        "    direction=1,target=95.,max_angle=100.,auto_side=True,canopy_limit=None,link_linear_mass_kg_m=None,weights=[25,20,15,10,10,10,15,5], locks={},\n"
        "    budget=200, seed=42, tol=1., trials=20, ribs=[], elevation_margin=0., objective_model='v27')\n"
        "\n"
        "from matplotlib.ticker import Locator, MaxNLocator\n"
        "class VehicleLocator(Locator):\n"
        "    def __init__(self, config, i):self.config=config;self.i=i\n"
        "    def __call__(self):\n"
        "        a,b=self.axis.get_view_interval();c=self.config();o=c['offset'][self.i];sgn=c['signs'][self.i]\n"
        "        lo,hi=sorted((a*sgn+o,b*sgn+o));ticks=MaxNLocator(nbins=9).tick_values(lo,hi)\n"
        "        return self.raise_if_exceeds(np.sort((ticks-o)*sgn))\n"
        "\n"
        "def vehicle(p,c): return np.asarray(p)*np.asarray(c['signs'])+np.asarray(c['offset'])\n"
        "def drawing(p,c): return (np.asarray(p)-np.asarray(c['offset']))*np.asarray(c['signs'])\n"
        "\n"
        "def initial_opening_metrics(m,c,geo=None,delta_deg=.5):\n"
        "    \"\"\"Measure vertical TAB-centroid movement for both initial TAB-angle signs.\n"
        "\n"
        "    Positive vehicle Z is upward. The returned sign is the TAB-angle direction\n"
        "    that produces the larger positive initial vertical displacement.\n"
        "    \"\"\"\n"
        "    closed=m.solve_tab(0.)\n"
        "    if closed is None:return dict(initial_opening_sign=None,initial_opening_dz=None,initial_opening_upward=False,initial_opening_deltas={})\n"
        "    tab=(geo or {}).get('TAB') if isinstance(geo,dict) else None\n"
        "    if tab is not None and not tab.is_empty:\n"
        "        centroid=np.asarray([tab.centroid.x,tab.centroid.y],float)\n"
        "    else:\n"
        "        a,b=carrier_edge(m.mode);centroid=(m.p[a]+m.p[b])/2.\n"
        "    R0,T0=closed[1][0],closed[1][1]\n"
        "    z0=float(vehicle(R0@centroid+T0,c)[1])\n"
        "    deltas={}\n"
        "    for sign in (-1,1):\n"
        "        opened=m.solve_tab(sign*float(delta_deg))\n"
        "        if opened is None:continue\n"
        "        R,T=opened[1][0],opened[1][1]\n"
        "        deltas[sign]=float(vehicle(R@centroid+T,c)[1]-z0)\n"
        "    upward=[(dz,sign) for sign,dz in deltas.items() if dz>1e-6]\n"
        "    if upward:\n"
        "        dz,sign=max(upward)\n"
        "        return dict(initial_opening_sign=int(sign),initial_opening_dz=float(dz),initial_opening_upward=True,initial_opening_deltas={str(k):float(v) for k,v in deltas.items()})\n"
        "    return dict(initial_opening_sign=None,initial_opening_dz=max(deltas.values()) if deltas else None,initial_opening_upward=False,initial_opening_deltas={str(k):float(v) for k,v in deltas.items()})\n"
        "\n"
        "def hinge_side_config(c,m):\n"
        "    out=copy.deepcopy(c)\n"
        "    if not out.get('auto_side',True) or m is None:return out\n"
        "    vals=[vehicle(m.p[k],out)[0] for k in ground_joint_keys(m.mode)]\n"
        "    y=float(np.mean(vals))\n"
        "    if abs(y)<1e-7:return out\n"
        "    side=1 if y>0 else -1\n"
        "    if side!=out['side']:\n"
        "        for key in ('inner','outer'):\n"
        "            if out.get(key) is not None:out[key][0]*=-1\n"
        "        if out.get('service'):\n"
        "            a,b,z0,z1=out['service'];out['service']=[-b,-a,z0,z1]\n"
        "        out['side']=side\n"
        "    return out\n"
        "\n"
        "def canopy_deck(geo,c):\n"
        "    \"\"\"Vehicle Z of the flat TAB shoulder, or explicit calibrated vehicle Z.\n"
        "    Infer only from long, nearly horizontal segments on opposite sides of Y=0.\n"
        "    Never infer from the top of a canopy or a short fillet.\n"
        "    \"\"\"\n"
        "    if c.get('canopy_limit') is not None:return float(c['canopy_limit'])\n"
        "    if 'TAB' not in geo:return None\n"
        "    def lines(g):\n"
        "        if g.geom_type=='Polygon':yield from lines(g.boundary)\n"
        "        elif g.geom_type in ('LineString','LinearRing'):yield np.asarray(g.coords)\n"
        "        elif hasattr(g,'geoms'):\n"
        "            for q in g.geoms:yield from lines(q)\n"
        "    segments=[]\n"
        "    for pts in lines(geo['TAB']):\n"
        "        vv=vehicle(pts,c)\n"
        "        for a,b in zip(vv[:-1],vv[1:]):\n"
        "            dy=abs(b[0]-a[0]); dz=abs(b[1]-a[1]); mid=(a+b)/2\n"
        "            if dy>=50 and dz<=max(.5,.005*dy):segments.append((dy,float(mid[0]),float(mid[1])))\n"
        "    pairs=[(min(a[0],b[0]),(a[2]+b[2])/2) for a in segments for b in segments if a[1]<0<b[1] and abs(a[2]-b[2])<=5]\n"
        "    return float(max(pairs)[1]) if pairs else None\n"
        "\n"
        "def below_deck(shape,geo,c):\n"
        "    z=canopy_deck(geo,c)\n"
        "    if z is None:return shape\n"
        "    x0,y0,x1,y1=shape.bounds; cap=float(drawing([0,z],c)[1]); pad=max(x1-x0,y1-y0,1)+1\n"
        "    if c['signs'][1]>0:return shape.intersection(geom_box(x0-pad,min(y0,cap)-pad,x1+pad,cap))\n"
        "    return shape.intersection(geom_box(x0-pad,cap,x1+pad,max(y1,cap)+pad))\n"
        "\n"
        "def role_regions(geo,s):\n"
        "    c=s.get('v19',{}); interior=Polygon(c['interior']) if c.get('interior') else None\n"
        "    if not c.get('mount'): return {}\n"
        "    if interior is None or not interior.is_valid or interior.area<=EPS: raise ValueError('Draw or generate a valid interior before enforcing TAB attachment region.')\n"
        "    if 'TAB' not in geo:raise ValueError('Assign TAB curves before generating the TAB attachment region.')\n"
        "    shape=geo['TAB'].boundary if geo['TAB'].geom_type in ('Polygon','MultiPolygon') else geo['TAB']\n"
        "    z=canopy_deck(geo,c)\n"
        "    if z is None:\n"
        "        band=shape.buffer(c['tab_depth']).intersection(interior)\n"
        "    else:\n"
        "        # A flat mounting deck replaces the canopy rise, not the physical TAB collision geometry.\n"
        "        x0,_,x1,_=shape.bounds; cap=float(drawing([0,z],c)[1]); depth=float(c['tab_depth'])\n"
        "        y0,y1=sorted((cap,cap-depth*c['signs'][1]))\n"
        "        band=interior.intersection(geom_box(x0,y0,x1,y1))\n"
        "    if band.is_empty:raise ValueError('TAB attachment region is empty. Check the canopy deck height and attachment depth.')\n"
        "    return {'TAB':band}\n"
        "\n"
        "def cage_shape(geo,c):\n"
        "    if c.get('cage_envelope'): return Polygon(c['cage_envelope'])\n"
        "    a=geo.get('Roll cage')\n"
        "    if a is None:return None\n"
        "    # Conservative hull, explicitly identified in the UI.\n"
        "    h=a.convex_hull\n"
        "    return h if h.geom_type=='Polygon' and h.area>EPS else None\n"
        "\n"
        "def joint_planes(mode,k,s):\n"
        "    names=set()\n"
        "    for n,edges in physical_link_segments(mode).items():\n"
        "        if any(k in e for e in edges): names.update(plane_names(s.get('planes',{}).get('Link '+n,'ALL')).split(', '))\n"
        "    return names or {'ALL'}\n"
        "\n"
        "def check19(points,mode,s,geo,partial=False):\n"
        "    c=s.get('v19',{}); bands=role_regions(geo,s); ground=ground_joint_keys(mode); carrier=set(carrier_edge(mode)); deck=canopy_deck(geo,c) if 'TAB' in geo else None\n"
        "    for k,v in points.items():\n"
        "        role='BAB' if k in ground else 'TAB' if k in carrier else 'Internal'\n"
        "        p=Point(v)\n"
        "        if deck is not None and vehicle(v,c)[1]>deck+1e-6:raise ValueError(f'{k}: above canopy mounting deck (Z={deck:.2f} mm)')\n"
        "        if role in bands and not bands[role].covers(p):raise ValueError(f'{k}: outside {role} mounting region')\n"
        "        if bands and not Polygon(c['interior']).buffer(1e-7).covers(p):raise ValueError(f'{k}: outside interior design space')\n"
        "        for reg in c.get('regions',[]):\n"
        "            if reg.get('when','Closed')!='Closed' or reg['role'] not in ('All joints',role):continue\n"
        "            planes=joint_planes(mode,k,s)\n"
        "            if reg['plane']!='ALL' and 'ALL' not in planes and reg['plane'] not in planes:continue\n"
        "            inside=Polygon(reg['points']).covers(p)\n"
        "            if inside==reg['exclude']:raise ValueError(f'{k}: violates region {reg[\"name\"]}')\n"
        "    # The closed-position physical links must also stay inside the outer envelope.\n"
        "    # During opening they can move outside; normal collision rules still apply.\n"
        "    if bands:\n"
        "        outer=below_deck(Polygon(c['interior']),geo,c).buffer(1e-7)\n"
        "        for name,edges in physical_link_segments(mode).items():\n"
        "            for a,b in edges:\n"
        "                if a in points and b in points and not outer.covers(LineString([points[a],points[b]])):\n"
        "                    raise ValueError(f'{name}: closed link segment {a}{b} leaves interior')\n"
        "    for i,(k,p) in enumerate(points.items()):\n"
        "        for l,q in list(points.items())[i+1:]:\n"
        "            if np.linalg.norm(np.asarray(p)-q)<c.get('spacing',0.):raise ValueError(f'{k}/{l}: minimum joint spacing')\n"
        "    for a,b in topology_edges(mode):\n"
        "        if a not in points or b not in points:continue\n"
        "        if a in ground and b in ground:continue\n"
        "        d=np.linalg.norm(np.asarray(points[a])-points[b])\n"
        "        if d<c.get('min_link',0.) or (c.get('max_link',0.) and d>c['max_link']):raise ValueError(f'{a}{b}: link length limit')\n"
        "\n"
        "def hinge_edge_point(tab,c):\n"
        "    \"\"\"Select the closed TAB's outboard seam endpoint on the active hinge side.\"\"\"\n"
        "    def coords(g):\n"
        "        if g.geom_type=='Polygon':return list(g.exterior.coords)\n"
        "        if hasattr(g,'geoms'):return [p for h in g.geoms for p in coords(h)]\n"
        "        return list(g.coords)\n"
        "    pts=np.asarray(coords(tab),float)\n"
        "    vv=vehicle(pts,c); outward=c['side']*vv[:,0]\n"
        "    candidates=np.flatnonzero(outward>=outward.max()-1e-6)\n"
        "    return pts[candidates[np.argmin(vv[candidates,1])]]\n"
        "\n"
        "def edge_access(closed_tab,pose,c):\n"
        "    if c.get('inner') is None or c.get('outer') is None:return None\n"
        "    a=np.asarray(c['inner']);b=np.asarray(c['outer']);mid=a+(b-a)*c['fraction']\n"
        "    R,T,*_=pose;edge=vehicle(R@hinge_edge_point(closed_tab,c)+T,c)\n"
        "    margin=float(c['side']*(mid[0]-edge[0]))\n"
        "    return dict(access=margin,access_shortfall=max(0.,-margin),edge_y=float(edge[0]),edge_z=float(edge[1]),edge_dz=float(edge[1]-mid[1]))\n"
        "\n"
        "def access_metrics(tab,bab,c):\n"
        "    # Local service gap remains a separate geometric measurement.\n"
        "    if not c.get('calibrated') or c.get('inner') is None or c.get('outer') is None:return None,None\n"
        "    a=np.asarray(c['inner']);b=np.asarray(c['outer'])\n"
        "    win=c.get('service') or [min(a[0],b[0])-150,max(a[0],b[0])+150,min(a[1],b[1])-100,max(a[1],b[1])+100]\n"
        "    p=drawing([win[0],win[2]],c);q=drawing([win[1],win[3]],c)\n"
        "    area=geom_box(min(p[0],q[0]),min(p[1],q[1]),max(p[0],q[0]),max(p[1],q[1]))\n"
        "    t=tab.intersection(area);b=bab.intersection(area) if bab is not None else None\n"
        "    gap=float(t.distance(b)) if not t.is_empty and b is not None and not b.is_empty else None\n"
        "    return None,gap\n"
        "\n"
        "def upgrade27(c):\n"
        "    \"\"\"V27 settings upgrader retained for V31 migration compatibility.\"\"\"\n"
        "    w=list(c.get('weights',DEFAULT19['weights']))[:8]\n"
        "    w += [0.]*(8-len(w))\n"
        "    if c.get('objective_model')!='v27':w[7]=5.\n"
        "    c.update(weights=w,objective_model='v27')\n"
        "    c.setdefault('ribs',[]);c.setdefault('elevation_margin',0.);c.setdefault('ignore_ground_supports',True)\n"
        "    return c\n"
        "\n"
        "def upgrade32(c, base=None):\n"
        "    \"\"\"Complete legacy/partial V32 settings without losing current project orientation.\n"
        "\n"
        "    Candidate snapshots from older releases can contain a partial ``v19`` settings\n"
        "    dictionary. Merge it over the current project settings (or DEFAULT19 at\n"
        "    startup) so required fields such as ``signs`` always exist. Explicit valid\n"
        "    candidate values still take precedence; missing or malformed signs inherit\n"
        "    the current project's coordinate orientation.\n"
        "    \"\"\"\n"
        "    fallback=copy.deepcopy(DEFAULT19)\n"
        "    if isinstance(base,dict):\n"
        "        fallback.update(copy.deepcopy(base))\n"
        "    merged=copy.deepcopy(fallback)\n"
        "    if isinstance(c,dict):\n"
        "        merged.update(copy.deepcopy(c))\n"
        "    c=merged\n"
        "\n"
        "    def valid_pair(value, allowed=None):\n"
        "        if not isinstance(value,(list,tuple)) or len(value)!=2:return False\n"
        "        try:\n"
        "            vals=[float(x) for x in value]\n"
        "            return all(math.isfinite(x) for x in vals) and (allowed is None or all(x in allowed for x in vals))\n"
        "        except (TypeError,ValueError):\n"
        "            return False\n"
        "\n"
        "    if not valid_pair(c.get('signs'),(-1.,1.)):\n"
        "        saved=fallback.get('signs',DEFAULT19['signs'])\n"
        "        c['signs']=copy.deepcopy(saved if valid_pair(saved,(-1.,1.)) else DEFAULT19['signs'])\n"
        "    if not valid_pair(c.get('offset')):\n"
        "        saved=fallback.get('offset',DEFAULT19['offset'])\n"
        "        c['offset']=copy.deepcopy(saved if valid_pair(saved) else DEFAULT19['offset'])\n"
        "    for key in ('inner','outer'):\n"
        "        value=c.get(key)\n"
        "        if value is not None and not valid_pair(value):\n"
        "            c[key]=copy.deepcopy(fallback.get(key))\n"
        "\n"
        "    w=list(c.get('weights',DEFAULT19['weights']))[:8]\n"
        "    w += [0.]*(8-len(w))\n"
        "    old_default=[25,20,15,10,10,10,5,5]\n"
        "    if w==old_default:w[6]=15.\n"
        "    if c.get('objective_model') not in ('v27','v32'):w[7]=5.\n"
        "    c.update(weights=w,objective_model='v32')\n"
        "    c.setdefault('ribs',[]);c.setdefault('elevation_margin',0.);c.setdefault('ignore_ground_supports',True)\n"
        "    c.setdefault('link_linear_mass_kg_m',None)\n"
        "    return c\n"
        "\n"
        "def elevation_metrics(tab,bab,c):\n"
        "    \"\"\"Lowest actual TAB point versus highest BAB point on active side, vehicle mm.\n"
        "    Relative heights do not require an absolute origin calibration.\n"
        "    \"\"\"\n"
        "    if tab is None or bab is None or tab.is_empty or bab.is_empty:return {}\n"
        "    x0,y0,x1,y1=bab.bounds\n"
        "    center=float(drawing([0,0],c)[0]);span=max(x1-x0,y1-y0,1.)+1.\n"
        "    if c['side']*c['signs'][0]>0:half=geom_box(center,y0-span,max(center,x1)+span,y1+span)\n"
        "    else:half=geom_box(min(center,x0)-span,y0-span,center,y1+span)\n"
        "    rim=bab.intersection(half)\n"
        "    if rim.is_empty:return {}\n"
        "    to_z=lambda g: sorted([float(vehicle([0,g.bounds[1]],c)[1]),float(vehicle([0,g.bounds[3]],c)[1])])\n"
        "    low=to_z(tab)[0];top=to_z(rim)[1];target=top+float(c.get('elevation_margin',0.))\n"
        "    return dict(tab_low_z=low,bab_rim_z=top,elevation_margin=low-target,elevation_shortfall=max(0.,target-low),elevation_angle=90.)\n"
        "\n"
        "def rib_shapes(c):\n"
        "    for i,rib in enumerate(c.get('ribs',[])):\n"
        "        if not rib.get('enabled',True):continue\n"
        "        pts=np.asarray(rib['points'],float)\n"
        "        if pts.ndim!=2 or pts.shape[1]!=2 or len(pts)<3 or not np.isfinite(pts).all():raise ValueError('Invalid rib vertices.')\n"
        "        poly=Polygon(pts)\n"
        "        if not poly.is_valid or poly.area<=EPS:raise ValueError('Invalid rib polygon: '+str(rib.get('name',i+1)))\n"
        "        yield f'Rib {i+1}: {rib.get(\"name\",\"Mounting bridge\")}',poly\n"
        "\n"
        "def profile_polygon(pts,base,c):\n"
        "    vv=vehicle(np.asarray(pts,float),c)\n"
        "    if len(vv)<2 or not np.isfinite(vv).all() or not math.isfinite(base):raise ValueError('Pick at least two finite profile points.')\n"
        "    dy=np.diff(vv[:,0])\n"
        "    if not (np.all(dy>1e-7) or np.all(dy<-1e-7)):raise ValueError('Profile must progress in one lateral direction. Use polygon mode for overhangs.')\n"
        "    if np.any(vv[:,1]<=base):raise ValueError('Base Z must be below every profile point.')\n"
        "    return np.vstack([np.asarray(pts,float),drawing([[vv[-1,0],base],[vv[0,0],base]],c)]).tolist()\n"
        "\n"
        "class BudgetReached(Exception): pass\n"
        "\n"
        "class Engine19:\n"
        "    \"\"\"Headless evaluator: no Tk objects, immutable geometry/settings per run.\"\"\"\n"
        "    trim_joint_zones=staticmethod(App.trim_joint_zones)\n"
        "    moving_link_geometries=App.moving_link_geometries\n"
        "    branches=App.branches\n"
        "    def __init__(self,geo):self.geo=geo;self.mechanism=None\n"
        "    def collision_geometry(self):return self.geo\n"
        "    def validate_region(self,p,s):\n"
        "        App.validate_region(self,p,s);check19(p,s['mode19'],s,self.geo)\n"
        "    def collision_pairs(self,r,theta,s,m):\n"
        "        pairs=App.collision_pairs(self,r,theta,s,m)\n"
        "        c=s.get('v19',{})\n"
        "        for k in list(pairs):\n"
        "            if 'Roll cage' in k and k!='TAB vs Roll cage' and c.get('ignore_cage_links',True):pairs.pop(k)\n"
        "        if 'TAB vs Roll cage' in pairs:\n"
        "            tab,raw=pairs['TAB vs Roll cage']; cage=cage_shape(self.geo,c)\n"
        "            if cage is not None:\n"
        "                eff=cage.buffer(-c.get('grace',20.))\n"
        "                if eff.is_empty: pairs['TAB vs Roll cage']=(tab,cage) # fail conservatively for undersized envelope\n"
        "                else:pairs['TAB vs Roll cage']=(tab,eff)\n"
        "        if m is not None:\n"
        "            if c.get('spacing',0)>0:\n"
        "                j=r[3]\n"
        "                for i,k in enumerate(j):\n"
        "                    for l in list(j)[i+1:]:pairs[f'Joint {k} vs Joint {l}']=(Point(j[k]),Point(j[l]))\n"
        "            for reg in c.get('regions',[]):\n"
        "                if reg.get('when')!='Motion' or not reg['exclude']:continue\n"
        "                shape=Polygon(reg['points']); planes=s.get('planes',{}); rp=reg['plane']\n"
        "                for name,(keys,g) in self.moving_link_geometries(r,m,s).items():\n"
        "                    if reg['role'] in ('Links','All moving') and (rp=='ALL' or share_plane({**planes,'region':rp},name,'region')):pairs[f'{name} vs Region {reg[\"name\"]}']=(g,shape)\n"
        "                if reg['role'] in ('TAB body','All moving') and (rp=='ALL' or share_plane({**planes,'region':rp},'TAB','region')):\n"
        "                    pairs[f'TAB vs Region {reg[\"name\"]}']=(self.tab_shape(r),shape)\n"
        "        pairs.update(self.rib_pairs(r,s))\n"
        "        return pairs\n"
        "    def rib_pairs(self,r,s):\n"
        "        ribs=list(rib_shapes(s.get('v19',{})))\n"
        "        if not ribs:return {}\n"
        "        tab=self.tab_shape(r);ow=float(s.get('obstacle_half_width',0.))\n"
        "        if ow>0:tab=tab.buffer(ow,resolution=16)\n"
        "        return {f'TAB vs {name}':(tab,shape) for name,shape in ribs}\n"
        "    def tab_shape(self,r):\n"
        "        R,T,*_=r;return affine_transform(self.geo['TAB'],[R[0,0],R[0,1],R[1,0],R[1,1],T[0],T[1]])\n"
        "    collision_measure=App.collision_measure\n"
        "    def evaluate(self,m,s):\n"
        "        s=dict(s,mode19=m.mode);c=hinge_side_config(s.get('v19',DEFAULT19),m)\n"
        "        opening=initial_opening_metrics(m,c,self.geo)\n"
        "        if s.get('auto_upward_direction') and opening['initial_opening_upward']:\n"
        "            sign=opening['initial_opening_sign'];target=float(s.get('target',c.get('target',95.)))\n"
        "            s['lo'],s['hi']=min(0.,sign*target),max(0.,sign*target);c['direction']=sign\n"
        "        s['v19']=c;r=App.evaluate(self,m,s)\n"
        "        selected_sign=1 if s.get('hi',0)>0 else -1 if s.get('lo',0)<0 else c.get('direction',1)\n"
        "        r['direction_failed']=not opening['initial_opening_upward'] or (not s.get('auto_upward_direction') and selected_sign!=opening['initial_opening_sign'])\n"
        "        b=r['best']; end=m.solve_tab(b['safe_input']); tab=self.tab_shape(end[1]) if end else self.geo['TAB']\n"
        "        _,gap=access_metrics(tab,self.geo.get('BAB'),c)\n"
        "        # Compare all candidates at the same 90-degree service pose, not an arbitrary safe endpoint.\n"
        "        service_angle=90.; direction=1 if s['hi']>0 else -1\n"
        "        service_pose=m.solve_tab(direction*service_angle) if b['safe']+1e-7>=service_angle else None\n"
        "        access=edge_access(self.geo['TAB'],service_pose[1],c) if service_pose and c.get('calibrated') else None\n"
        "        margin=access['access'] if access else None\n"
        "        samples=self.branches(m,s); poses=[(a,p) for branch in samples for a,p in branch]; shapes=[self.tab_shape(p) for a,p in poses]\n"
        "        hull=unary_union(shapes).convex_hull if shapes else tab.convex_hull\n"
        "        swept=float(hull.area); original=self.geo.get('BAB'); outer=unary_union([hull,original]).bounds if original is not None else hull.bounds\n"
        "        cage=cage_shape(self.geo,c); intrusion=0.\n"
        "        if cage is not None:\n"
        "            # Approximate maximum depth via bisection of nested inward envelopes.\n"
        "            union=unary_union(shapes); lo=0.;hi=max(cage.bounds[2]-cage.bounds[0],cage.bounds[3]-cage.bounds[1]);\n"
        "            if union.intersects(cage):\n"
        "                for _ in range(12):\n"
        "                    mid=(lo+hi)/2;shrunk=cage.buffer(-mid)\n"
        "                    if not shrunk.is_empty and union.intersects(shrunk):lo=mid\n"
        "                    else:hi=mid\n"
        "                intrusion=lo\n"
        "        seam={}; sign=1 if s['hi']>0 else -1\n"
        "        for angle in (1,5,10):\n"
        "            pose=m.solve_tab(sign*angle)\n"
        "            if pose and original is not None:seam[str(angle)]=float(self.tab_shape(pose[1]).distance(original))\n"
        "        ds=[float(np.linalg.norm(m.p[a]-m.p[b])) for a,b in topology_edges(m.mode) if not (a in ground_joint_keys(m.mode) and b in ground_joint_keys(m.mode))]\n"
        "        spacing=min(float(np.linalg.norm(m.p[a]-m.p[b])) for i,a in enumerate(m.p) for b in list(m.p)[i+1:])\n"
        "        r['v19_metrics']=dict(access=margin,gap=gap,sweep=swept,width=float(outer[2]-outer[0]),height=float(outer[3]-outer[1]),intrusion=float(intrusion),spacing=spacing,min_link=min(ds),max_link=max(ds),length=sum(ds),seam=seam)\n"
        "        r['v19_metrics'].update(opening)\n"
        "        linear_mass=c.get('link_linear_mass_kg_m')\n"
        "        r['v19_metrics']['estimated_link_mass_kg']=None if linear_mass is None else float(r['v19_metrics']['length'])/1000.*float(linear_mass)\n"
        "        r['v19_metrics'].update(access or dict(access_shortfall=None,edge_y=None,edge_z=None,edge_dz=None));r['v19_metrics']['access_angle']=90.\n"
        "        if c.get('access_hard') and (margin is None or margin<0):r['full_range_feasible']=False;r['access_failed']=True\n"
        "        if b['safe']+1e-7<c.get('target',s['target']):r['target_failed']=True;r['full_range_feasible']=False\n"
        "        r['v19_metrics'].update(elevation_metrics(self.tab_shape(service_pose[1]),original,c) if service_pose else {})\n"
        "        for key in ('tab_low_z','bab_rim_z','elevation_margin','elevation_shortfall'):r['v19_metrics'].setdefault(key,None)\n"
        "        rib_clear=[d for k,d in r['pair_minima'].items() if k.startswith('TAB vs Rib ')]\n"
        "        r['v19_metrics']['rib_clearance']=min(rib_clear,default=None)\n"
        "        r['full_range_feasible']=full_range_feasible(r)\n"
        "        r['score19']=score19(r,c)\n"
        "        return r\n"
        "\n"
        "def score19(r,c):\n"
        "    v=r['v19_metrics']; b=r['best']; sat=lambda x,scale:float(np.clip(x/scale,0,1));\n"
        "    a=v['access']; gap=v['gap']; clear=r.get('clearance_margin'); q=b['quality']; seam=v['seam'];\n"
        "    vals=[0 if a is None else 1/(1+max(0.,-a)/150.),0 if gap is None else sat(gap,200),sat((clear or 0),30),sat(q or 0,90),sat(min(seam.values(),default=0),20),1/(1+v['sweep']/200000),1/(1+v['length']/500),0 if v.get('elevation_shortfall') is None else 1/(1+v['elevation_shortfall']/150.)]\n"
        "    weights=np.asarray(upgrade32(copy.deepcopy(c))['weights'],float)\n"
        "    return float(100*np.dot(weights,vals)/max(1,weights.sum()))\n"
        "\n"
        "# Preserve the legacy evaluator's public feasibility helper, adding explicit V19 failures.\n"
        "_legacy_feasible=full_range_feasible\n"
        "def full_range_feasible(r):return _legacy_feasible(r) and not r.get('access_failed',False) and not r.get('target_failed',False) and not r.get('direction_failed',False)\n"
        "\n"
        "class ViewerV19(ViewerV18):\n"
        "    def __init__(self,root,folder=None):\n"
        "        self.c19=copy.deepcopy(DEFAULT19); self._v19ready=False; self._measure=None;self.measurements=[];self._region_draw=None;self._playing=False;self._playjob=None;self._opt=None;self._results=[]\n"
        "        base=Path(folder or Path(__file__).resolve().parent); self.config19=base/'TAB_Hinge_V32_Settings.json'\n"
        "        config_source=self.config19\n"
        "        if config_source.exists():\n"
        "            try:self.c19.update(upgrade32(json.loads(config_source.read_text()),base=self.c19))\n"
        "            except (ValueError,OSError):pass\n"
        "        super().__init__(root,folder)\n"
        "        self.root.title('Blue Sky Solar | TAB hinge synthesis V32.3');self.statefile=self.folder/'TAB_Hinge_Groups_V32.json';self.designfile=self.folder/'TAB_Hinge_Designs_V32.json';self.export_file=self.folder/'TAB_Hinge_Design_Comparison_V32.csv'\n"
        "        # V18 load paths remain supported; V19 files are preferred by patched base loader.\n"
        "        self.ax.set_xlabel('Vehicle Y [mm]');self.ax.set_ylabel('Vehicle Z [mm]'); self.ax.xaxis.set_major_formatter(FuncFormatter(lambda x,pos:f'{vehicle([x,0],self.c19)[0]:g}'));self.ax.yaxis.set_major_formatter(FuncFormatter(lambda y,pos:f'{vehicle([0,y],self.c19)[1]:g}'))\n"
        "        self._v19ready=True;self.region_art=[];self.measure_art=[];self.access_art=[];self.show19=tk.BooleanVar(value=True);self.play_speed=tk.StringVar(value='30');self.play_loop=tk.BooleanVar(value=False);self.play_safe=tk.BooleanVar(value=True)\n"
        "        f=self.row(self.global_plot_panel)\n"
        "        self.play_button=self.button(f,'Play',self.toggle_play,'Play active mechanism; pause with Space.');self.play_button.pack(side='left')\n"
        "        for label,cmd in [('Stop',self.stop_play),('−1°',lambda:self.step_pose(-1)),('+1°',lambda:self.step_pose(1)),('Open',self.open_pose),('Measure',self.start_measure),('Clear measures',self.clear_measure),('Undo measure',self.undo_measure),('Fit',self.fit)]:self.button(f,label,cmd,label).pack(side='left',padx=1)\n"
        "        self.wrap_control_row(f);f=self.row(self.global_plot_panel);ttk.Label(f,text='Speed °/s').pack(side='left');ttk.Entry(f,textvariable=self.play_speed,width=5).pack(side='left');self.check(f,'Loop',self.play_loop,lambda:None,'Open and close repeatedly').pack(side='left');self.check(f,'Safe only',self.play_safe,lambda:None,'Use last validated safe range').pack(side='left');self.check(f,'V19 overlays',self.show19,self.refresh,'Show service and mounting regions').pack(side='left');self.wrap_control_row(f)\n"
        "        outer=ttk.Frame(self.tabs);self.tabs.add(outer,text='Requirements');self.req=self.make_scroll_tab(outer);self.build19()\n"
        "        outer=ttk.Frame(self.tabs);self.tabs.add(outer,text='Optimizer');self.opt_tab=self.make_scroll_tab(outer);self.build_optimizer()\n"
        "        self.button(self.library,'Expanded comparison / export',self.comparison,'Open full-width candidate comparison').pack(fill='x',pady=4)\n"
        "        self.button(self.analysis,'Current results / tolerance study',self.results_window,'Inspect active mechanism metrics').pack(fill='x',pady=4)\n"
        "        for key,fn in [('space',self.toggle_play),('Home',self.reset),('End',self.open_pose),('m',self.start_measure),('f',self.fit),('l',self.toggle_labels),('Left',lambda:self.step_pose(-1)),('Right',lambda:self.step_pose(1))]:\n"
        "            root.bind('<'+key+'>',lambda e,fn=fn:None if isinstance(e.widget,(tk.Entry,ttk.Entry,tk.Text,ttk.Combobox,ttk.Scale)) else fn(),add='+')\n"
        "        self.apply_axes();self.update_joint_table();self.refresh();self.update_library();self.refresh_files()\n"
        "        if not self.statefile.exists() and not (self.folder/'TAB_Hinge_Groups_V18.json').exists():\n"
        "            self.set_drive_limits(min(0,self.c19['direction']*self.c19['max_angle']),max(0,self.c19['direction']*self.c19['max_angle']))\n"
        "    def save_state(self):\n"
        "        super().save_state()\n"
        "        if self._v19ready:self.write_json(self.config19,self.c19)\n"
        "    def apply_axes(self):\n"
        "        for axis,sign in [(self.ax.xaxis,self.c19['signs'][0]),(self.ax.yaxis,self.c19['signs'][1])]:\n"
        "            if axis.get_inverted()!=(sign<0):axis.set_inverted(sign<0)\n"
        "        from matplotlib.ticker import FixedLocator, MaxNLocator\n"
        "        from matplotlib.lines import Line2D\n"
        "        for a,idx,limits in [(self.ax.xaxis,0,self.ax.get_xlim()),(self.ax.yaxis,1,self.ax.get_ylim())]:\n"
        "            if not isinstance(a.get_major_locator(),VehicleLocator):a.set_major_locator(VehicleLocator(lambda i=idx:self.c19,i=idx))\n"
        "        datum=drawing([0,0],self.c19)\n"
        "        if not hasattr(self,'ground_datum'):\n"
        "            # The base viewer created its local zero guides before loading geometry. Hide them.\n"
        "            for line in self.ax.lines[:2]:line.set_visible(False)\n"
        "            self.ground_datum=self.ax.axhline(datum[1],color='#777777',ls='--',lw=.9,zorder=0)\n"
        "            self.centre_datum=self.ax.axvline(datum[0],color='#999999',lw=.8,zorder=0)\n"
        "        self.ground_datum.set_ydata([datum[1],datum[1]]);self.centre_datum.set_xdata([datum[0],datum[0]])\n"
        "    def fit(self):\n"
        "        super().fit()\n"
        "        if self._v19ready:\n"
        "            g=float(drawing([0,0],self.c19)[1]);a,b=sorted(self.ax.get_ylim());self.ax.set_ylim(min(a,g-.03*self.span),max(b,g+.03*self.span));self.apply_axes();self.canvas.draw_idle()\n"
        "    def settings(self):\n"
        "        s=super().settings();s.update(v19=hinge_side_config(self.c19,self.mechanism),mode19=self.mechanism.mode if self.mechanism else self.mode.get());return s\n"
        "    def validate_region(self,points,settings=None):\n"
        "        super().validate_region(points,settings)\n"
        "        if not self._v19ready:return\n"
        "        s=settings if settings is not None else self.settings();mode=s.get('mode19',self.mode.get()) if settings is not None else self.mode.get();\n"
        "        if settings is None:s=dict(s,mode19=mode,planes=self.active_planes(mode))\n"
        "        check19(points,mode,s,self.collision_geometry())\n"
        "    def collision_pairs(self,r,theta,s,m):\n"
        "        if not self._v19ready:return super().collision_pairs(r,theta,s,m)\n"
        "        e=Engine19(self.collision_geometry());e.mechanism=self.mechanism\n"
        "        if m is None: e.mode=self.mode\n"
        "        return e.collision_pairs(r,theta,s,m)\n"
        "    def evaluate(self,m,s):return Engine19(self.collision_geometry()).evaluate(m,s)\n"
        "    def build19(self):\n"
        "        self.setup_pages=ttk.Notebook(self.req);self.setup_pages.pack(fill='x',pady=4)\n"
        "        def page(name):\n"
        "            frame=ttk.Frame(self.setup_pages,padding=6);self.setup_pages.add(frame,text=name);return frame\n"
        "        p=page('Coordinates');self.heading(p,'Vehicle coordinates (ISO 8855 Y–Z)');self.note(p,f'Imported drawing ×{SCALE:g}; nominal BAB floor +{BAB_GROUND_CLEARANCE:g} mm. Verify the scale and ground origin against CATIA before confirming calibration. Suspension coordinates and physical clearance settings are NOT scaled.')\n"
        "        self.fields19={}\n"
        "        def field(label,key,value):\n"
        "            f=self.row(p);ttk.Label(f,text=label,width=25).pack(side='left');v=tk.StringVar(value=str(value));ttk.Entry(f,textvariable=v,width=14).pack(side='left');self.fields19[key]=v\n"
        "        c=self.c19\n"
        "        for label,key,value in [('Origin vehicle Y','oy',c['offset'][0]),('Origin vehicle Z','oz',c['offset'][1]),('X station','station',c['station']),('Y sign (+1 / −1)','sy',c['signs'][0]),('Z sign (+1 / −1)','sz',c['signs'][1])]:field(label,key,value)\n"
        "        self.calibrated=tk.BooleanVar(value=c['calibrated']);self.check(p,'Origin calibrated / verified',self.calibrated,lambda:None,'Confirm against CATIA').pack(anchor='w')\n"
        "        p=page('Suspension');self.heading(p,'Suspension / service access');self.note(p,'At 90° opening, aim to move the hinge-side TAB seam edge toward the vehicle centreline, to the UCA midpoint or farther inboard. This is an objective, not a hard constraint unless enabled below. Enter vehicle Y/Z points; automatic mode mirrors to the hinge side.');self.auto_side=tk.BooleanVar(value=c.get('auto_side',True));self.check(p,'Follow hinge side automatically',self.auto_side,lambda:None,'Mirror the entered reference to the side of fixed pivots.').pack(anchor='w');self.uca_side_text=tk.StringVar(value='');ttk.Label(p,textvariable=self.uca_side_text,wraplength=420).pack(anchor='w');a=c.get('inner') or ['',''];b=c.get('outer') or ['','']\n"
        "        for label,key,value in [('Inboard Y','iy',a[0]),('Inboard Z','iz',a[1]),('Outboard Y','oy2',b[0]),('Outboard Z','oz2',b[1]),('Boundary fraction 0–1','fraction',c['fraction']),('Reference side (+1 / −1)','side',c['side'])]:field(label,key,value)\n"
        "        self.hard_access=tk.BooleanVar(value=c['access_hard']);self.check(p,'Require TAB edge inboard at 90°',self.hard_access,lambda:None,'Require hinge-side TAB seam edge to reach the UCA midpoint or farther inboard at 90 degrees').pack(anchor='w')\n"
        "        f=self.row(p)\n"
        "        for label,cmd in [('CV3 left',lambda:self.clevis_defaults(1)),('CV3 right',lambda:self.clevis_defaults(-1)),('Clear clevises',self.clear_clevis),('Service window',self.service_window)]:self.button(f,label,cmd,label).pack(side='left')\n"
        "        p=page('Mounting');self.heading(p,'Mounting requirements');self.note(p,'Define the closed car interior once. All joints and closed link centre-lines must stay inside it; only TAB carrier joints must also lie within the TAB attachment band. No BAB band or surface snapping. A scan checks complete closed link centre-lines; intermediate joint repairs are allowed.')\n"
        "        for label,key in [('TAB attachment depth [mm]','tab_depth'),('Roll cage grace mm','grace'),('Minimum joint spacing mm','spacing'),('Minimum link length mm','min_link'),('Maximum link length (0 off)','max_link')]:field(label,key,c[key])\n"
        "        field('Uniform link mass [kg/m] (optional)','link_linear_mass_kg_m','' if c.get('link_linear_mass_kg_m') is None else c['link_linear_mass_kg_m'])\n"
        "        field('Canopy deck Z (blank = auto)','canopy_limit','' if c.get('canopy_limit') is None else c['canopy_limit'])\n"
        "        self.note(p,'Canopy exclusion: the flat shoulder height limits every closed joint. TAB mounting band is the flat strip below that height. Auto detects paired long horizontal shoulders; enter a vehicle Z height to override.')\n"
        "        self.deck_text=tk.StringVar(value='');ttk.Label(p,textvariable=self.deck_text,wraplength=420).pack(anchor='w')\n"
        "        for key in ('target','max_angle','direction','bab_depth'):self.fields19[key]=tk.StringVar(value=str(c[key]))\n"
        "        self.mount19=tk.BooleanVar(value=c['mount']);self.ignore19=tk.BooleanVar(value=c['ignore_cage_links']);self.check(p,'Enforce interior + TAB attachment region',self.mount19,lambda:None,'Requires a valid interior; only TAB carrier pivots use the inward band').pack(anchor='w');self.check(p,'Ignore link–roll cage collisions',self.ignore19,lambda:None,'TAB remains checked').pack(anchor='w')\n"
        "        self.ignore_ground19=tk.BooleanVar(value=c.get('ignore_ground_supports',True));self.check(p,'Ignore ground-mounted links vs chassis / internal structure',self.ignore_ground19,lambda:None,'Mounting support projection only; TAB, BAB, link pairs and ribs remain checked as applicable').pack(anchor='w')\n"
        "        f=self.row(p)\n"
        "        for label,cmd in [('Auto interior',self.auto_interior),('Draw interior',lambda:self.draw19('interior')),('Clear interior',lambda:self.clear19('interior'))]:self.button(f,label,cmd,label).pack(side='left')\n"
        "        f=self.row(p);self.button(f,'Draw cage envelope',lambda:self.draw19('cage_envelope'),'Override conservative hull').pack(side='left');self.button(f,'Clear cage override',lambda:self.clear19('cage_envelope'),'Use conservative hull').pack(side='left')\n"
        "        self.note(p,'Roll cage uses conservative convex hull unless a polygon is drawn. Grace shrinks the envelope; open/degenerate linework retains strict checking. Plane exclusions below are independent.')\n"
        "        p=page('Planes');self.heading(p,'Plane-specific regions');self.note(p,'Specify which projected planes contain obstacles or prohibited mounting areas.');self.button(p,'Configure collision planes',self.edit_planes,'Assign links and bodies to planes').pack(anchor='w');self.region_list=tk.Listbox(p,height=5,exportselection=False);self.region_list.pack(fill='x');f=self.row(p);self.button(f,'Add region',self.new_region,'Draw named planar rule').pack(side='left');self.button(f,'Delete selected',self.delete_region,'Remove selected rule').pack(side='left');self.button(f,'Auto cage exclusion',self.auto_cage_region,'Create cage exclusion in a selected plane').pack(side='left');self.update_regions()\n"
        "        p=page('Ribs / lift');self.heading(p,'Open TAB elevation')\n"
        "        self.note(p,'At 90° compare the lowest TAB point with the highest BAB rim on the hinge side. The soft objective stops rewarding height after the target is reached. UCA inboard access is the higher-priority default.')\n"
        "        field('Extra height above BAB [mm]','elevation_margin',c.get('elevation_margin',0.))\n"
        "        self.lift_preview=tk.StringVar(value='Move TAB to inspect elevation.');ttk.Label(p,textvariable=self.lift_preview,wraplength=420).pack(anchor='w',pady=4)\n"
        "        self.heading(p,'Mounting ribs / stiffeners');self.note(p,'Draw the actual occupied bridge section from aerobody to chassis. A filled polygon is a fixed TAB-only obstacle, checked at every pose including closed. Links and pivots ignore it. For a curved top, click successive vertices; use a top profile with a base Z or draw the entire outline.')\n"
        "        self.rib_list=tk.Listbox(p,height=4,exportselection=False);self.rib_list.pack(fill='x')\n"
        "        f=self.row(p);self.button(f,'Draw rib polygon',lambda:self.start_rib(False),'Click outline vertices; right-click finishes').pack(side='left');self.button(f,'Draw top profile',lambda:self.start_rib(True),'Click the top edge in one lateral direction; close to a chosen base Z').pack(side='left')\n"
        "        f=self.row(p);self.button(f,'Toggle selected',self.toggle_rib,'Enable or disable collision check for selected rib').pack(side='left');self.button(f,'Delete selected',self.delete_rib,'Delete selected rib').pack(side='left');self.button(f,'Clear ribs',self.clear_ribs,'Remove all saved and draft ribs').pack(side='left');self.wrap_control_row(f)\n"
        "        self.show_ribs=tk.BooleanVar(value=True);self.check(p,'Show rib envelopes',self.show_ribs,self.refresh,'Visibility only; active ribs are still checked').pack(anchor='w')\n"
        "        f=self.row(p);self.finish_rib_btn=self.button(f,'Finish rib',self.finish_rib,'Commit drawn vertices and activate collision checking');self.finish_rib_btn.pack(side='left');self.cancel_rib_btn=self.button(f,'Cancel drawing',self.cancel_rib,'Discard unfinished rib only');self.cancel_rib_btn.pack(side='left',padx=4);self.button(f,'Undo vertex',self.undo_rib_vertex,'Remove most recent draft vertex').pack(side='left');self.wrap_control_row(f)\n"
        "        self.rib_state=tk.StringVar(value='');ttk.Label(p,textvariable=self.rib_state,wraplength=420,justify='left').pack(anchor='w',pady=4)\n"
        "        self.rib_contact=tk.StringVar(value='');ttk.Label(p,textvariable=self.rib_contact,wraplength=420,justify='left').pack(anchor='w',pady=4)\n"
        "        self.note(p,'Left-click vertices, then Finish rib or right-click. Dashed orange = uncommitted draft; purple = active rib; grey dashed = disabled rib. Only saved active ribs are collision obstacles.')\n"
        "        self.update_ribs()\n"
        "        self.button(self.req,'Apply requirements',self.apply19,'Validate and save inputs').pack(fill='x',pady=6)\n"
        "    def clevis_defaults(self,side):\n"
        "        for k,v in [('iy',side*CV3['inner'][0]),('iz',CV3['inner'][1]),('oy2',side*CV3['outer'][0]),('oz2',CV3['outer'][1]),('side',side)]:self.fields19[k].set(str(v))\n"
        "    def clear_clevis(self):\n"
        "        for k in ('iy','iz','oy2','oz2'):self.fields19[k].set('')\n"
        "        self.hard_access.set(False);self.apply19()\n"
        "    def service_window(self):\n"
        "        v=simpledialog.askstring('Service window','Vehicle Ymin,Ymax,Zmin,Zmax in mm; blank resets default',initialvalue=','.join(map(str,self.c19.get('service') or [])),parent=self.root)\n"
        "        if v is None:return\n"
        "        try:\n"
        "            a=[] if not v.strip() else [float(x) for x in v.split(',')];\n"
        "            if a and (len(a)!=4 or not all(map(math.isfinite,a)) or a[0]>=a[1] or a[2]>=a[3]):raise ValueError('Enter four ordered finite limits.')\n"
        "            self.c19['service']=a or None;self.changed19()\n"
        "        except ValueError as e:self.status.set(str(e))\n"
        "    def apply19(self):\n"
        "        try:\n"
        "            c=copy.deepcopy(self.c19); f=self.fields19; num=lambda k:float(f[k].get());\n"
        "            for k in ('station','fraction','side','tab_depth','bab_depth','grace','spacing','min_link','max_link','target','max_angle','direction'):c[k]=num(k)\n"
        "            c['offset']=[num('oy'),num('oz')];c['signs']=[num('sy'),num('sz')]\n"
        "            c['elevation_margin']=num('elevation_margin')\n"
        "            mass_text=f['link_linear_mass_kg_m'].get().strip()\n"
        "            c['link_linear_mass_kg_m']=float(mass_text) if mass_text else None\n"
        "            if not math.isfinite(c['elevation_margin']) or c['elevation_margin']<0:raise ValueError('Extra elevation must be finite and nonnegative.')\n"
        "            if c['link_linear_mass_kg_m'] is not None and (not math.isfinite(c['link_linear_mass_kg_m']) or c['link_linear_mass_kg_m']<=0):raise ValueError('Uniform link mass must be blank or greater than zero kg/m.')\n"
        "            c['canopy_limit']=num('canopy_limit') if f['canopy_limit'].get().strip() else None\n"
        "            if c['canopy_limit'] is not None and not math.isfinite(c['canopy_limit']):raise ValueError('Canopy deck Z must be finite.')\n"
        "            c['inner'],c['outer']=([num('iy'),num('iz')],[num('oy2'),num('oz2')]) if any(f[k].get().strip() for k in ('iy','iz','oy2','oz2')) else (None,None)\n"
        "            if not all(math.isfinite(x) for x in [*c['offset'],*c['signs'],*[(c[k]) for k in ('station','fraction','side','tab_depth','bab_depth','grace','spacing','min_link','max_link','target','max_angle','direction')],*(c['inner'] or []),*(c['outer'] or [])]):raise ValueError('Use finite values.')\n"
        "            if any(x not in (-1,1) for x in [*c['signs'],c['side'],c['direction']]) or not 0<=c['fraction']<=1 or not 0<c['target']<=c['max_angle']<=180 or min(c[k] for k in ('tab_depth','bab_depth','grace','spacing','min_link','max_link'))<0:raise ValueError('Invalid sign, fraction, angles or distance.')\n"
        "            c.update(auto_side=self.auto_side.get(),calibrated=self.calibrated.get(),mount=self.mount19.get(),access_hard=self.hard_access.get(),ignore_cage_links=self.ignore19.get(),ignore_ground_supports=self.ignore_ground19.get())\n"
        "            if c['access_hard'] and c['target']<90:raise ValueError('The 90° access constraint requires an operating range of at least 90°.')\n"
        "            if c['access_hard'] and (not c['calibrated'] or c['inner'] is None):raise ValueError('Calibrate and enter clevis points before enforcing access.')\n"
        "            role_regions(self.collision_geometry(),{'v19':c});self.c19=c;self.sync_motion();self.apply_axes();self.update_joint_table();self.changed19();self.status.set('Requirements applied.');return True\n"
        "        except ValueError as e:self.status.set(str(e));return False\n"
        "    def changed19(self):self.stop_play();self.invalidate();self.update_library();self.refresh();self.save_state()\n"
        "    def auto_interior(self):\n"
        "        try:\n"
        "            parts=[p for k,p in self.curves.items() if self.assignment[k] in ('TAB','BAB') and len(p)>1]; polys=list(polygonize(unary_union(MultiLineString(parts)))) if parts else []\n"
        "            if not polys:raise ValueError('Open outlines: draw interior manually.')\n"
        "            self.c19['interior']=list(map(list,max(polys,key=lambda p:p.area).exterior.coords[:-1]));self.c19['mount']=True;self.mount19.set(True);self.changed19()\n"
        "        except ValueError as e:self.status.set(str(e))\n"
        "    def clear19(self,k):\n"
        "        self.c19[k]=None\n"
        "        if k=='interior':self.c19['mount']=False;self.mount19.set(False)\n"
        "        self.changed19()\n"
        "    def draw19(self,key):self.stop_play();self.cancel_picking();self.reset();self._region_draw=(key,[]);self.status.set('Click polygon vertices; right-click finishes, Escape cancels.')\n"
        "    def new_region(self):\n"
        "        w=tk.Toplevel(self.root);w.title('Plane rule');w.transient(self.root);fields={}\n"
        "        for label,values in [('Name',None),('Plane',None),('Role',['All joints','BAB','TAB','Internal','Links','TAB body','All moving']),('Rule',['Excluded','Allowed']),('When',['Closed','Motion'])]:\n"
        "            f=self.row(w);ttk.Label(f,text=label,width=10).pack(side='left');v=tk.StringVar(value=values[0] if values else ('ALL' if label=='Plane' else 'Region'));fields[label]=v\n"
        "            (ttk.Combobox(f,textvariable=v,values=values,state='readonly') if values else ttk.Entry(f,textvariable=v)).pack(side='left')\n"
        "        def go():\n"
        "            r={k.lower():v.get() for k,v in fields.items()};r['exclude']=r.pop('rule')=='Excluded';r['plane']=r['plane'].strip().upper()\n"
        "            if r['when']=='Motion' and (not r['exclude'] or r['role'] not in ('Links','TAB body','All moving')):return messagebox.showerror('Unsupported rule','Motion rules support excluded link/TAB regions only.',parent=w)\n"
        "            if r['when']=='Closed' and r['role'] not in ('All joints','BAB','TAB','Internal'):return messagebox.showerror('Unsupported rule','Closed rules apply to joint roles.',parent=w)\n"
        "            w.destroy();self.draw19(r)\n"
        "        ttk.Button(w,text='Draw polygon',command=go).pack(pady=6)\n"
        "    def auto_cage_region(self):\n"
        "        cage=cage_shape(self.collision_geometry(),self.c19)\n"
        "        if cage is None:return self.status.set('Classify cage geometry or draw envelope first.')\n"
        "        plane=simpledialog.askstring('Cage mounting exclusion','Occupied plane (e.g. P2 or ALL)',initialvalue='P2',parent=self.root)\n"
        "        if not plane:return\n"
        "        try:plane=plane_names(plane)\n"
        "        except ValueError as e:return self.status.set(str(e))\n"
        "        if ',' in plane:return self.status.set('Specify one plane per region.')\n"
        "        self.c19['regions'].append(dict(name='Cage '+plane,plane=plane,role='All joints',when='Closed',exclude=True,points=list(map(list,cage.exterior.coords[:-1]))));self.update_regions();self.changed19()\n"
        "    def update_regions(self):\n"
        "        self.region_list.delete(0,'end')\n"
        "        for r in self.c19['regions']:self.region_list.insert('end',f\"{r['name']} | {r['plane']} | {r['role']} | {r['when']} | {'exclude' if r['exclude'] else 'allow'}\")\n"
        "    def delete_region(self):\n"
        "        i=self.region_list.curselection()\n"
        "        if i:self.c19['regions'].pop(i[0]);self.update_regions();self.changed19()\n"
        "    def cancel_picking(self,*a):\n"
        "        self._measure=None;self._region_draw=None;super().cancel_picking(*a)\n"
        "    def click(self,e):\n"
        "        if e.inaxes==self.ax and not self.toolbar.mode and e.button in (1,3):\n"
        "            p=[e.xdata,e.ydata]\n"
        "            if self._region_draw is not None:\n"
        "                key,pts=self._region_draw\n"
        "                if e.button==1:\n"
        "                    if p[0] is None or p[1] is None:return\n"
        "                    pts.append(p);self.refresh();return\n"
        "                if isinstance(key,dict) and key.get('rib27'):\n"
        "                    self.finish_rib();return\n"
        "                poly=Polygon(pts) if len(pts)>=3 else None\n"
        "                if poly is None or not poly.is_valid or poly.area<=EPS:return self.status.set('Invalid polygon; add points or Escape.')\n"
        "                if isinstance(key,dict):self.c19['regions'].append(dict(key,points=pts));self.update_regions()\n"
        "                else:\n"
        "                    self.c19[key]=pts\n"
        "                    if key=='interior':self.c19['mount']=True;self.mount19.set(True)\n"
        "                self._region_draw=None;self.changed19();return\n"
        "            if self._measure is not None:\n"
        "                if e.button==3:self._measure=None;self.refresh();return\n"
        "                if True:  # measurement snapping is independent of joint picking\n"
        "                    hits=[self.closest(np.column_stack(l.get_data()),e) for l in self.lines.values() if l.get_visible()]\n"
        "                    r=self.current()\n"
        "                    if r:\n"
        "                        hits.extend((float(np.linalg.norm(self.ax.transData.transform(v)-[e.x,e.y])),v) for v in r[3].values())\n"
        "                    if hits:\n"
        "                        d,q=min(hits,key=lambda h:h[0]);p=list(q) if d<=12 else p\n"
        "                self._measure.append(p)\n"
        "                if len(self._measure)==2:self.measurements.append(self._measure);self._measure=None;self.status.set('Measurement added.');\n"
        "                self.refresh();return\n"
        "        super().click(e)\n"
        "    def rib_draft(self):\n"
        "        d=self._region_draw\n"
        "        return d if d and isinstance(d[0],dict) and d[0].get('rib27') else None\n"
        "    def update_ribs(self):\n"
        "        if not hasattr(self,'rib_list'):return\n"
        "        self.rib_list.delete(0,'end')\n"
        "        for i,r in enumerate(self.c19.get('ribs',[])):self.rib_list.insert('end',f'{i+1}. {r[\"name\"]} — '+('ACTIVE' if r.get('enabled',True) else 'DISABLED'))\n"
        "        self.update_rib_state()\n"
        "    def update_rib_state(self):\n"
        "        if not hasattr(self,'rib_state'):return\n"
        "        ribs=self.c19.get('ribs',[]);active=sum(r.get('enabled',True) for r in ribs);d=self.rib_draft()\n"
        "        self.rib_state.set(f'{active} active / {len(ribs)} saved ribs'+(' | envelopes hidden' if not self.show_ribs.get() else '')+(f' | DRAWING: {len(d[1])} vertices — finish to activate' if d else ''))\n"
        "        for b in (self.finish_rib_btn,self.cancel_rib_btn):b.configure(state='normal' if d else 'disabled')\n"
        "    def start_rib(self,profile=False):\n"
        "        name=simpledialog.askstring('Mounting rib','Name for this bridge:',initialvalue='Mounting bridge',parent=self.root)\n"
        "        if not name or not name.strip():return\n"
        "        base=None\n"
        "        if profile:\n"
        "            base=simpledialog.askfloat('Rib base','Vehicle Z of the bottom of the envelope [mm]:',initialvalue=200.,parent=self.root)\n"
        "            if base is None:return\n"
        "        self.edit.set(False)\n"
        "        if self.toolbar.mode:\n"
        "            mode=str(self.toolbar.mode).lower()\n"
        "            if 'pan' in mode:self.toolbar.pan()\n"
        "            elif 'zoom' in mode:self.toolbar.zoom()\n"
        "        self.show_ribs.set(True);self.draw19(dict(rib27=True,name=name.strip(),base=base));self.live.set(True);self.refresh();self.status.set('Pick '+('top profile points in one lateral direction' if profile else 'rib polygon vertices')+'; Finish rib or right-click activates collision checking.')\n"
        "    def finish_rib(self):\n"
        "        d=self.rib_draft()\n"
        "        if not d:return self.status.set('No rib drawing in progress.')\n"
        "        key,pts=d\n"
        "        try:\n"
        "            vertices=profile_polygon(pts,key['base'],self.c19) if key.get('base') is not None else list(pts)\n"
        "            item=dict(name=key['name'],points=vertices,enabled=True)\n"
        "            list(rib_shapes({'ribs':[item]}))\n"
        "        except (ValueError,TypeError) as exc:return self.status.set(str(exc)+' Add points or Cancel drawing.')\n"
        "        self.c19.setdefault('ribs',[]).append(item);self._region_draw=None;self.show_ribs.set(True);self.live.set(True);self.update_ribs();self.rib_list.selection_set(len(self.c19['ribs'])-1);self.changed19();self.status.set('Rib activated and saved. '+self.rib_contact.get()+' Rescan full motion.')\n"
        "    def cancel_rib(self):\n"
        "        if self.rib_draft():self._region_draw=None;self.refresh();self.status.set('Unfinished rib discarded.')\n"
        "    def undo_rib_vertex(self):\n"
        "        d=self.rib_draft()\n"
        "        if d and d[1]:d[1].pop();self.refresh()\n"
        "    def toggle_rib(self):\n"
        "        i=self.rib_list.curselection()\n"
        "        if not i:return self.status.set('Select a saved rib first.')\n"
        "        r=self.c19['ribs'][i[0]];r['enabled']=not r.get('enabled',True);self.update_ribs();self.rib_list.selection_set(i[0]);self.changed19();self.status.set('Rib '+('activated' if r['enabled'] else 'disabled')+'. '+self.rib_contact.get())\n"
        "    def delete_rib(self):\n"
        "        i=self.rib_list.curselection()\n"
        "        if not i:return self.status.set('Select a saved rib first.')\n"
        "        self.c19['ribs'].pop(i[0]);self.update_ribs();self.changed19();self.status.set('Selected rib deleted.')\n"
        "    def clear_ribs(self):\n"
        "        n=len(self.c19.get('ribs',[]));draft=bool(self.rib_draft())\n"
        "        if n and not messagebox.askyesno('Clear ribs',f'Remove all {n} saved rib envelopes and any unfinished rib?',parent=self.root):return\n"
        "        self.c19['ribs']=[]\n"
        "        if draft:self._region_draw=None\n"
        "        if getattr(self,'_inspection_pair',None) and 'Rib ' in self._inspection_pair:self._inspection_pair=None\n"
        "        self.update_ribs();self.changed19();self.status.set(f'Cleared {n} saved ribs'+(' and unfinished drawing' if draft else '')+'. No rib constraints remain.')\n"
        "    def start_measure(self):self.stop_play();self.cancel_picking();self.edit.set(False);self._measure=[];self.status.set('Pick two graph points (snaps to nearby visible geometry/joints). Right-click / Escape cancels.')\n"
        "    def clear_measure(self):self.measurements=[];self._measure=None;self.refresh()\n"
        "    def undo_measure(self):\n"
        "        if self.measurements:self.measurements.pop()\n"
        "        self.refresh()\n"
        "    def refresh(self,*a):\n"
        "        super().refresh(*a)\n"
        "        if not self._v19ready:return\n"
        "        for art in self.region_art+self.measure_art+self.access_art:\n"
        "            try:art.remove()\n"
        "            except ValueError:pass\n"
        "        self.region_art=[];self.measure_art=[];self.access_art=[]\n"
        "        def drawpoly(g,color,alpha=.12):\n"
        "            if g is None or g.is_empty:return\n"
        "            if g.geom_type=='Polygon':\n"
        "                art=PlotPolygon(np.asarray(g.exterior.coords),closed=True,facecolor='none' if g.interiors else color,edgecolor=color,alpha=alpha,zorder=2);self.ax.add_patch(art);self.region_art.append(art)\n"
        "            elif hasattr(g,'geoms'):\n"
        "                for part in g.geoms:drawpoly(part,color,alpha)\n"
        "        if self.show19.get():\n"
        "            try:\n"
        "                c=self.c19; geo=self.collision_geometry();bands=role_regions(geo,{'v19':dict(c,mount=bool(c.get('interior')))})\n"
        "                for k,g in bands.items():\n"
        "                    pose=self.current()\n"
        "                    if pose is not None and k=='TAB':\n"
        "                        R,T,*_=pose;g=affine_transform(g,[R[0,0],R[0,1],R[1,0],R[1,1],T[0],T[1]])\n"
        "                    drawpoly(g,COLORS[k])\n"
        "                if c.get('interior'):drawpoly(below_deck(Polygon(c['interior']),geo,c),'#64748b',.045)\n"
        "                for r in c['regions']:drawpoly(Polygon(r['points']),'#dc2626' if r['exclude'] else '#16a34a')\n"
        "                cage=cage_shape(geo,c)\n"
        "                if cage is not None:drawpoly(cage.buffer(-c['grace']),'#d32239',.08)\n"
        "            except ValueError:pass\n"
        "        if hasattr(self,'show_ribs'):\n"
        "            self.update_rib_state()\n"
        "            # Use the exact same effective pair geometry as full-motion scans.\n"
        "            try:\n"
        "                pose=self.current();geo=self.collision_geometry();s=self.settings()\n"
        "                pairs=Engine19(geo).rib_pairs(pose,s) if pose is not None and 'TAB' in geo else {}\n"
        "                failed={k for k,(a,b) in pairs.items() if a.intersects(b) or a.distance(b)<=1e-7 or a.distance(b)+1e-9<required_clearance(k,s)}\n"
        "                count=sum(r.get('enabled',True) for r in self.c19.get('ribs',[]))\n"
        "                self.rib_contact.set('No active rib constraints.' if not count else ('RIB COLLISION: '+', '.join(k.split(' vs ',1)[1] for k in sorted(failed)) if failed else (f'Ribs clear — minimum gap {min(a.distance(b) for a,b in pairs.values()):.2f} mm' if pairs else 'Ribs active — assign TAB / choose valid pose to check.')))\n"
        "                if self.show_ribs.get():\n"
        "                    for i,r in enumerate(self.c19.get('ribs',[])):\n"
        "                        g=Polygon(r['points']);enabled=r.get('enabled',True);key=f'TAB vs Rib {i+1}: {r.get(\"name\",\"Mounting bridge\")}'\n"
        "                        color='#dc2626' if key in failed else '#9333ea' if enabled else '#64748b'\n"
        "                        art=PlotPolygon(np.asarray(g.exterior.coords),closed=True,facecolor=color if enabled else 'none',edgecolor=color,alpha=.23 if enabled else .8,zorder=6,linewidth=2,linestyle='-' if enabled else '--',hatch='///' if enabled else None);self.ax.add_patch(art);self.region_art.append(art)\n"
        "                        self.region_art.extend(self.ax.plot(*np.asarray(g.exterior.coords).T,color=color,lw=2,ls='-' if enabled else '--',zorder=7))\n"
        "                        pt=g.representative_point();self.region_art.append(self.ax.annotate(f'Rib {i+1}: '+('COLLISION' if key in failed else 'active' if enabled else 'disabled'),(pt.x,pt.y),xytext=(0,0),textcoords='offset points',ha='center',color=color,fontsize=8,zorder=14,gid=f'rib-{i}'))\n"
        "                # A rib failure is always shown, even when other live checks or rib fills are hidden.\n"
        "                for key in failed:\n"
        "                    a,b=pairs[key];pts,exact=contact_locations(a,b)\n"
        "                    if pts:self.region_art.extend(self.ax.plot(*np.asarray(pts).T,ls='none',marker='x',color='#dc2626' if exact or a.distance(b)<=1e-7 else '#e07800',mew=2.8,ms=12,zorder=81))\n"
        "            except (ValueError,TypeError,KeyError) as exc:self.rib_contact.set('Rib check unavailable: '+str(exc))\n"
        "            d=self.rib_draft()\n"
        "            if d and d[1]:\n"
        "                key,pts=d\n"
        "                try:\n"
        "                    vertices=profile_polygon(pts,key['base'],self.c19) if key.get('base') is not None else pts\n"
        "                    if len(vertices)>=3 and Polygon(vertices).is_valid:\n"
        "                        art=PlotPolygon(vertices,closed=True,facecolor='#d97706',edgecolor='#d97706',alpha=.15,zorder=6,linestyle='--');self.ax.add_patch(art);self.region_art.append(art)\n"
        "                except ValueError:pass\n"
        "                self.region_art.extend(self.ax.plot(*np.asarray(pts).T,'o--',color='#d97706',lw=2,zorder=15))\n"
        "        if hasattr(self,'deck_text'):\n"
        "            try:\n"
        "                z=canopy_deck(self.collision_geometry(),self.c19);self.deck_text.set(f'Active deck: Z = {z:.2f} mm' if z is not None else 'No flat shoulder detected; enter canopy deck Z manually.')\n"
        "            except ValueError as exc:self.deck_text.set(str(exc))\n"
        "        c=hinge_side_config(self.c19,self.mechanism)\n"
        "        if hasattr(self,'lift_preview'):\n"
        "            pose=self.current();geo=self.collision_geometry()\n"
        "            if pose is not None and 'TAB' in geo:\n"
        "                m=elevation_metrics(Engine19(geo).tab_shape(pose),geo.get('BAB'),c)\n"
        "                self.lift_preview.set(f\"Current pose (preview): TAB low Z {m['tab_low_z']:.1f} mm; BAB rim Z {m['bab_rim_z']:.1f} mm; lift needed {m['elevation_shortfall']:.1f} mm. Score uses safe 90° pose only.\" if m else 'Assign TAB and BAB to measure elevation.')\n"
        "            else:self.lift_preview.set('No valid current pose.')\n"
        "        if getattr(self,'show_uca',None) is None or self.show_uca.get():\n"
        "            if c.get('inner') is not None:\n"
        "                pts=drawing([c['inner'],c['outer']],c);mid=pts[0]+(pts[1]-pts[0])*c['fraction'];self.access_art.extend(self.ax.plot(*pts.T,'o--',color='#a16207',ms=4,lw=1,zorder=12));self.access_art.extend(self.ax.plot([mid[0],mid[0]],[mid[1]-55,mid[1]+55],color='#a16207',ls=':',lw=1.4));self.access_art.append(self.ax.annotate('UCA limit'+(' (verify origin)' if not c['calibrated'] else ''),mid,xytext=(0,9),textcoords='offset points',ha='center',fontsize=8,annotation_clip=True,gid='uca-limit'))\n"
        "        if (getattr(self,'show_uca',None) is None or self.show_uca.get()) and c.get('inner') is not None and self.mechanism and self.drive.get()=='Mechanism' and abs(self.angle.get())>=70:\n"
        "            pose=self.current();geo=self.collision_geometry()\n"
        "            if pose is not None and 'TAB' in geo:\n"
        "                m=edge_access(geo['TAB'],pose,c)\n"
        "                if m:\n"
        "                    edge=drawing([m['edge_y'],m['edge_z']],c);mid_y=c['inner'][0]+(c['outer'][0]-c['inner'][0])*c['fraction'];goal=drawing([mid_y,m['edge_z']],c)\n"
        "                    self.access_art.extend(self.ax.plot(*edge,'o',color='#a16207',ms=6,zorder=21))\n"
        "                    if m['access_shortfall']>1e-6:\n"
        "                        self.access_art.append(self.ax.annotate('',xy=goal,xytext=edge,arrowprops=dict(arrowstyle='->',color='#a16207',lw=1.6),zorder=21))\n"
        "                        self.access_art.append(self.ax.annotate(f\"{m['access_shortfall']:.0f} mm inboard\"+(' (preview)' if not c['calibrated'] else ''),xy=(edge+goal)/2,xytext=(0,12),textcoords='offset points',ha='center',fontsize=8,color='#a16207',zorder=21,gid='uca-shift'))\n"
        "        if self._region_draw and self._region_draw[1] and not self.rib_draft():self.region_art.extend(self.ax.plot(*np.asarray(self._region_draw[1]).T,'o--',color='#7c3aed'))\n"
        "        for mi,pts in enumerate(self.measurements+([self._measure] if self._measure else [])):\n"
        "            self.measure_art.extend(self.ax.plot(*np.asarray(pts).T,'o-',color='#7c3aed',zorder=22));\n"
        "            if len(pts)==2:\n"
        "                d=vehicle(pts[1],self.c19)-vehicle(pts[0],self.c19);self.measure_art.append(self.ax.annotate(f'{np.linalg.norm(d):.2f} mm | ΔY {d[0]:.1f} ΔZ {d[1]:.1f}',np.mean(pts,axis=0),xytext=(0,5),textcoords='offset points',fontsize=8,color='#7c3aed',zorder=23,gid=f'measure-{mi}'))\n"
        "        self.canvas.draw_idle()\n"
        "    def update_joint_table(self):\n"
        "        super().update_joint_table()\n"
        "        if not self._v19ready:return\n"
        "        self.joint_table.heading('x',text='Y [mm]');self.joint_table.heading('y',text='Z [mm]')\n"
        "        if self.mechanism and self.mechanism.mode==self.mode.get():\n"
        "            for k,p in self.mechanism.p.items():\n"
        "                y,z=vehicle(p,self.c19);self.joint_table.item(k,values=(k,f'{y:.2f}',f'{z:.2f}',role(self.mechanism.mode,k)))\n"
        "    def fill_joint(self):\n"
        "        super().fill_joint()\n"
        "        if self._v19ready and self.mechanism and self.selected_joint.get() in self.mechanism.p:\n"
        "            y,z=vehicle(self.mechanism.p[self.selected_joint.get()],self.c19);self.x_entry.set(f'{y:.8g}');self.y_entry.set(f'{z:.8g}');self.refine_info.set(f'Selected joint: {self.selected_joint.get()} | Y {y:.2f}, Z {z:.2f} mm') if hasattr(self,'refine_info') else None\n"
        "    def apply_joint(self):\n"
        "        if not self.mechanism or self.mode.get()!=self.mechanism.mode:return self.start_numeric()\n"
        "        try:\n"
        "            k=self.selected_joint.get();p=self.mechanism.serial();p[k]=drawing([float(self.x_entry.get()),float(self.y_entry.get())],self.c19).tolist();self.install_mechanism(Mechanism(self.mechanism.mode,p),repair_joint=k)\n"
        "        except ValueError as e:self.status.set(str(e))\n"
        "    def start_numeric(self):\n"
        "        if not self._v19ready:return super().start_numeric()\n"
        "        self.reset();w=tk.Toplevel(self.root);w.title('Vehicle Y–Z joint coordinates');w.transient(self.root);mode=self.mode.get();fields={}\n"
        "        for i,k in enumerate(JOINTS[mode]):\n"
        "            p=vehicle(self.mechanism.p[k],self.c19) if self.mechanism and k in self.mechanism.p else ['',''];a=tk.StringVar(value=str(p[0]));b=tk.StringVar(value=str(p[1]));fields[k]=(a,b);ttk.Label(w,text=k+' — '+role(mode,k)).grid(row=i,column=0,sticky='w');ttk.Entry(w,textvariable=a,width=13).grid(row=i,column=1);ttk.Entry(w,textvariable=b,width=13).grid(row=i,column=2)\n"
        "        def go():\n"
        "            try:self.install_mechanism(Mechanism(mode,{k:drawing([float(a.get()),float(b.get())],self.c19) for k,(a,b) in fields.items()}));w.destroy()\n"
        "            except ValueError as e:messagebox.showerror('Invalid geometry',str(e),parent=w)\n"
        "        ttk.Button(w,text='Apply Y, Z [mm]',command=go).grid(row=len(fields),columnspan=3,pady=8)\n"
        "    def step_pose(self,d):\n"
        "        if self.mechanism:self.angle.set(float(np.clip(self.angle.get()+d,*self.manual_limits)));self.refresh()\n"
        "    def open_pose(self):\n"
        "        if self.mechanism:self.angle.set(float(np.clip(self.c19['direction']*self.c19['target'],*self.manual_limits)));self.refresh()\n"
        "    def stop_play(self):\n"
        "        self._playing=False\n"
        "        if self._playjob is not None:self.root.after_cancel(self._playjob);self._playjob=None\n"
        "        if hasattr(self,'play_button'):self.play_button.configure(text='Play')\n"
        "    def toggle_play(self):\n"
        "        if self._playing:return self.stop_play()\n"
        "        if not self.mechanism:return self.status.set('Configure a mechanism first.')\n"
        "        try:speed=float(self.play_speed.get());assert math.isfinite(speed) and speed>0\n"
        "        except (ValueError,AssertionError):return self.status.set('Enter positive playback speed.')\n"
        "        self.edit.set(False);self.drive.set('Mechanism');self._playing=True;self.play_button.configure(text='Pause');end=self.c19['direction']*self.c19['target'];self._play_dir=1\n"
        "        if self.play_safe.get():\n"
        "            r=self.scan_result\n"
        "            if not r or r['settings']!=self.settings_safe():self.stop_play();return self.status.set('Run current scan before safe playback.')\n"
        "            end=r['branches'][1 if end>0 else 0]['safe_reach']\n"
        "        if abs(end)<EPS:self.stop_play();return self.status.set('No nonzero safe range.')\n"
        "        if self.angle.get()*end<0 or abs(self.angle.get())>=abs(end):self.angle.set(0)\n"
        "        def tick():\n"
        "            self._playjob=None\n"
        "            if not self._playing:return\n"
        "            a=self.angle.get()+np.sign(end)*self._play_dir*speed*.04;a=float(np.clip(a,min(0,end),max(0,end)));self.angle.set(a);self.refresh()\n"
        "            if self.current() is None:self.stop_play();return\n"
        "            if self.live.get() and self.quick_collision.get().startswith('FAIL') and not self.play_safe.get():self.stop_play();return\n"
        "            if abs(a-end)<EPS or abs(a)<EPS:\n"
        "                if self.play_loop.get():self._play_dir*=-1\n"
        "                else:self.stop_play();return\n"
        "            self._playjob=self.root.after(40,tick)\n"
        "        tick()\n"
        "    def build_optimizer(self):\n"
        "        p=self.opt_tab;self.heading(p,'Global synthesis — best found, not guaranteed optimum');self.note(p,'Search all selected topologies using differential evolution. Geometry and settings are frozen for each run. Coarse candidates are verified at finer resolution; original mechanism is unchanged until you load a result.')\n"
        "        self.opt_modes={m:tk.BooleanVar(value=m==self.mode.get()) for m in JOINTS}\n"
        "        for m,v in self.opt_modes.items():self.check(p,m,v,lambda:None,m).pack(anchor='w')\n"
        "        self.opt_fields={}\n"
        "        for label,k in [('Evaluations per topology','budget'),('Random seed','seed'),('Tolerance mm','tol'),('Tolerance trials','trials')]:\n"
        "            f=self.row(p);ttk.Label(f,text=label,width=24).pack(side='left');v=tk.StringVar(value=str(self.c19[k]));self.opt_fields[k]=v;ttk.Entry(f,textvariable=v,width=10).pack(side='left')\n"
        "        self.heading(p,'Objective weights (normalized; 0 disables)');self.weight_vars=[]\n"
        "        for i,label in enumerate(['UCA edge at 90°','Service gap','Clearance','Transmission','Seam','Sweep hull','Link length / mass proxy','TAB elevation at 90°']):\n"
        "            f=self.row(p);ttk.Label(f,text=label,width=22).pack(side='left');v=tk.StringVar(value=str(self.c19['weights'][i]));self.weight_vars.append(v);ttk.Entry(f,textvariable=v,width=8).pack(side='left')\n"
        "        self.note(p,'The compact-link objective minimizes total moving-link centreline length. With uniform material and cross-section, this also reduces mass; without member section/material data it is a mass proxy, not a physical mass calculation. Optional kg/m input reports an estimated mass only. Upward initial opening is a hard feasibility constraint; the optimizer automatically chooses the TAB-angle sign that initially raises the TAB. UCA edge and elevation objectives remain as previously defined. Tolerance robustness is reported separately.')\n"
        "        self.heading(p,'Lock coordinates of active topology');self.lock_vars={}\n"
        "        for k in 'ABCDEFG':\n"
        "            f=self.row(p);ttk.Label(f,text=k,width=5).pack(side='left')\n"
        "            for i,axis in enumerate(('Y','Z')):\n"
        "                v=tk.BooleanVar(value=self.c19['locks'].get(k,[False,False])[i]);self.lock_vars[k,i]=v;self.check(f,axis,v,lambda:None,'Lock active joint coordinate').pack(side='left')\n"
        "        f=self.row(p);self.button(f,'Start global search',self.start_opt,'Run selected topologies').pack(side='left');self.button(f,'Cancel',self.cancel_opt,'Cancel after current evaluation').pack(side='left');self.pause_btn=self.button(f,'Pause',self.pause_opt,'Pause between evaluations');self.pause_btn.pack(side='left');self.button(f,'Save inputs',self.save_opt_inputs,'Save optimizer controls').pack(side='left')\n"
        "        self.opt_status=tk.StringVar(value='Idle');ttk.Label(p,textvariable=self.opt_status,wraplength=440).pack(anchor='w');self.opt_progress=ttk.Progressbar(p,mode='determinate');self.opt_progress.pack(fill='x');self.opt_list=tk.Listbox(p,height=8,exportselection=False);self.opt_list.pack(fill='x');self.button(p,'Load selected result',self.load_opt,'Apply verified result').pack(anchor='w');self.button(p,'Save verified candidates',self.save_opt_results,'Add to design library').pack(anchor='w');self.button(p,'Compare / Pareto',self.comparison,'Open comparison').pack(anchor='w')\n"
        "    def save_opt_inputs(self):\n"
        "        c=copy.deepcopy(self.c19)\n"
        "        try:\n"
        "            for k,v in self.opt_fields.items():c[k]=float(v.get()) if k=='tol' else int(v.get())\n"
        "            c['weights']=[float(v.get()) for v in self.weight_vars];c['locks']={k:[self.lock_vars[k,i].get() for i in (0,1)] for k in 'ABCDEFG'}\n"
        "            if c['budget']<16 or c['seed']<0 or c['trials']<1 or not math.isfinite(c['tol']) or c['tol']<0 or not all(math.isfinite(v) and v>=0 for v in c['weights']) or sum(c['weights'])<=0:raise ValueError('Invalid budget, tolerance, seed or weights.')\n"
        "            self.c19=c;self.changed19();return True\n"
        "        except ValueError as e:self.status.set(str(e));return False\n"
        "    def start_opt(self):\n"
        "        if self._opt is not None:return self.opt_status.set('A run is active.')\n"
        "        if not self.save_opt_inputs():return\n"
        "        try:\n"
        "            from scipy.optimize import differential_evolution\n"
        "            geo=self.collision_geometry();c=copy.deepcopy(self.c19);s0=self.settings();modes=[m for m,v in self.opt_modes.items() if v.get()]\n"
        "            if not modes or 'TAB' not in geo or 'BAB' not in geo:raise ValueError('Select topologies and classify TAB/BAB first.')\n"
        "            if not c['calibrated'] and c['weights'][0]>0:raise ValueError('Confirm coordinate calibration or disable access weight before global search.')\n"
        "            allshape=unary_union([geo['TAB'],geo['BAB']]); bounds=allshape.bounds; interior=Polygon(c['interior']) if c.get('interior') else allshape.convex_hull; bands=role_regions(geo,s0);base=self.mechanism.serial() if self.mechanism else {};base_mode=self.mechanism.mode if self.mechanism else None\n"
        "            if interior.is_empty:raise ValueError('Empty design space.')\n"
        "            snap=self.snapshot();signature=self.signature();plane_settings={m:self.active_planes(m) for m in modes};pair_settings={m:self.active_pair_clearances(m) for m in modes}\n"
        "        except (ValueError,ImportError) as e:self.opt_status.set(str(e));return\n"
        "        self._results=[];self.opt_list.delete(0,'end');q=queue.Queue();cancel=threading.Event();pause=threading.Event();self._opt=(q,cancel,pause);self.opt_progress.configure(maximum=c['budget']*len(modes),value=0);self.opt_status.set('Searching…');self._opt_snapshot=(snap,signature);self._opt_settings=copy.deepcopy(s0)\n"
        "        def worker():\n"
        "            e=Engine19(geo);done=0;found=[];reject={};rng=np.random.default_rng(c['seed'])\n"
        "            def stopcheck():\n"
        "                while pause.is_set() and not cancel.is_set():cancel.wait(.1)\n"
        "                if cancel.is_set():raise InterruptedError()\n"
        "            try:\n"
        "                for mode in modes:\n"
        "                    stopcheck();s=dict(s0,mode19=mode,planes=plane_settings[mode],pair_clearances=pair_settings[mode],step=2.,lo=min(0,c['direction']*c['target']),hi=max(0,c['direction']*c['target']),auto_upward_direction=True);keys=JOINTS[mode];ground=ground_joint_keys(mode);carrier=set(carrier_edge(mode));bs=[];fixed={};free=[]\n"
        "                    for k in keys:\n"
        "                        reg=bands.get('BAB' if k in ground else 'TAB' if k in carrier else '',interior);x0,y0,x1,y1=reg.bounds\n"
        "                        for j,(a,b) in enumerate(((x0,x1),(y0,y1))):\n"
        "                            if mode==base_mode and c['locks'].get(k,[False,False])[j]:fixed[k,j]=base[k][j]\n"
        "                            else:free.append((k,j));bs.append((a,b))\n"
        "                    def decode(x):\n"
        "                        p={k:[0.,0.] for k in keys}\n"
        "                        for (k,j),v in fixed.items():p[k][j]=v\n"
        "                        for (k,j),v in zip(free,x):p[k][j]=float(v)\n"
        "                        return p\n"
        "                    leaders=[];local_count=0;phase_limit=max(12,int(c['budget']*.8))\n"
        "                    def objective(x):\n"
        "                        nonlocal done,local_count\n"
        "                        stopcheck()\n"
        "                        if local_count>=phase_limit:raise BudgetReached()\n"
        "                        local_count+=1;done+=1\n"
        "                        try:\n"
        "                            m=Mechanism(mode,decode(x));r=e.evaluate(m,s);b=r['best'];score=r['score19'];feasible=full_range_feasible(r)\n"
        "                            if feasible:\n"
        "                                leaders.append((score,m.serial(),r));leaders.sort(key=lambda t:t[0],reverse=True);del leaders[12:];cost=-score\n"
        "                            else:\n"
        "                                reason='Access' if r.get('access_failed') else 'Collision / reach';reject[reason]=reject.get(reason,0)+1;cost=100+(c['target']-b['safe'])+r['hits']*2-score*.1\n"
        "                        except (ValueError,ArithmeticError) as ex:\n"
        "                            reason=str(ex).split(':')[-1].strip();reject[reason]=reject.get(reason,0)+1;cost=500.\n"
        "                        if done%3==0 or done==1:q.put(('progress',done,mode,leaders[0][0] if leaders else None,dict(reject)))\n"
        "                        return cost\n"
        "                    # Seed existing design if compatible; differential evolution explores simultaneous joint changes.\n"
        "                    x0=[base[k][j] for k,j in free] if mode==base_mode else None\n"
        "                    if x0 is not None and any(not a<=v<=b for v,(a,b) in zip(x0,bs)):x0=None\n"
        "                    try:\n"
        "                        if not free:objective([])\n"
        "                        else:differential_evolution(objective,bs,maxiter=max(1,c['budget']//max(5,4*len(free))),popsize=4,seed=int(c['seed']),polish=False,x0=x0,init='latinhypercube',tol=0,atol=0)\n"
        "                    except BudgetReached:pass\n"
        "                    # Reserve remaining evaluations for simultaneous local perturbations.\n"
        "                    phase_limit=c['budget']\n"
        "                    while free and leaders and local_count<phase_limit:\n"
        "                        stopcheck();pbest=leaders[0][1];xb=np.array([pbest[k][j] for k,j in free]);frac=max(.005,.04*(phase_limit-local_count)/max(1,phase_limit*.2));delta=np.array([(b-a)*frac for a,b in bs]);trial=np.clip(xb+rng.normal(0,delta),[a for a,b in bs],[b for a,b in bs]);objective(trial)\n"
        "                    # Preserve unique candidates; finer scan only on leaders.\n"
        "                    seen=set()\n"
        "                    for _,p,_ in leaders:\n"
        "                        stopcheck();token=tuple(round(x,4) for k in keys for x in p[k]);\n"
        "                        if token in seen:continue\n"
        "                        seen.add(token);m=Mechanism(mode,p);v=e.evaluate(m,dict(s,step=min(.5,s0['step'])));\n"
        "                        if full_range_feasible(v):found.append((mode,p,v));q.put(('candidate',mode,p,v))\n"
        "                        if len(seen)>=5:break\n"
        "                q.put(('done',done,False))\n"
        "            except InterruptedError:q.put(('done',done,True))\n"
        "            except Exception as ex:q.put(('error',str(ex)))\n"
        "        threading.Thread(target=worker,daemon=True).start();self.root.after(100,self.poll_opt)\n"
        "    def poll_opt(self):\n"
        "        if not self._opt:return\n"
        "        q,cancel,pause=self._opt\n"
        "        try:\n"
        "            while True:\n"
        "                msg=q.get_nowait();kind=msg[0]\n"
        "                if kind=='progress':\n"
        "                    _,n,m,b,reject=msg;self.opt_progress['value']=n;top=sorted(reject.items(),key=lambda x:-x[1])[:3];self.opt_status.set(f'{m}: {n} evaluations | best '+('none' if b is None else f'{b:.2f}')+' | '+', '.join(f'{k}: {v}' for k,v in top))\n"
        "                elif kind=='candidate':\n"
        "                    _,m,p,r=msg;self._results.append((m,p,r));self._results.sort(key=lambda x:-x[2]['score19']);self.opt_list.delete(0,'end')\n"
        "                    for m,p,r in self._results:self.opt_list.insert('end',f'{m} | {r[\"score19\"]:.2f} | {r[\"best\"][\"safe\"]:.1f}° | sampled PASS')\n"
        "                elif kind in ('done','error'):\n"
        "                    self._opt=None;self.pause_btn.configure(text='Pause');self.opt_status.set(('Error: '+msg[1]) if kind=='error' else f'{\"Cancelled\" if msg[2] else \"Finished\"}: {msg[1]} evaluations; {len(self._results)} verified candidates.');return\n"
        "        except queue.Empty:pass\n"
        "        self.root.after(100,self.poll_opt)\n"
        "    def cancel_opt(self):\n"
        "        if self._opt:self._opt[1].set();self._opt[2].clear();self.opt_status.set('Cancelling…')\n"
        "    def pause_opt(self):\n"
        "        if not self._opt:return\n"
        "        p=self._opt[2]\n"
        "        if p.is_set():p.clear();self.pause_btn.configure(text='Pause')\n"
        "        else:p.set();self.pause_btn.configure(text='Resume');self.opt_status.set('Pausing after current evaluation…')\n"
        "    def load_opt(self):\n"
        "        i=self.opt_list.curselection()\n"
        "        if not i:return\n"
        "        if self.signature()!=self._opt_snapshot[1] or self.settings()!=self._opt_settings:return self.status.set('Project changed since search; restore original settings or rerun.')\n"
        "        mode,p,r=self._results[i[0]]\n"
        "        try:\n"
        "            self.mode.set(mode);self.install_mechanism(Mechanism(mode,p));self.lo.set(str(r['settings']['lo']));self.hi.set(str(r['settings']['hi']));self.step.set(str(r['settings']['step']));self.target.set(str(r['settings']['target']));self.status.set('Loaded verified candidate; run current scan.')\n"
        "        except ValueError as e:self.status.set(str(e))\n"
        "    def save_opt_results(self):\n"
        "        if not self._results:return\n"
        "        snap,sig=self._opt_snapshot\n"
        "        for mode,p,r in self._results:\n"
        "            name=f'Global {mode} {datetime.now().strftime(\"%H%M%S_%f\")}';self.designs.append(dict(name=name,mode=mode,points=p,metrics=r,signature=sig,shortlist=False,parent=None,geometry_snapshot=copy.deepcopy(snap)))\n"
        "        self.save_designs();self.update_library();self.status.set('Verified search results saved.')\n"
        "    def load_design(self):\n"
        "        i=self.chosen()\n"
        "        if i is None:return\n"
        "        d=self.designs[i];c=d.get('metrics',{}).get('settings',{}).get('v19');old=copy.deepcopy(self.c19)\n"
        "        if c:self.c19.update(upgrade32(copy.deepcopy(c),base=self.c19))\n"
        "        # Base restores topology and saved drawing coordinates.\n"
        "        self.mode.set(d['mode']);super().load_design()\n"
        "        if not self._candidate_load_ok:self.c19=old\n"
        "        self.sync_fields();self.apply_axes();self.refresh();self.update_joint_table()\n"
        "    def sync_fields(self):\n"
        "        if not self._v19ready:return\n"
        "        c=self.c19; a=c.get('inner') or ['',''];b=c.get('outer') or ['',''];mapping={**c,'oy':c['offset'][0],'oz':c['offset'][1],'sy':c['signs'][0],'sz':c['signs'][1],'iy':a[0],'iz':a[1],'oy2':b[0],'oz2':b[1]}\n"
        "        for k,v in self.fields19.items():v.set('' if mapping.get(k) is None else str(mapping[k]))\n"
        "        self.auto_side.set(c.get('auto_side',True));self.calibrated.set(c['calibrated']);self.hard_access.set(c['access_hard']);self.mount19.set(c['mount']);self.ignore19.set(c['ignore_cage_links']);self.ignore_ground19.set(c.get('ignore_ground_supports',True));self.update_regions();self.update_ribs()\n"
        "        if hasattr(self,'weight_vars'):\n"
        "            for w,v in zip(self.weight_vars,c['weights']):w.set(str(v))\n"
        "    def comparison_rows(self):\n"
        "        rows=[]\n"
        "        for i,d in enumerate(self.designs):\n"
        "            r=d['metrics'];v=r.get('v19_metrics',{});b=r['best'];s=r.get('settings',{});c=s.get('v19');common=lambda a:{k:v for k,v in a.items() if k not in ('mode19','planes','pair_clearances','step')}\n"
        "            state='LEGACY' if not c else 'STALE' if d['signature']!=self.signature() or common(s)!=common(self.settings_safe() or {}) or s.get('planes')!=self.active_planes(d['mode']) or s.get('pair_clearances')!=self.active_pair_clearances(d['mode']) else 'PASS' if full_range_feasible(r) else 'FAIL'\n"
        "            rows.append(dict(id=i,name=d['name'],type=d['mode'],status=state,score=r.get('score19'),opening=b['safe'],access=v.get('access'),access_shortfall=v.get('access_shortfall'),edge_z=v.get('edge_z'),tab_low_z=v.get('tab_low_z'),bab_rim_z=v.get('bab_rim_z'),elevation_shortfall=v.get('elevation_shortfall'),rib_clearance=v.get('rib_clearance'),gap=v.get('gap'),clear=r.get('clearance_margin'),trans=b.get('quality'),intrusion=v.get('intrusion'),spacing=v.get('spacing'),sweep=v.get('sweep'),width=v.get('width'),height=v.get('height'),min_link=v.get('min_link'),max_link=v.get('max_link'),length=v.get('length'),link_mass_kg=v.get('estimated_link_mass_kg'),initial_upward=v.get('initial_opening_upward'),initial_dz=v.get('initial_opening_dz'),first=(b.get('first') or {}).get('angle'),step=s.get('step')))\n"
        "        # Pareto only among comparable feasible designs; use saturated shortfalls.\n"
        "        eligible=[x for x in rows if x['status']=='PASS' and all(x[k] is not None for k in ('access_shortfall','elevation_shortfall','gap','clear','sweep'))]\n"
        "        for a in rows:\n"
        "            a['pareto']='—'\n"
        "            if a in eligible:\n"
        "                vec=lambda x:np.array([-x['access_shortfall'],-x['elevation_shortfall'],x['gap'],x['clear'],-x['sweep']]);va=vec(a);a['pareto']='Yes' if not any(np.all(vec(b)>=va) and np.any(vec(b)>va) for b in eligible) else 'No'\n"
        "        return rows\n"
        "    def comparison(self):\n"
        "        w=tk.Toplevel(self.root);w.title('V32.3 candidate comparison');w.geometry('1200x500');rows=self.comparison_rows();cols=['name','type','status','score','opening','access','access_shortfall','edge_z','tab_low_z','bab_rim_z','elevation_shortfall','rib_clearance','gap','clear','trans','intrusion','spacing','sweep','width','height','min_link','max_link','length','link_mass_kg','initial_upward','initial_dz','first','step','pareto'];names=['Name','Topology','Status','Score /100','Safe °','UCA margin 90° mm','Inboard shift mm','Edge Z mm','Lowest TAB Z mm','BAB rim Z mm','Lift needed mm','Rib min gap mm','Gap mm','Margin mm','Trans °','Cage mm','Joint mm','Hull mm²','Width mm','Height mm','Min link mm','Max link mm','Length mm','Estimated mass kg','Initial upward','Initial ΔZ mm','First fail °','Step °','Pareto'];frame=ttk.Frame(w);frame.pack(fill='both',expand=True);tree=ttk.Treeview(frame,columns=cols,show='headings');h=ttk.Scrollbar(frame,orient='horizontal',command=tree.xview);v=ttk.Scrollbar(frame,orient='vertical',command=tree.yview);tree.configure(xscrollcommand=h.set,yscrollcommand=v.set);h.pack(side='bottom',fill='x');v.pack(side='right',fill='y');tree.pack(fill='both',expand=True)\n"
        "        fmt=lambda x:'—' if x is None else f'{x:.2f}' if isinstance(x,(int,float)) else x\n"
        "        def render(k='score',rev=True):\n"
        "            tree.delete(*tree.get_children());valid=[r for r in rows if r[k] is not None];missing=[r for r in rows if r[k] is None];ordered=sorted(valid,key=lambda r:r[k],reverse=rev)+missing\n"
        "            for r in ordered:tree.insert('','end',iid=str(r['id']),values=[fmt(r[k]) for k in cols])\n"
        "            tree.heading(k,command=lambda:render(k,not rev))\n"
        "        for k,n in zip(cols,names):tree.heading(k,text=n,command=lambda k=k:render(k,False));tree.column(k,width=150 if k=='name' else 100,stretch=False)\n"
        "        render()\n"
        "        def load():\n"
        "            if tree.selection():self.table.selection_set(tree.selection()[0]);self.load_design()\n"
        "        ttk.Button(w,text='Load selected',command=load).pack(side='left');ttk.Button(w,text='Export CSV',command=self.export_designs).pack(side='left');ttk.Label(w,text='Pareto: access, elevation, gap, clearance and sweep; current settings only.').pack(side='left',padx=6)\n"
        "    def results_window(self):\n"
        "        if not self.mechanism:return self.status.set('Configure mechanism first.')\n"
        "        r=self.run_scan()\n"
        "        if not r:return\n"
        "        w=tk.Toplevel(self.root);w.title('Current mechanism results');tree=ttk.Treeview(w,columns=('metric','value'),show='headings',height=15);tree.heading('metric',text='Metric');tree.heading('value',text='Value');tree.column('metric',width=220);tree.column('value',width=220);tree.pack(fill='both',expand=True)\n"
        "        vals={'Sampled feasibility':full_range_feasible(r),'Safe opening °':r['best']['safe'],'Score':r['score19'],**r['v19_metrics']}\n"
        "        for k,v in vals.items():tree.insert('','end',values=(k,'Unavailable' if v is None else str(round(v,4)) if isinstance(v,float) else str(v)))\n"
        "        def tolerance():\n"
        "            if not self.save_opt_inputs():return\n"
        "            m=self.mechanism;s=self.settings();geo=self.collision_geometry();c=copy.deepcopy(self.c19);label.configure(text='Running tolerance samples…');q=queue.Queue()\n"
        "            def run():\n"
        "                rng=np.random.default_rng(c['seed']);e=Engine19(geo);passed=0;opens=[];clears=[];access=[]\n"
        "                for _ in range(c['trials']):\n"
        "                    p={k:(v+rng.uniform(-c['tol'],c['tol'],2)).tolist() for k,v in m.p.items()}\n"
        "                    try:\n"
        "                        r=e.evaluate(Mechanism(m.mode,p),s);passed+=int(full_range_feasible(r));opens.append(r['best']['safe']);\n"
        "                        if r['clearance_margin'] is not None:clears.append(r['clearance_margin'])\n"
        "                        if r['v19_metrics']['access'] is not None:access.append(r['v19_metrics']['access'])\n"
        "                    except ValueError:opens.append(0.)\n"
        "                q.put(f'{passed}/{c[\"trials\"]} pass | worst opening {min(opens):.2f}° | clearance {min(clears) if clears else \"n/a\"} | access {min(access) if access else \"n/a\"}')\n"
        "            def poll():\n"
        "                if not w.winfo_exists():return\n"
        "                try:label.configure(text=q.get_nowait())\n"
        "                except queue.Empty:w.after(150,poll)\n"
        "            threading.Thread(target=run,daemon=True).start();poll()\n"
        "        ttk.Button(w,text='Run tolerance study',command=tolerance).pack();label=ttk.Label(w,text='',wraplength=440);label.pack()\n"
        "    def export_designs(self):\n"
        "        if not self._v19ready:return super().export_designs()\n"
        "        rows=self.comparison_rows();path=self.export_file\n"
        "        try:\n"
        "            with path.open('w',newline='',encoding='utf-8') as f:\n"
        "                keys=list(rows[0]) if rows else ['name','type','status'];w=csv.DictWriter(f,fieldnames=keys+['vehicle_joints_YZ_mm','drawing_joints_mm','settings']);w.writeheader()\n"
        "                for r,d in zip(rows,self.designs):\n"
        "                    c=d['metrics'].get('settings',{}).get('v19',self.c19);w.writerow(dict(r,vehicle_joints_YZ_mm=json.dumps({k:vehicle(p,c).tolist() for k,p in d['points'].items()}),drawing_joints_mm=json.dumps(d['points']),settings=json.dumps(d['metrics']['settings'])))\n"
        "            self.status.set('Exported '+str(path));self.refresh_files()\n"
        "        except OSError as e:self.status.set(str(e))\n"
        "    def motion(self,e):\n"
        "        super().motion(e)\n"
        "        if self._v19ready and e.inaxes==self.ax and e.xdata is not None and not self.drag:\n"
        "            y,z=vehicle([e.xdata,e.ydata],self.c19);self.help.set(f'Vehicle Y {y:.2f} mm | Z {z:.2f} mm' + (' | origin not calibrated' if not self.c19['calibrated'] else ''))\n"
        "    def snapshot(self):\n"
        "        p=super().snapshot();p['v19_requirements']=copy.deepcopy(self.c19);return p\n"
        "    def apply_snapshot(self,p):\n"
        "        super().apply_snapshot(p)\n"
        "        if p.get('v19_requirements'):\n"
        "            self.c19.update(upgrade32(copy.deepcopy(p['v19_requirements']),base=self.c19));self.sync_fields();self.apply_axes();self.refresh()\n"
        "    def refresh_files(self):\n"
        "        super().refresh_files()\n"
        "        if hasattr(self,'file_text') and self._v19ready:\n"
        "            self.file_text.configure(state='normal');self.file_text.insert('end','\\nV32 requirements ['+('EXISTS' if self.config19.exists() else 'NOT SAVED YET')+']\\n'+str(self.config19.resolve())+'\\n');self.file_text.configure(state='disabled')\n"
        "    def scan_text(self,r):\n"
        "        txt=super().scan_text(r)\n"
        "        if r and 'v19_metrics' in r:\n"
        "            v=r['v19_metrics'];fmt=lambda x:'n/a' if x is None else f'{x:.2f}'\n"
        "            txt+=f\"\\nV32 score {fmt(r.get('score19'))} | access {fmt(v['access'])} mm | service gap {fmt(v['gap'])} mm | cage intrusion {fmt(v['intrusion'])} mm (projected envelope)\"\n"
        "            txt+=f\"\\nElevation at 90°: TAB low Z {fmt(v.get('tab_low_z'))} mm | BAB rim {fmt(v.get('bab_rim_z'))} mm | lift needed {fmt(v.get('elevation_shortfall'))} mm | rib minimum clearance {fmt(v.get('rib_clearance'))} mm\"\n"
        "            txt+=f\"\\nInitial opening: {'UPWARD' if v.get('initial_opening_upward') else 'FAIL'} | TAB ΔZ {fmt(v.get('initial_opening_dz'))} mm per 0.5° | angle sign {v.get('initial_opening_sign')} | estimated link mass {fmt(v.get('estimated_link_mass_kg'))} kg\"\n"
        "            if r.get('access_failed'):txt+=' | ACCESS FAIL'\n"
        "            if r.get('target_failed'):txt+=' | TARGET FAIL'\n"
        "        return txt\n"
        "    def close_viewer(self):self.cancel_opt();self.stop_play();super().close_viewer()\n"
        "\n"
        "class ViewerV20(ViewerV19):\n"
        "    \"\"\"Usability revision: same solver, a single operating range, guided setup.\"\"\"\n"
        "    def __init__(self,root,folder=None):\n"
        "        super().__init__(root,folder)\n"
        "        root.title('Blue Sky Solar | TAB hinge V30 — full-size geometry')\n"
        "        # The old V19 app appended two extra rows; replace those with the compact tools.\n"
        "        for w in self.global_plot_panel.winfo_children():\n"
        "            if w not in self.compact_widgets:w.destroy()\n"
        "        self.play_button=self.compact_play\n"
        "        self.show19.set(False);self.show_boundary.set(False);self.play_safe.set(False)\n"
        "        # Eliminate duplicate fit control in the footer.\n"
        "        for child in root.winfo_children():\n"
        "            if isinstance(child,ttk.Frame):\n"
        "                for w in child.winfo_children():\n"
        "                    if isinstance(w,ttk.Button) and w.cget('text')=='Fit visible geometry':w.pack_forget()\n"
        "        self.show_uca=tk.BooleanVar(value=True)\n"
        "        self.ax.get_legend().set_visible(False);self.fig.subplots_adjust(left=.12,right=.97,bottom=.12,top=.96)\n"
        "        self.sync_motion();self.sync_fields()\n"
        "        # Retain existing tabs and actions, but move advanced tools out of the normal route.\n"
        "        self.req_id=next(t for t in self.tabs.tabs() if self.tabs.tab(t,'text')=='Requirements')\n"
        "        self.opt_id=next(t for t in self.tabs.tabs() if self.tabs.tab(t,'text')=='Optimizer')\n"
        "        self.files_id=next(t for t in self.tabs.tabs() if self.tabs.tab(t,'text')=='Files / Rec.')\n"
        "        self.route=[self.tab_ids['geo'],self.req_id,self.tab_ids['mech'],self.tab_ids['analysis'],self.tab_ids['library']]\n"
        "        for i,(t,n) in enumerate(zip(self.route,['Geometry','Setup','Mechanism','Check','Designs'])):\n"
        "            self.tabs.insert(i,t);self.tabs.tab(t,text=f'{i+1} {n}')\n"
        "        self.tabs.hide(self.tab_ids['effort']);self.tabs.hide(self.opt_id);self.tabs.hide(self.files_id)\n"
        "        side=self.tabs.master;guide=ttk.Frame(side,padding=(6,5));guide.pack(fill='x',before=self.tabs)\n"
        "        self.guide_title=tk.StringVar();self.guide_text=tk.StringVar();ttk.Label(guide,textvariable=self.guide_title,font=('Segoe UI',11,'bold')).pack(anchor='w');ttk.Label(guide,textvariable=self.guide_text,wraplength=430,justify='left').pack(anchor='w',pady=(2,4))\n"
        "        f=self.row(guide);self.button(f,'Back',lambda:self.navigate(-1),'Previous design step').pack(side='left');self.next_btn=self.button(f,'Next',lambda:self.navigate(1),'Next design step');self.next_btn.pack(side='right');self.button(f,'More…',self.advanced_menu,'Files, recording and legacy advanced tools').pack(side='right',padx=4)\n"
        "        self.tabs.bind('<<NotebookTabChanged>>',lambda e:self.update_guide(),add='+')\n"
        "        # Remove duplicates and excessive prose from legacy mechanism/geometry/library tabs.\n"
        "        self.prune(self.mech,('Snap to aerobody','Drag joints (closed pose only)','Show links and joints','Configure collision planes','Ground pivots are square markers','Link dimensions [mm]:'))\n"
        "        self.prune(self.geo,('Show all','Hide all','Configure collision planes','Mark as closed','Visible'))\n"
        "        self.prune(self.library,('Snap optimized point','Minimum clearance [mm]','Refinement rejects every trial','Ranking is screening only'))\n"
        "        # Keep region/preset functions accessible in Setup, not duplicated on geometry/mechanism pages.\n"
        "        self.move_legacy_boundaries()\n"
        "        for child in self.mech.winfo_children():\n"
        "            if isinstance(child,ttk.Label) and str(child.cget('textvariable'))==str(self.lengths):child.pack_forget()\n"
        "        self.joint_table.configure(height=len(JOINTS[self.mode.get()]));self.refresh();self.update_guide()\n"
        "        if self.mechanism is None:self.tabs.select(self.route[0])\n"
        "        else:self.tabs.select(self.route[2])\n"
        "    def prune(self,parent,prefixes):\n"
        "        for w in parent.winfo_children():\n"
        "            try:label=str(w.cget('text'))\n"
        "            except tk.TclError:label=''\n"
        "            if any(label.startswith(x) for x in prefixes):w.pack_forget();continue\n"
        "            if isinstance(w,ttk.Frame):\n"
        "                self.prune(w,prefixes)\n"
        "                if not any(c.winfo_manager() for c in w.winfo_children()):w.pack_forget()\n"
        "    def move_legacy_boundaries(self):\n"
        "        # Tk widgets cannot be reparented; hide duplicated legacy sections and recreate one setup section.\n"
        "        for parent in (self.geo,self.mech):\n"
        "            hidden=False\n"
        "            for w in parent.winfo_children():\n"
        "                if isinstance(w,ttk.Label):\n"
        "                    txt=str(w.cget('text'))\n"
        "                    if 'Closed mounting region' in txt:hidden=True\n"
        "                    if 'Reusable geometry presets' in txt:hidden=False\n"
        "                if hidden:w.pack_forget()\n"
        "        legacy=ttk.Frame(self.setup_pages,padding=6);self.setup_pages.add(legacy,text='Legacy');self.build_boundary_controls(legacy,'Legacy placement polygons')\n"
        "        self.build_boundary_preset_controls(legacy)\n"
        "        # Legacy polygon picking was tied to two tabs. The setup page is now also allowed.\n"
        "    def build_global_drive(self,parent):\n"
        "        self.compact_widgets=[]\n"
        "        f=self.row(parent);self.compact_widgets.append(f)\n"
        "        self.compact_play=self.button(f,'Play',lambda:self.toggle_play(),'Play or pause the current mechanism');self.compact_play.pack(side='left')\n"
        "        for label,cmd,tip in [('Reset 0°',self.reset,'Return to closed position'),('Open',self.open_pose,'Go to operating endpoint'),('Manual…',self.manual_tools,'Enter a TAB angle or open free-motion controls'),('Motion settings…',self.motion_settings,'Single opening range for slider, scan and playback')]:self.button(f,label,cmd,tip).pack(side='left',padx=2)\n"
        "        self.wrap_control_row(f)\n"
        "        self.input_widget=self.slider(parent,'TAB angle [°]',self.angle,*self.manual_limits);self.compact_widgets.append(self.input_widget.master)\n"
        "        f=self.row(parent);self.compact_widgets.append(f)\n"
        "        for label,cmd,tip in [('Measure',self.start_measure,'Pick two points'),('Clear measures',self.clear_measure,'Remove measurements'),('Fit',self.fit,'Fit visible geometry'),('Display…',self.display_tools,'Show labels, links, paths and regions'),('Playback…',self.playback_tools,'Speed, loop and safe-only mode')]:self.button(f,label,cmd,tip).pack(side='left',padx=2)\n"
        "        self.wrap_control_row(f)\n"
        "        self.compact_status=tk.StringVar(value='');f=self.row(parent);self.compact_widgets.append(f);ttk.Label(f,textvariable=self.compact_status,wraplength=570).pack(anchor='w')\n"
        "    def sync_motion(self):\n"
        "        end=float(self.c19['direction'])*float(self.c19['target']);lo,hi=min(0,end),max(0,end)\n"
        "        self.c19['max_angle']=self.c19['target'];self.lo.set(str(lo));self.hi.set(str(hi));self.target.set(str(abs(end)))\n"
        "        self.manual_limits=(lo,hi);self.drive_lo.set(str(lo));self.drive_hi.set(str(hi));self.input_widget.configure(from_=lo,to=hi);self.angle.set(float(np.clip(self.angle.get(),lo,hi)))\n"
        "        self.drive_limit_label.set(f'Operating range: {lo:g}° to {hi:g}°')\n"
        "        if hasattr(self,'fields19'):\n"
        "            for k in ('target','max_angle','direction'):self.fields19[k].set(str(self.c19[k]))\n"
        "    def motion_settings(self):\n"
        "        w=tk.Toplevel(self.root);w.title('Motion settings');w.transient(self.root)\n"
        "        self.note(w,'One operating path: closed (0°) to the chosen opening angle. This controls the slider, playback and collision scan.')\n"
        "        angle=tk.StringVar(value=str(self.c19['target']));direction=tk.StringVar(value='CCW' if self.c19['direction']>0 else 'CW');step=tk.StringVar(value=self.step.get())\n"
        "        for label,var in [('Opening angle [°]',angle),('Scan step [°]',step)]:\n"
        "            f=self.row(w);ttk.Label(f,text=label,width=22).pack(side='left');ttk.Entry(f,textvariable=var,width=10).pack(side='left')\n"
        "        f=self.row(w);ttk.Label(f,text='Opening direction',width=22).pack(side='left');ttk.Combobox(f,textvariable=direction,values=['CCW','CW'],state='readonly',width=9).pack(side='left')\n"
        "        self.note(w,'Direction is measured in the internal drawing; flipping an axis reverses its apparent rotation.')\n"
        "        def apply():\n"
        "            try:\n"
        "                a,h=float(angle.get()),float(step.get())\n"
        "                if not 0<a<=180 or not .1<=h<=10:raise ValueError('Angle: 0–180°; scan step: 0.1–10°.')\n"
        "                if self.c19.get('access_hard') and a<90:raise ValueError('Disable the hard 90° access constraint before selecting a smaller opening.')\n"
        "                self.c19.update(target=a,max_angle=a,direction=1 if direction.get()=='CCW' else -1);self.step.set(str(h));self.sync_motion();self.changed19();self.update_traces();w.destroy();self.status.set('Motion settings applied; run a fresh scan.')\n"
        "            except ValueError as e:messagebox.showerror('Invalid range',str(e),parent=w)\n"
        "        ttk.Button(w,text='Apply',command=apply).pack(pady=8)\n"
        "    def edit_drive_limits(self):self.motion_settings()\n"
        "    def edit_scan_range(self):self.motion_settings()\n"
        "    def open_pose(self):\n"
        "        self.stop_play()\n"
        "        if self.mechanism:self.edit.set(False);self.drive.set('Mechanism');super().open_pose()\n"
        "        else:self.status.set('Create a mechanism first.')\n"
        "    def reset(self):\n"
        "        self.stop_play();super().reset()\n"
        "    def build_analysis(self):\n"
        "        p=self.analysis;self.heading(p,'Validate the opening path');self.note(p,'Run a collision scan before saving a candidate. Use First failure to inspect the limiting pose. All distances below are full-size mm.')\n"
        "        f=self.row(p);self.button(f,'Run scan',self.run_scan,'Evaluate the operating range').pack(side='left');self.button(f,'First failure',self.jump_failure,'Inspect first failing pose').pack(side='left',padx=4);self.button(f,'Clear scan',self.invalidate,'Clear results without deleting geometry').pack(side='left')\n"
        "        self.heading(p,'Collision settings')\n"
        "        for label,var in [('Global default clearance [mm]',self.threshold),('Link half-width [mm]',self.link_half_width),('Obstacle half-width [mm]',self.obstacle_half_width),('Joint relief [mm]',self.joint_relief_radius)]:\n"
        "            f=self.row(p);ttk.Label(f,text=label,width=27).pack(side='left');ttk.Entry(f,textvariable=var,width=9).pack(side='left')\n"
        "        self.note(p,'Global default clearance is 25.4 mm (1 in). Pair overrides replace it and can be lower or higher. All reported gaps are surface-to-surface between the configured envelopes. Link half-width buffers link centre-lines by half the member thickness; obstacle half-width buffers imported obstacle/TAB outlines. Leave a width at 0 when the CAD curve already represents the physical surface. Joint relief is a local pin allowance only; centreline crossings still fail. Ground-mounted links ignore chassis/internal supports by default. A zero pair clearance still rejects physical intersection. Roll cage keeps its separate 20 mm grace envelope; pivot spacing remains a separate setting.')\n"
        "        f=self.row(p);self.button(f,'Pair clearances…',self.edit_pair_clearances,'Override clearance rules').pack(side='left');self.button(f,'Apply',self.settings_changed,'Validate settings').pack(side='left',padx=4)\n"
        "        self.check(p,'Include unassigned curves',self.unassigned,self.settings_changed,'Include geometry not classified yet').pack(anchor='w');self.check(p,'Allow closed TAB/BAB seam',self.seam,self.settings_changed,'Closed contact only').pack(anchor='w')\n"
        "        f=self.row(p);self.button(f,'Mark as closed',self.mark_closed,'Accept existing closed contacts').pack(side='left');self.button(f,'Clear allowance',self.clear_closed,'Remove closed contact allowance').pack(side='left',padx=3)\n"
        "        self.heading(p,'Scan results');self.scan_summary=tk.StringVar(value='Not scanned');ttk.Label(p,textvariable=self.scan_summary,font=('Segoe UI',10,'bold'),wraplength=420).pack(anchor='w')\n"
        "        self.scan_table=ttk.Treeview(p,columns=('metric','value'),show='headings',height=13);self.scan_table.heading('metric',text='Metric');self.scan_table.heading('value',text='Result');self.scan_table.column('metric',width=160);self.scan_table.column('value',width=190);self.scan_table.pack(fill='x',pady=4)\n"
        "        self.button(p,'Detailed diagnostics…',self.diagnostics_window,'Inspect full scan details and critical pairs').pack(anchor='w')\n"
        "    def display_tools(self):\n"
        "        w=tk.Toplevel(self.root);w.title('Display & inspection');w.transient(self.root)\n"
        "        for label,var,cmd in [('Links',self.show_links,self.refresh),('Live collision check',self.live,self.refresh),('UCA reference',self.show_uca,self.refresh),('Interior / TAB attachment / plane regions',self.show19,self.refresh),('Legacy boundaries',self.show_boundary,self.refresh),('Failed samples',self.show_fail_samples,self.refresh)]:self.check(w,label,var,cmd,label).pack(anchor='w',padx=8)\n"
        "        self.button(w,'Bodies / legend…',self.open_body_visibility,'Show or hide geometry and legend').pack(anchor='w',padx=8)\n"
        "        self.heading(w,'Paths')\n"
        "        for key,v in self.trace.items():self.check(w,key,v,self.update_traces,'Show sampled path').pack(anchor='w',padx=8)\n"
        "        f=self.row(w);self.button(f,'Clear paths',self.hide_paths,'Hide paths only').pack(side='left');self.button(f,'Pick TAB endpoints',lambda:(self.tabs.select(self.tab_ids['analysis']),self.start_track()),'Pick two points on TAB').pack(side='left');self.button(f,'Auto endpoints',self.auto_track,'Reset endpoints').pack(side='left')\n"
        "        self.button(w,'Undo last measurement',self.undo_measure,'Remove most recent measurement').pack(anchor='w',padx=8,pady=4)\n"
        "        return w\n"
        "    def playback_tools(self):\n"
        "        w=tk.Toplevel(self.root);w.title('Playback settings');w.transient(self.root);f=self.row(w);ttk.Label(f,text='Speed [°/s]').pack(side='left');ttk.Entry(f,textvariable=self.play_speed,width=7).pack(side='left')\n"
        "        self.check(w,'Loop open / close',self.play_loop,lambda:None,'Repeat motion').pack(anchor='w');self.check(w,'Validated safe range only',self.play_safe,lambda:None,'Requires a fresh scan').pack(anchor='w');self.note(w,'Normal preview stops on a detected live collision or unreachable pose; it is not a validated scan.')\n"
        "    def advanced_menu(self):\n"
        "        menu=tk.Menu(self.root,tearoff=False)\n"
        "        for label,t in [('Files and recording',self.files_id),('Legacy effort tools',self.tab_ids['effort']),('Existing V19 optimizer (unchanged)',self.opt_id)]:menu.add_command(label=label,command=lambda t=t:(self.tabs.add(t),self.tabs.select(t)))\n"
        "        menu.add_command(label='Expanded comparison',command=self.comparison);menu.tk_popup(self.root.winfo_pointerx(),self.root.winfo_pointery())\n"
        "    def navigate(self,d):\n"
        "        t=self.tabs.select();i=self.route.index(t) if t in self.route else 0\n"
        "        if d>0 and i==0 and not all(any(self.assignment[k]==g for k in self.curves) for g in ('TAB','BAB')):return self.status.set('Assign at least one TAB and BAB curve before continuing.')\n"
        "        if d>0 and i==1 and not self.apply19():return\n"
        "        if d>0 and i==2 and not self.mechanism:return self.status.set('Create or load a mechanism before checking motion.')\n"
        "        if d>0 and i==3 and not self.scan_result:return self.status.set('Run a scan before moving to candidate comparison.')\n"
        "        self.tabs.select(self.route[max(0,min(len(self.route)-1,i+d))])\n"
        "    def update_guide(self):\n"
        "        if not hasattr(self,'guide_title'):return\n"
        "        t=self.tabs.select();i=self.route.index(t) if t in self.route else -1\n"
        "        hints=[('Classify the section','Load a preset or assign the TAB and BAB curves. Keep other geometry separate.'),('Set the design requirements','Verify vehicle origin, confirm clevises, then define mounting regions and exclusions. Apply before creating the hinge.'),('Create a mechanism','Choose a topology, pick the closed-position joints, then drag to refine. Use Motion settings below the graph.'),('Check the motion','Run a scan, inspect the first failure, then adjust joints or constraints. A clear current pose does not validate the path.'),('Compare and save','Save promising candidates and open the expanded comparison. Rescan outdated designs.')]\n"
        "        if i<0:self.guide_title.set('Advanced tools');self.guide_text.set('Return to any numbered step to continue.');self.next_btn.configure(state='disabled');return\n"
        "        self.guide_title.set(f'Step {i+1} of 5 — {hints[i][0]}');self.guide_text.set(hints[i][1]);self.next_btn.configure(state='disabled' if i==4 else 'normal')\n"
        "    def tab_changed(self,*a):\n"
        "        super().tab_changed(*a);self.update_guide()\n"
        "        if hasattr(self,'route') and self.tabs.select() in self.route:\n"
        "            for t in (self.tab_ids['effort'],self.opt_id,self.files_id):\n"
        "                if self.tabs.tab(t,'state')!='hidden':self.tabs.hide(t)\n"
        "    def update_joint_table(self):\n"
        "        super().update_joint_table()\n"
        "        if hasattr(self,'joint_table'):self.joint_table.configure(height=len(JOINTS[self.mode.get()]))\n"
        "    def refresh(self,*a):\n"
        "        super().refresh(*a)\n"
        "        if not self._v19ready:return\n"
        "        c=hinge_side_config(self.c19,self.mechanism)\n"
        "        if hasattr(self,'uca_side_text'):self.uca_side_text.set('Active UCA: '+('left (+Y)' if c['side']>0 else 'right (−Y)')+(' — verify origin' if not c['calibrated'] else ''))\n"
        "        if hasattr(self,'compact_status'):\n"
        "            self.compact_status.set(self.compact_pose.get()+' | '+self.quick_collision.get()+(' | '+self.rib_contact.get() if hasattr(self,'rib_contact') and any(r.get('enabled',True) for r in self.c19.get('ribs',[])) else ''))\n"
        "        self.update_scan_summary()\n"
        "    def load_design(self):\n"
        "        self._candidate_load_ok=False\n"
        "        super().load_design()\n"
        "        if not self._candidate_load_ok:return\n"
        "        self.sync_motion();self.invalidate();self.update_traces();self.refresh()\n"
        "        self.save_state();self.status.set('Loaded '+self.active_design+' — run a fresh scan before comparing.')\n"
        "    def apply_snapshot(self,p):\n"
        "        super().apply_snapshot(p);self.sync_motion();self.invalidate();self.refresh()\n"
        "    def manual_tools(self):\n"
        "        w=tk.Toplevel(self.root);w.title('Manual angle / free motion');w.transient(self.root)\n"
        "        v=tk.StringVar(value=f'{self.angle.get():g}');f=self.row(w);ttk.Label(f,text='TAB angle [°]').pack(side='left');ttk.Entry(f,textvariable=v,width=10).pack(side='left')\n"
        "        def go():\n"
        "            try:\n"
        "                a=float(v.get())\n"
        "                if not self.mechanism or not self.manual_limits[0]<=a<=self.manual_limits[1]:raise ValueError('Create a mechanism and enter an angle inside the operating range.')\n"
        "                if self.mechanism.solve_tab(a) is None:raise ValueError('This angle is not reachable on the closed-connected branch.')\n"
        "                self.stop_play();self.edit.set(False);self.drive.set('Mechanism');self.angle.set(a);self.refresh();w.destroy()\n"
        "            except ValueError as e:messagebox.showerror('Angle',str(e),parent=w)\n"
        "        self.button(w,'Go to angle',go,'Set exact mechanism angle').pack(anchor='w',padx=6)\n"
        "        self.button(w,'Free TAB translation / rotation…',lambda:(w.destroy(),self.open_manual_axes()),'Independent motion preview').pack(anchor='w',padx=6,pady=4)\n"
        "        self.button(w,'Return to mechanism',lambda:(w.destroy(),self.set_drive('Mechanism')),'Resume mechanism driving').pack(anchor='w',padx=6,pady=4)\n"
        "    def draw19(self,key):\n"
        "        self.show19.set(True);super().draw19(key)\n"
        "    def auto_interior(self):\n"
        "        super().auto_interior();self.show19.set(True);self.refresh()\n"
        "    def apply19(self):\n"
        "        ok=super().apply19()\n"
        "        if ok and self.c19.get('mount'):self.show19.set(True);self.refresh()\n"
        "        return ok\n"
        "    def invalidate(self):\n"
        "        super().invalidate();self.update_scan_summary()\n"
        "    def update_scan_summary(self):\n"
        "        if not hasattr(self,'scan_table'):return\n"
        "        r=self.scan_result\n"
        "        if getattr(self,'_summary_result',object()) is r:return\n"
        "        self._summary_result=r\n"
        "        if not r:\n"
        "            self.scan_summary.set('Not scanned / results outdated');vals=[]\n"
        "        else:\n"
        "            b=r['best'];m=r.get('v19_metrics',{});fails=[x['first'] for x in r['branches'] if x.get('first')];first=min(fails,key=lambda x:abs(x['angle'])) if fails else None\n"
        "            self.scan_summary.set('PASS — sampled motion' if full_range_feasible(r) else 'FAIL / incomplete motion')\n"
        "            fmt=lambda x,unit:'Unavailable' if x is None else f'{x:.2f} {unit}'\n"
        "            vals=[('Safe opening',fmt(b.get('safe'),'°')),('First collision',fmt(first['angle'],'°') if first else 'None sampled'),('Clearance margin',fmt(r.get('clearance_margin'),'mm')),('UCA margin at 90°',fmt(m.get('access'),'mm')),('Inboard shift needed',fmt(m.get('access_shortfall'),'mm')),('TAB seam edge Z at 90°',fmt(m.get('edge_z'),'mm')),('Lowest TAB Z at 90°',fmt(m.get('tab_low_z'),'mm')),('BAB rim Z',fmt(m.get('bab_rim_z'),'mm')),('Additional lift needed',fmt(m.get('elevation_shortfall'),'mm')),('Rib minimum clearance',fmt(m.get('rib_clearance'),'mm')),('Service gap',fmt(m.get('gap'),'mm')),('Cage intrusion',fmt(m.get('intrusion'),'mm')),('Transmission angle',fmt(b.get('quality'),'°'))]\n"
        "        self.scan_table.delete(*self.scan_table.get_children())\n"
        "        for item in vals:self.scan_table.insert('','end',values=item)\n"
        "    def diagnostics_window(self):\n"
        "        w=tk.Toplevel(self.root);w.title('Detailed collision diagnostics');w.geometry('680x460');t=tk.Text(w,wrap='word');t.pack(fill='both',expand=True);t.insert('end',self.collision_label.get());t.configure(state='disabled')\n"
        "    def jump_failure(self):\n"
        "        if not self.scan_result:return self.status.set('Run a current scan first.')\n"
        "        if self.scan_result['settings']!=self.settings_safe():return self.status.set('Settings changed. Run a new scan.')\n"
        "        if not any(b.get('first') for b in self.scan_result['branches']):\n"
        "            stopped=[b for b in self.scan_result['branches'] if b.get('stopped')]\n"
        "            if stopped:\n"
        "                b=min(stopped,key=lambda b:abs(b['reach']));self.stop_play();self.drive.set('Mechanism');self.edit.set(False);self.angle.set(b['reach']);self.refresh();return self.status.set(f'Closure/reversal limit after {b[\"reach\"]:.2f}°; showing last reachable sampled pose.')\n"
        "        self.stop_play();super().jump_failure()\n"
        "\n"
        "\n"
        "def prepare_v21(folder):\n"
        "    \"\"\"Migrate local drawing-space data; preserve real-mm design requirements.\"\"\"\n"
        "    folder=Path(folder); h=hashlib.sha256((folder/'TAB_Hinge_Section.csv').read_bytes()).hexdigest()\n"
        "    def read(p):return json.loads(p.read_text(encoding='utf-8'))\n"
        "    def put(name,obj):\n"
        "        p=folder/name\n"
        "        if not p.exists():App.write_json(p,obj)\n"
        "    def scale_points(p,f):return (np.asarray(p,float)*f).tolist() if p is not None else None\n"
        "    def req(c,f):\n"
        "        c=copy.deepcopy(c)\n"
        "        c['offset']=[0.,BAB_GROUND_CLEARANCE];c['calibrated']=False;c['access_hard']=False\n"
        "        for k in ('interior','cage_envelope'):\n"
        "            if k in c:c[k]=scale_points(c[k],f)\n"
        "        for r in c.get('regions',[]):r['points']=scale_points(r['points'],f)\n"
        "        return c\n"
        "    def local(o,f):\n"
        "        o=copy.deepcopy(o)\n"
        "        for k in ('boundary','exclusion','pivot','track_points','fourbar','origin_csv_mm'):\n"
        "            if k in o:o[k]=scale_points(o[k],f)\n"
        "        if o.get('mechanism'):o['mechanism']['points']={k:scale_points(v,f) for k,v in o['mechanism']['points'].items()}\n"
        "        if 'v19_requirements' in o:o['v19_requirements']=req(o['v19_requirements'],f)\n"
        "        if 'effort_inputs' in o:\n"
        "            for i in (1,2):\n"
        "                if len(o['effort_inputs'])>i and o['effort_inputs'][i]:o['effort_inputs'][i]=str(float(o['effort_inputs'][i])*f)\n"
        "        o.update(scale=SCALE,closed_groups=[],closed_signature=None)\n"
        "        return o\n"
        "    old=None; ver=None\n"
        "    for v in ('20','19','18','17','16','15','14','13','12','11','10','9','8','7_1','7'):\n"
        "        p=folder/f'TAB_Hinge_Groups_V{v}.json'\n"
        "        if p.exists():\n"
        "            q=read(p)\n"
        "            if q.get('geometry_hash')==h and float(q.get('scale',0))>0:old=q;ver=v;break\n"
        "    f=SCALE/float(old['scale']) if old else SCALE\n"
        "    if old:\n"
        "        put('TAB_Hinge_Groups_V21.json',local(old,f))\n"
        "        config=folder/f'TAB_Hinge_V{ver}_Settings.json'\n"
        "        if config.exists():put('TAB_Hinge_V21_Settings.json',req(read(config),f))\n"
        "    for kind in ('Geometry','Boundary'):\n"
        "        p=folder/f'TAB_Hinge_{kind}_Presets.json'\n"
        "        if p.exists():\n"
        "            presets={k:local(v,SCALE/float(v['scale'])) for k,v in read(p).get('presets',{}).items() if v.get('geometry_hash')==h and float(v.get('scale',0))>0}\n"
        "            put(f'TAB_Hinge_{kind}_Presets_V21.json',{'presets':presets})\n"
        "    # Candidate files without an exact source snapshot are kept in the original library only.\n"
        "    if old:\n"
        "        p=folder/f'TAB_Hinge_Designs_V{ver}.json'\n"
        "        if p.exists():\n"
        "            ds=[]\n"
        "            for d in read(p).get('designs',[]):\n"
        "                snap=d.get('geometry_snapshot')\n"
        "                if not snap or snap.get('geometry_hash')!=h or float(snap.get('scale',0))<=0:continue\n"
        "                ratio=SCALE/float(snap['scale']);d=copy.deepcopy(d);d['points']={k:scale_points(v,ratio) for k,v in d['points'].items()};d['geometry_snapshot']=local(snap,ratio)\n"
        "                st=d['metrics']['settings']\n"
        "                for k in ('boundary','exclusion'):\n"
        "                    if k in st:st[k]=scale_points(st[k],ratio)\n"
        "                if st.get('v19'):st['v19']=req(st['v19'],ratio)\n"
        "                st['closed_groups']=[];d['signature']='SCALE_CHANGED_RESCAN';d['name']+=' [rescan after scaling]';ds.append(d)\n"
        "            put('TAB_Hinge_Designs_V21.json',{'designs':ds})\n"
        "\n"
        "class ViewerV21(ViewerV20):\n"
        "    def __init__(self,root,folder=None):\n"
        "        folder=Path(folder or Path(__file__).resolve().parent)\n"
        "        prepare_v21(folder)\n"
        "        super().__init__(root,folder)\n"
        "        self.fit()\n"
        "        self.status.set('Full-size preview ×2, BAB floor +77 mm. Verify CATIA scale and origin in Setup before using suspension metrics.')\n"
        "\n"
        "\n"
        "\n"
        "def prepare_v22(folder):\n"
        "    folder=Path(folder);prepare_v21(folder)\n"
        "    def fix_config(c):\n"
        "        if not isinstance(c,dict):return c\n"
        "        c['access_model']='hinge-edge-90-v22'\n"
        "        if not c.get('calibrated') or abs(float(c.get('offset',[0,0])[1]))<1e-8:\n"
        "            c['offset']=[float(c.get('offset',[0,0])[0]),BAB_GROUND_CLEARANCE];c['signs'][1]=1;c['calibrated']=False;c['access_hard']=False\n"
        "        return c\n"
        "    def fix_snapshot(o):\n"
        "        if isinstance(o.get('v19_requirements'),dict):\n"
        "            c=fix_config(o['v19_requirements'])\n"
        "            if not c.get('interior') and o.get('boundary') and o.get('restrict'):c['interior']=o['boundary'];c['mount']=True\n"
        "        if 'scan_ui' in o:o['scan_ui']['snap_refine']=False\n"
        "        return o\n"
        "    pairs=[('TAB_Hinge_Groups_V21.json','TAB_Hinge_Groups_V22.json'),('TAB_Hinge_V21_Settings.json','TAB_Hinge_V22_Settings.json'),('TAB_Hinge_Designs_V21.json','TAB_Hinge_Designs_V22.json'),('TAB_Hinge_Geometry_Presets_V21.json','TAB_Hinge_Geometry_Presets_V22.json'),('TAB_Hinge_Boundary_Presets_V21.json','TAB_Hinge_Boundary_Presets_V22.json')]\n"
        "    for old,new in pairs:\n"
        "        a,b=folder/old,folder/new\n"
        "        if not a.exists() or b.exists():continue\n"
        "        o=json.loads(a.read_text(encoding='utf-8'))\n"
        "        if 'Settings' in old:fix_config(o)\n"
        "        elif 'Designs' in old:\n"
        "            for d in o.get('designs',[]):\n"
        "                d['signature']='V22_RESCAN_REQUIRED'\n"
        "                if d.get('geometry_snapshot'):fix_snapshot(d['geometry_snapshot'])\n"
        "                st=d.get('metrics',{}).get('settings',{})\n"
        "                if st.get('v19'):fix_config(st['v19'])\n"
        "                d.get('metrics',{}).pop('score19',None)\n"
        "                v=d.get('metrics',{}).get('v19_metrics',{});v.update(access=None,access_shortfall=None,edge_z=None)\n"
        "        elif 'Presets' in old:\n"
        "            for item in o.get('presets',{}).values():fix_snapshot(item)\n"
        "        else:fix_snapshot(o)\n"
        "        App.write_json(b,o)\n"
        "\n"
        "class ViewerV22(ViewerV20):\n"
        "    def __init__(self,root,folder=None):\n"
        "        folder=Path(folder or Path(__file__).resolve().parent);prepare_v22(folder)\n"
        "        super().__init__(root,folder)\n"
        "        self.snap.set(False);self.snap_refine.set(False)\n"
        "        for row in self.library.winfo_children():\n"
        "            if isinstance(row,ttk.Frame) and any(isinstance(w,ttk.Label) and str(w.cget('text')).startswith('Global default clearance [mm]') for w in row.winfo_children()):row.pack_forget()\n"
        "        if not self.c19.get('interior') and self.boundary and self.restrict.get():\n"
        "            self.c19.update(interior=copy.deepcopy(self.boundary),mount=True);self.sync_fields()\n"
        "        # Existing V21 offsets may put the floor at zero. Use the classified BAB floor if the nominal datum is still provisional.\n"
        "        if not self.c19.get('calibrated') and abs(self.c19['offset'][1]-BAB_GROUND_CLEARANCE)<1e-7:\n"
        "            bab=[p for k,p in self.curves.items() if self.assignment[k]=='BAB']\n"
        "            if bab:self.c19['offset'][1]=BAB_GROUND_CLEARANCE-float(np.vstack(bab)[:,1].min());self.sync_fields();self.apply_axes();self.update_joint_table()\n"
        "        self.root.title('Blue Sky Solar | TAB hinge V22 — interior and service access')\n"
        "        self.fit();self.status.set('V22: one interior, TAB-only attachment band; UCA edge objective at 90°. Confirm scale and floor datum in Setup.')\n"
        "\n"
        "def prepare_v23(folder):\n"
        "    folder=Path(folder);prepare_v22(folder)\n"
        "    for stem in ('TAB_Hinge_Groups_V','TAB_Hinge_Designs_V','TAB_Hinge_Geometry_Presets_V','TAB_Hinge_Boundary_Presets_V'):\n"
        "        old,new=(folder/f'{stem}{v}.json' for v in (22,23))\n"
        "        if not old.exists() or new.exists():continue\n"
        "        data=json.loads(old.read_text(encoding='utf-8'))\n"
        "        if 'Designs' in stem:\n"
        "            for d in data.get('designs',[]):\n"
        "                d['signature']='V23_COLLISION_RESCAN_REQUIRED';d.get('metrics',{}).pop('score19',None)\n"
        "        App.write_json(new,data)\n"
        "    old,new=(folder/f'TAB_Hinge_V{v}_Settings.json' for v in (22,23))\n"
        "    if old.exists() and not new.exists():App.write_json(new,json.loads(old.read_text(encoding='utf-8')))\n"
        "\n"
        "\n"
        "def refine_eight(m,s,geo,k,step,progress=lambda *a:None,cancel=None):\n"
        "    \"\"\"Pure worker. Invalid candidates cannot interrupt the other trials.\"\"\"\n"
        "    eng=Engine19(geo); reasons=[]; errors=[]; winner=None; best=None; original=None\n"
        "    def score(r):\n"
        "        b=r['best'];return (min(s['target'],b['safe']),r.get('score19') or 0.,r.get('clearance_margin') if r.get('clearance_margin') is not None else -math.inf,b.get('quality') or 0.)\n"
        "    def evaluate(p):\n"
        "        try:\n"
        "            candidate=Mechanism(m.mode,p);result=eng.evaluate(candidate,s)\n"
        "            if full_range_feasible(result):return candidate,result\n"
        "            fails=[b['first'] for b in result['branches'] if b.get('first')]\n"
        "            reason=', '.join(min(fails,key=lambda f:abs(f['angle']))['groups']) if fails else 'Unreachable or requirement failed'\n"
        "            reasons.append(reason);return candidate,result\n"
        "        except ValueError as exc:reasons.append(str(exc));return None,None\n"
        "        except Exception as exc:\n"
        "            import traceback\n"
        "            errors.append(traceback.format_exc());reasons.append(f'{type(exc).__name__}: {exc}');return None,None\n"
        "    _,original=evaluate(m.serial())\n"
        "    if full_range_feasible(original):winner=m;best=original\n"
        "    baseline_reasons=len(reasons)\n"
        "    for i,(dx,dy) in enumerate(((-1,0),(1,0),(0,-1),(0,1),(-1,-1),(-1,1),(1,-1),(1,1)),1):\n"
        "        if cancel is not None and cancel.is_set():return None,None,reasons,errors,True\n"
        "        progress(i,8);p=m.serial();p[k]=(m.p[k]+step*np.array([dx,dy])).tolist();candidate,result=evaluate(p)\n"
        "        if full_range_feasible(result) and (best is None or score(result)>score(best)):winner,best=candidate,result\n"
        "    return (None if winner is m else winner),best,reasons[baseline_reasons:],errors,False\n"
        "\n"
        "def prepare_v24(folder):\n"
        "    folder=Path(folder);prepare_v23(folder)\n"
        "    for stem in ('TAB_Hinge_Groups_V','TAB_Hinge_Designs_V','TAB_Hinge_Geometry_Presets_V','TAB_Hinge_Boundary_Presets_V'):\n"
        "        old,new=(folder/f'{stem}{v}.json' for v in (23,24))\n"
        "        if old.exists() and not new.exists():\n"
        "            data=json.loads(old.read_text(encoding='utf-8'))\n"
        "            if 'Designs' in stem:\n"
        "                for d in data.get('designs',[]):\n"
        "                    d['signature']='V24_RESCAN_REQUIRED';d.get('metrics',{}).pop('score19',None)\n"
        "            App.write_json(new,data)\n"
        "    old,new=(folder/f'TAB_Hinge_V{v}_Settings.json' for v in (23,24))\n"
        "    if old.exists() and not new.exists():App.write_json(new,json.loads(old.read_text(encoding='utf-8')))\n"
        "\n"
        "\n"
        "def prepare_v25(folder):\n"
        "    folder=Path(folder);prepare_v24(folder)\n"
        "    for stem in ('TAB_Hinge_Groups_V','TAB_Hinge_Designs_V','TAB_Hinge_Geometry_Presets_V','TAB_Hinge_Boundary_Presets_V','TAB_Hinge_Label_Layout_V'):\n"
        "        old,new=(folder/f'{stem}{v}.json' for v in (24,25))\n"
        "        if old.exists() and not new.exists():\n"
        "            data=json.loads(old.read_text(encoding='utf-8'))\n"
        "            if 'Designs' in stem:\n"
        "                for d in data.get('designs',[]):\n"
        "                    d['signature']='V25_COLLISION_RESCAN_REQUIRED';d.get('metrics',{}).pop('score19',None)\n"
        "            App.write_json(new,data)\n"
        "    old,new=(folder/f'TAB_Hinge_V{v}_Settings.json' for v in (24,25))\n"
        "    if old.exists() and not new.exists():App.write_json(new,json.loads(old.read_text(encoding='utf-8')))\n"
        "\n"
        "def prepare_v26(folder):\n"
        "    folder=Path(folder);prepare_v25(folder)\n"
        "    for stem in ('TAB_Hinge_Groups_V','TAB_Hinge_Designs_V','TAB_Hinge_Geometry_Presets_V','TAB_Hinge_Boundary_Presets_V','TAB_Hinge_Label_Layout_V'):\n"
        "        old,new=(folder/f'{stem}{v}.json' for v in (25,26))\n"
        "        if old.exists() and not new.exists():\n"
        "            data=json.loads(old.read_text(encoding='utf-8'))\n"
        "            if 'Designs' in stem:\n"
        "                for d in data.get('designs',[]):\n"
        "                    d['signature']='V26_COLLISION_RESCAN_REQUIRED';d.get('metrics',{}).pop('score19',None)\n"
        "            App.write_json(new,data)\n"
        "    old,new=(folder/f'TAB_Hinge_V{v}_Settings.json' for v in (25,26))\n"
        "    if old.exists() and not new.exists():App.write_json(new,json.loads(old.read_text(encoding='utf-8')))\n"
        "\n"
        "def prepare_v27(folder):\n"
        "    folder=Path(folder);prepare_v26(folder)\n"
        "    for stem in ('TAB_Hinge_Groups_V','TAB_Hinge_Designs_V','TAB_Hinge_Geometry_Presets_V','TAB_Hinge_Boundary_Presets_V','TAB_Hinge_Label_Layout_V'):\n"
        "        old,new=(folder/f'{stem}{v}.json' for v in (26,27))\n"
        "        if old.exists() and not new.exists():\n"
        "            data=json.loads(old.read_text(encoding='utf-8'))\n"
        "            if 'Designs' in stem:\n"
        "                for d in data.get('designs',[]):\n"
        "                    d['signature']='V27_RESCAN_REQUIRED';d.get('metrics',{}).pop('score19',None)\n"
        "            App.write_json(new,data)\n"
        "    old,new=(folder/f'TAB_Hinge_V{v}_Settings.json' for v in (26,27))\n"
        "    if old.exists() and not new.exists():\n"
        "        data=json.loads(old.read_text(encoding='utf-8'));upgrade27(data);App.write_json(new,data)\n"
        "\n"
        "def prepare_v28(folder):\n"
        "    folder=Path(folder);prepare_v27(folder)\n"
        "    for stem in ('TAB_Hinge_Groups_V','TAB_Hinge_Designs_V','TAB_Hinge_Geometry_Presets_V','TAB_Hinge_Boundary_Presets_V','TAB_Hinge_Label_Layout_V'):\n"
        "        old,new=(folder/f'{stem}{v}.json' for v in (27,28))\n"
        "        if old.exists() and not new.exists():\n"
        "            data=json.loads(old.read_text(encoding='utf-8'))\n"
        "            if 'Designs' in stem:\n"
        "                for d in data.get('designs',[]):\n"
        "                    d['signature']='V28_RIB_RESCAN_REQUIRED';d.get('metrics',{}).pop('score19',None)\n"
        "            App.write_json(new,data)\n"
        "    old,new=(folder/f'TAB_Hinge_V{v}_Settings.json' for v in (27,28))\n"
        "    if old.exists() and not new.exists():App.write_json(new,json.loads(old.read_text(encoding='utf-8')))\n"
        "\n"
        "def prepare_v29(folder):\n"
        "    folder=Path(folder);prepare_v28(folder)\n"
        "    for stem in ('TAB_Hinge_Groups_V','TAB_Hinge_Designs_V','TAB_Hinge_Geometry_Presets_V','TAB_Hinge_Boundary_Presets_V','TAB_Hinge_Label_Layout_V'):\n"
        "        old,new=(folder/f'{stem}{v}.json' for v in (28,29))\n"
        "        if old.exists() and not new.exists():App.write_json(new,json.loads(old.read_text(encoding='utf-8')))\n"
        "    old,new=(folder/f'TAB_Hinge_V{v}_Settings.json' for v in (28,29))\n"
        "    if old.exists() and not new.exists():App.write_json(new,json.loads(old.read_text(encoding='utf-8')))\n"
        "\n"
        "\n"
        "def prepare_v30(folder):\n"
        "    folder=Path(folder);prepare_v29(folder)\n"
        "    for stem in ('TAB_Hinge_Groups_V','TAB_Hinge_Designs_V','TAB_Hinge_Geometry_Presets_V','TAB_Hinge_Boundary_Presets_V','TAB_Hinge_Label_Layout_V'):\n"
        "        old,new=(folder/f'{stem}{v}.json' for v in (29,30))\n"
        "        if old.exists() and not new.exists():\n"
        "            data=json.loads(old.read_text(encoding='utf-8'))\n"
        "            if 'Designs' in stem:\n"
        "                for d in data.get('designs',[]):\n"
        "                    d['signature']='V30_COLLISION_RESCAN_REQUIRED';d.get('metrics',{}).pop('score19',None)\n"
        "            App.write_json(new,data)\n"
        "    old,new=(folder/f'TAB_Hinge_V{v}_Settings.json' for v in (29,30))\n"
        "    if old.exists() and not new.exists():App.write_json(new,upgrade27(json.loads(old.read_text(encoding='utf-8'))))\n"
        "\n"
        "\n"
        "def contact_planes(key,s,m=None):\n"
        "    \"\"\"Assigned planes and actual rule scope, not a physical depth measurement.\"\"\"\n"
        "    a,b=key.split(' vs ',1);mode=m.mode if m else s.get('mode19','4-bar')\n"
        "    planes=normalized_planes(mode,s.get('planes'))\n"
        "    def assigned(obj):\n"
        "        if obj.startswith('Joint '):return plane_names(', '.join(joint_planes(mode,obj[6:],s)))\n"
        "        if obj.startswith('Region '):return next((reg['plane'] for reg in s.get('v19',{}).get('regions',[]) if reg['name']==obj[7:]),'ALL')\n"
        "        if obj=='Rib' or obj.startswith('Rib '):return 'ALL'\n"
        "        return planes.get(obj,'ALL')\n"
        "    pa,pb=assigned(a),assigned(b)\n"
        "    if a.startswith('Joint ') and b.startswith('Joint '):scope='All planes — joint spacing'\n"
        "    elif 'TAB' in (a,b) and any(obj.startswith('Rib ') for obj in (a,b)):scope='All planes — TAB/rib'\n"
        "    elif 'TAB' in (a,b) and any(obj.startswith('Link ') for obj in (a,b)):\n"
        "        scope='Exempt — TAB carrier' if 'Link '+carrier_name(mode) in (a,b) else 'All planes — TAB/link'\n"
        "    elif ground_support_exempt(mode,a,b,s):scope='Exempt — mounting support projection'\n"
        "    elif 'Roll cage' in (a,b) and any(obj.startswith('Link ') for obj in (a,b)) and s.get('v19',{}).get('ignore_cage_links',True):scope='Exempt — cage/link'\n"
        "    else:\n"
        "        A=set(pa.split(', '));B=set(pb.split(', '));common=B if 'ALL' in A else A if 'ALL' in B else A&B\n"
        "        scope=', '.join(sorted(common)) if common else 'Separate planes'\n"
        "    return pa,pb,scope\n"
        "\n"
        "\n"
        "def failure_rows(hits,values,pairs,s,m):\n"
        "    rows=[]\n"
        "    for i,key in enumerate(sorted(hits),1):\n"
        "        a,b=pairs[key];pts,exact=contact_locations(a,b);pa,pb,scope=contact_planes(key,s,m)\n"
        "        exact=exact or values[key]<=PIN_CONTACT_TOL\n"
        "        if not exact:\n"
        "            pts=[tuple(p.coords[0]) for p in nearest_points(a,b)]\n"
        "        rows.append(dict(id=i,pair=key,plane_a=pa,plane_b=pb,scope=scope,kind='Contact / overlap' if exact else ('Joint spacing' if key.startswith('Joint ') else 'Low clearance'),gap=values[key],required=required_clearance(key,s),points=[list(p) for p in pts],vehicle_points=[vehicle(p,s.get('v19',DEFAULT19)).tolist() for p in pts]))\n"
        "    return rows\n"
        "\n"
        "def pose_contact_report(geo,r,theta,s,m):\n"
        "    engine=Engine19(geo);engine.mechanism=m\n"
        "    if m is None:\n"
        "        class Mode:\n"
        "            def get(self):return s.get('mode19','4-bar')\n"
        "        engine.mode=Mode()\n"
        "    _,hits,values,effective=engine.collision_measure(r,theta,s,m)\n"
        "    tab=engine.tab_shape(r);ow=float(s.get('obstacle_half_width',0));tab=tab.buffer(ow) if ow else tab\n"
        "    fixed={k:(g.buffer(ow) if ow else g) for k,g in geo.items() if k!='TAB' and (k!='Unassigned' or s.get('unassigned'))}\n"
        "    shapes={'TAB':tab,**fixed};links=engine.moving_link_geometries(r,m,s);shapes.update({k:v[1] for k,v in links.items()})\n"
        "    raw={f'TAB vs {g}':(tab,v) for g,v in fixed.items()}\n"
        "    for k,(j,shape) in links.items():\n"
        "        for g,v in fixed.items():raw[f'{k} vs {g}']=(shape,v)\n"
        "        raw[f'{k} vs TAB']=(shape,tab)\n"
        "    for i,(k,(_,shape)) in enumerate(links.items()):\n"
        "        for l,(_,other) in list(links.items())[i+1:]:raw[f'{k} vs {l}']=(shape,other)\n"
        "    disabled_ribs=set()\n"
        "    for i,rib in enumerate(s.get('v19',{}).get('ribs',[])):\n"
        "        key=f'TAB vs Rib {i+1}: {rib.get(\"name\",\"Mounting bridge\")}'\n"
        "        raw[key]=(tab,Polygon(rib['points']))\n"
        "        if not rib.get('enabled',True):disabled_ribs.add(key)\n"
        "    rows=[]\n"
        "    for key in sorted(set(raw)|set(effective)):\n"
        "        a,b=key.split(' vs ',1);pair=raw.get(key,effective.get(key));x,y=pair;rg=float(x.distance(y));contact=x.intersects(y) or rg<=1e-7;pts=contact_locations(x,y)[0] if contact else []\n"
        "        gap=values.get(key);required=required_clearance(key,s) if key in effective else None\n"
        "        checked=key in effective\n"
        "        if not checked:\n"
        "            if key in disabled_ribs:reason='Rib disabled by user'\n"
        "            elif m and b=='TAB' and a=='Link '+carrier_name(m.mode):reason='Rigid TAB carrier: intentional attachment'\n"
        "            elif m and ground_support_exempt(m.mode,a,b,s):reason='Ground-mounted link / chassis support projection ignored; TAB/rib and other physical checks retained'\n"
        "            elif 'Roll cage' in (a,b) and (a.startswith('Link ') or b.startswith('Link ')) and s.get('v19',{}).get('ignore_cage_links',True):reason='Link–roll cage ignored by policy'\n"
        "            elif abs(theta)<EPS and a=='TAB' and ((b=='BAB' and s.get('seam')) or b in s.get('closed_groups',[])):reason='Closed-pose contact allowance'\n"
        "            elif not share_plane(s.get('planes',{}),a,b) and not (b=='TAB' and a.startswith('Link ')):reason='Separate planes'\n"
        "            else:reason='No remaining geometry outside intentional pin zones'\n"
        "        elif key.startswith('TAB vs Rib '):reason='Fixed mounting rib envelope: TAB only, all planes and poses'\n"
        "        elif key=='TAB vs Roll cage':reason='Effective roll cage grace envelope'\n"
        "        elif b=='TAB' and a.startswith('Link '):reason=engine._tab_pin_verdicts.get(key,'Mandatory TAB/link check (all planes)')\n"
        "        elif contact and values.get(key,0)>1e-7 and not effective[key][0].intersects(effective[key][1]):reason='Raw contact removed by intentional pin relief'\n"
        "        else:reason='Checked geometry'\n"
        "        ep=[]\n"
        "        if checked and (key in hits or effective[key][0].intersects(effective[key][1])):ep=contact_locations(*effective[key])[0]\n"
        "        pa,pb,scope=contact_planes(key,s,m)\n"
        "        rows.append(dict(plane_a=pa,plane_b=pb,scope=scope,pair=key,status='FAIL' if key in hits else 'CLEAR' if checked else 'EXEMPT',raw_contact=bool(contact),raw_gap=rg,gap=gap,required=required,reason=reason,raw_points=pts,effective_points=ep,nearest_points=[list(p.coords[0]) for p in nearest_points(*(effective[key] if checked else pair))],raw_wkt=[x.wkt,y.wkt],effective_wkt=[g.wkt for g in effective[key]] if checked else None))\n"
        "    return rows\n"
        "\n"
        "def prepare_v31(folder):\n"
        "    \"\"\"Create isolated V31 project files and migrate V30 clearance semantics.\n"
        "\n"
        "    V30 pair rules were lower bounds on a global floor. V31 rules are absolute\n"
        "    pair clearances. Migration preserves each old effective value before\n"
        "    switching to replacement semantics. A legacy zero global default becomes\n"
        "    25.4 mm, per the new project standard; explicit pair zeroes stay zero.\n"
        "    \"\"\"\n"
        "    import shutil\n"
        "    folder=Path(folder);prepare_v30(folder)\n"
        "    stems=('TAB_Hinge_Groups_V','TAB_Hinge_Designs_V','TAB_Hinge_Geometry_Presets_V',\n"
        "           'TAB_Hinge_Boundary_Presets_V','TAB_Hinge_Label_Layout_V','TAB_Hinge_V')\n"
        "    for stem in stems:\n"
        "        old=folder/f'{stem}30.json' if stem!='TAB_Hinge_V' else folder/'TAB_Hinge_V30_Settings.json'\n"
        "        new=folder/f'{stem}31.json' if stem!='TAB_Hinge_V' else folder/'TAB_Hinge_V31_Settings.json'\n"
        "        if new.exists() or not old.exists():continue\n"
        "        try:\n"
        "            if stem=='TAB_Hinge_Groups_V':\n"
        "                data=json.loads(old.read_text(encoding='utf-8'))\n"
        "                opts=data.setdefault('scan_ui',{})\n"
        "                try:old_global=float(opts.get('threshold',0.))\n"
        "                except (TypeError,ValueError):old_global=0.\n"
        "                new_global=25.4 if old_global<=1e-12 else old_global\n"
        "                opts['threshold']=new_global\n"
        "                rules=data.get('pair_clearances',{})\n"
        "                if isinstance(rules,dict):\n"
        "                    for mode,values in rules.items():\n"
        "                        if not isinstance(values,dict):continue\n"
        "                        for key,value in list(values.items()):\n"
        "                            try:number=float(value)\n"
        "                            except (TypeError,ValueError):continue\n"
        "                            # Preserve the V30 effective result. TAB/roll-cage\n"
        "                            # already used a separate grace envelope and ignored\n"
        "                            # the global floor, so preserve its value unchanged.\n"
        "                            if key!=clearance_pair_key('TAB','Roll cage'):\n"
        "                                values[key]=max(old_global,number)\n"
        "                data['clearance_model']='surface-clearance-pair-overrides-v31'\n"
        "                App.write_json(new,data)\n"
        "            elif stem=='TAB_Hinge_Designs_V':\n"
        "                data=json.loads(old.read_text(encoding='utf-8'))\n"
        "                for d in data.get('designs',[]):\n"
        "                    metrics=d.setdefault('metrics',{});saved=metrics.get('settings')\n"
        "                    if isinstance(saved,dict):\n"
        "                        try:old_global=float(saved.get('threshold',0.))\n"
        "                        except (TypeError,ValueError):old_global=0.\n"
        "                        saved['threshold']=25.4 if old_global<=1e-12 else old_global\n"
        "                        rules=saved.get('pair_clearances',{})\n"
        "                        if isinstance(rules,dict):\n"
        "                            for key,value in list(rules.items()):\n"
        "                                try:number=float(value)\n"
        "                                except (TypeError,ValueError):continue\n"
        "                                if key!=clearance_pair_key('TAB','Roll cage'):\n"
        "                                    rules[key]=max(old_global,number)\n"
        "                        saved['clearance_model']='surface-clearance-pair-overrides-v31'\n"
        "                    d['signature']='V31_CLEARANCE_RESCAN_REQUIRED';metrics.pop('score19',None)\n"
        "                App.write_json(new,data)\n"
        "            elif stem=='TAB_Hinge_V':\n"
        "                data=upgrade27(json.loads(old.read_text(encoding='utf-8')))\n"
        "                App.write_json(new,data)\n"
        "            else:\n"
        "                shutil.copy2(old,new)\n"
        "        except (OSError,ValueError,TypeError):\n"
        "            # Do not destroy the previous project if a migration source is malformed.\n"
        "            raise\n"
        "\n"
        "\n"
        "class ViewerV30(ViewerV22):\n"
        "    def __init__(self,root,folder=None):\n"
        "        folder=Path(folder or Path(__file__).resolve().parent);prepare_v30(folder)\n"
        "        self._refine_cancel=None\n"
        "        self._label_offsets={};self._label_drag=None;self._labels_ready=False\n"
        "        self.label_path=folder/'TAB_Hinge_Label_Layout_V32.json'\n"
        "        if self.label_path.exists():\n"
        "            try:self._label_offsets=json.loads(self.label_path.read_text(encoding='utf-8'))\n"
        "            except (ValueError,OSError):pass\n"
        "        super().__init__(root,folder)\n"
        "        self.root.title('Blue Sky Solar | TAB hinge V32.3 — proportional mechanism scaling')\n"
        "        self._labels_ready=True\n"
        "        for k,art in self.joint_labels.items():art.set_gid('joint-'+k)\n"
        "        for i,art in enumerate(self.pool_labels):art.set_gid('pool-'+str(i))\n"
        "        self._ground_ref=LineCollection([],colors='#888888',linewidths=1.2,linestyles='dashed',zorder=5);self.ax.add_collection(self._ground_ref)\n"
        "        self.show_ground_ref=tk.BooleanVar(value=True)\n"
        "        self.contact_artist.set_zorder(80);self.contact_artist.set_markersize(13);self.contact_artist.set_markeredgewidth(2.8)\n"
        "        self.near_artist.set_zorder(79);self.near_artist.set_markersize(11)\n"
        "        import matplotlib.patheffects as pe\n"
        "        self.link_artist.set_zorder(8)\n"
        "        self.link_artist.set_path_effects([pe.Stroke(linewidth=6.2,foreground='white'),pe.Normal()])\n"
        "        self.tab_joint_artist.set_markersize(7)\n"
        "        self.joint_artist.set_markersize(5.5)\n"
        "        for art in (self.contact_artist,self.near_artist):art.set_path_effects([pe.Stroke(linewidth=4,foreground='white'),pe.Normal()])\n"
        "        self._inspection_mark,=self.ax.plot([],[],marker='o',ls='none',mfc='none',mec='#7c3aed',mew=2,ms=11,zorder=78,visible=False)\n"
        "        self._inspection_lines=LineCollection([],colors='#7c3aed',linewidths=2,linestyles='dotted',zorder=77);self.ax.add_collection(self._inspection_lines)\n"
        "        self._inspection_pair=None\n"
        "        self._collision_labels=[];self._live_rows=[];self._live_message='Not evaluated';self.show_collision_labels=tk.BooleanVar(value=True)\n"
        "        self._collision_tables=[self.live_collision_table]\n"
        "        f=self.row(self.global_plot_panel);self.button(f,'Collisions…',self.collision_window,'Show all current collision pairs and planes').pack(side='left');self.check(f,'Collision labels',self.show_collision_labels,self.refresh,'Show pair and plane labels on graph').pack(side='left',padx=4)\n"
        "        self.live.set(True);self.invalidate();self.refresh()\n"
        "        self.status.set('V32: upward initial opening, compact-link objective and proportional scaling. Existing V31 collision rules retained.')\n"
        "        self.root.report_callback_exception=self.callback_error\n"
        "    def callback_error(self,typ,value,tb):\n"
        "        import traceback\n"
        "        detail=''.join(traceback.format_exception(typ,value,tb));self.log_refine_error(detail)\n"
        "        self.status.set(f'{typ.__name__}: {value} — see TAB_Hinge_V32_Errors.log')\n"
        "    def log_refine_error(self,detail):\n"
        "        try:\n"
        "            with (self.folder/'TAB_Hinge_V32_Errors.log').open('a',encoding='utf-8') as f:f.write(datetime.now().isoformat()+'\\n'+detail+'\\n')\n"
        "        except OSError:print(detail,file=sys.stderr)\n"
        "    def refine(self):\n"
        "        if self._refine_cancel is not None:\n"
        "            self._refine_cancel.set();return self.status.set('Cancelling refinement after current evaluation…')\n"
        "        if not self.mechanism:return self.status.set('Configure or load a mechanism first.')\n"
        "        if self._opt is not None:return self.status.set('Cancel global optimization first.')\n"
        "        try:\n"
        "            step=float(self.refine_step.get());k=self.selected_joint.get();base=self.mechanism\n"
        "            if not math.isfinite(step) or step<=0:raise ValueError('Refinement step must be positive (mm).')\n"
        "            if k not in base.p:raise ValueError('Select a joint of the active mechanism.')\n"
        "            settings=copy.deepcopy(self.settings());s=dict(settings,step=min(settings['step'],.5));geo=self.collision_geometry();signature=self.signature();serial=base.serial()\n"
        "            if 'TAB' not in geo:raise ValueError('Assign TAB curves before refinement.')\n"
        "        except (ValueError,TypeError) as exc:return self.status.set(str(exc))\n"
        "        self.stop_play();self._refine_cancel=threading.Event();cancel=self._refine_cancel;q=queue.Queue()\n"
        "        self.status.set(f'Refining {k} — evaluating baseline. Click Try 8 neighbours again to cancel.')\n"
        "        def worker():\n"
        "            try:q.put(('done',refine_eight(Mechanism(base.mode,serial),s,geo,k,step,lambda i,n:q.put(('progress',i)),cancel)))\n"
        "            except Exception:\n"
        "                import traceback\n"
        "                q.put(('error',traceback.format_exc()))\n"
        "        def poll():\n"
        "            while True:\n"
        "                try:kind,payload=q.get_nowait()\n"
        "                except queue.Empty:break\n"
        "                if kind=='progress':self.status.set(f'Refining {k}: {payload}/8 — click Try 8 neighbours to cancel.');continue\n"
        "                self._refine_cancel=None\n"
        "                if kind=='error':self.log_refine_error(payload);return self.status.set('Refinement stopped; details in TAB_Hinge_V32_Errors.log. Geometry unchanged.')\n"
        "                winner,result,reasons,errors,stopped=payload\n"
        "                for err in errors:self.log_refine_error(err)\n"
        "                if stopped:return self.status.set('Refinement cancelled. Geometry unchanged.')\n"
        "                if self.mechanism is not base or self.signature()!=signature or self.settings_safe()!=settings:return self.status.set('Refinement discarded: mechanism or settings changed during search.')\n"
        "                if winner is None:\n"
        "                    self.guidance.set('No feasible improvement. '+('; '.join(dict.fromkeys(reasons)) or 'All feasible trials scored no higher than the baseline.'))\n"
        "                    return self.status.set(f'No feasible improvement for {k}. Geometry unchanged.'+(' Errors logged.' if errors else ''))\n"
        "                try:\n"
        "                    self.install_mechanism(winner);self.step.set(f\"{s['step']:g}\");self.scan_result=result;self.hit_artist.set_data(*np.array([x[1] for x in result['marks']]).T if result['marks'] else ([],[]));self.guidance.set(self.advice(result));self.refresh();self.status.set(f'Refined {k}: {result[\"best\"][\"safe\"]:.1f}° safe opening; sampled PASS.')\n"
        "                except Exception as exc:\n"
        "                    import traceback\n"
        "                    self.log_refine_error(traceback.format_exc());self.mechanism=base;self.step.set(str(settings['step']));self.invalidate();self.update_joint_table();self.refresh();self.status.set(f'Refinement could not be applied: {exc}. Original mechanism restored.')\n"
        "                return\n"
        "            self.root.after(100,poll)\n"
        "        threading.Thread(target=worker,daemon=True).start();self.root.after(100,poll)\n"
        "\n"
        "    def collision_measure(self,r,theta,s,m=None):\n"
        "        result=super().collision_measure(r,theta,s,m)\n"
        "        if getattr(self,'_capture_live',False):self._live_result=(result,s,m)\n"
        "        return result\n"
        "\n"
        "    def live_check(self,r):\n"
        "        self._live_result=None;self._capture_live=True\n"
        "        try:super().live_check(r)\n"
        "        finally:self._capture_live=False\n"
        "        if not hasattr(self,'_collision_labels'):return\n"
        "        self._live_rows=[]\n"
        "        if self._live_result is not None:\n"
        "            (_,hits,values,pairs),s,m=self._live_result\n"
        "            self._live_rows=failure_rows(hits,values,pairs,s,m)\n"
        "            if hits:self.quick_collision.set(f'FAIL: {len(hits)} pairs — see Collisions…')\n"
        "            self._live_message=f'{len(hits)} failing pairs at current pose' if hits else ('No failing pairs at current pose' if pairs else 'No eligible collision pairs')\n"
        "        else:self._live_message=self.quick_collision.get()\n"
        "        self.draw_collision_labels()\n"
        "        self.update_collision_tables()\n"
        "\n"
        "    def draw_collision_labels(self):\n"
        "        for art in self._collision_labels:art.remove()\n"
        "        self._collision_labels=[]\n"
        "        if not self.show_collision_labels.get():return\n"
        "        # All failing pairs have their own numbered callout, even at the same point.\n"
        "        # Spread nearby callouts in screen space; users can drag individual labels.\n"
        "        placed=[]\n"
        "        for row in self._live_rows:\n"
        "            pts=row['points']\n"
        "            if not pts:continue\n"
        "            anchor=np.asarray(pts[0]);pixel=self.ax.transData.transform(anchor)\n"
        "            color='#b91c1c' if row['kind']=='Contact / overlap' else '#a15c00'\n"
        "            a,b=row['pair'].split(' vs ',1);short=lambda x:x.replace('Link ','')\n"
        "            text=f\"{row['id']}. {short(a)} [{row['plane_a']}] / {short(b)} [{row['plane_b']}]\"\n"
        "            if row['scope'].startswith('All planes'):text+='\\n'+row['scope']\n"
        "            offset=(14,16)\n"
        "            for prior in placed:\n"
        "                if abs(pixel[0]-prior[0])<210 and abs(pixel[1]+offset[1]*self.fig.dpi/72-prior[1])<42:offset=(14,offset[1]+34)\n"
        "            placed.append((pixel[0],pixel[1]+offset[1]*self.fig.dpi/72))\n"
        "            gid='collision-'+row['pair'];offset=self._label_offsets.get(gid,offset)\n"
        "            art=self.ax.annotate(text,xy=anchor,xytext=offset,textcoords='offset points',fontsize=8,color=color,ha='left',va='bottom',zorder=95,gid=gid,bbox=dict(boxstyle='round,pad=.25',fc='white',ec=color,alpha=.94),arrowprops=dict(arrowstyle='-',color=color,lw=.8),annotation_clip=False)\n"
        "            self._collision_labels.append(art)\n"
        "            # Show every representative contact, including both sides of a clearance gap.\n"
        "            self._collision_labels.extend(self.ax.plot(*np.asarray(pts).T,marker='x',ls='none',color=color,ms=9,mew=2,zorder=91))\n"
        "\n"
        "    def build_collision_table(self,parent):\n"
        "        frame=ttk.Frame(parent);frame.pack(fill='both',expand=True,pady=3)\n"
        "        cols=('id','pair','planes','scope','kind','gap','required','location')\n"
        "        tree=ttk.Treeview(frame,columns=cols,show='headings',height=6,selectmode='browse')\n"
        "        for k,n,w in zip(cols,('#','Failing pair','Assigned planes','Check scope','Violation','Gap mm','Required mm','Contact Y,Z mm'),(35,205,110,165,125,75,90,165)):\n"
        "            tree.heading(k,text=n);tree.column(k,width=w,stretch=False)\n"
        "        vs=ttk.Scrollbar(frame,orient='vertical',command=tree.yview);hs=ttk.Scrollbar(frame,orient='horizontal',command=tree.xview)\n"
        "        tree.configure(yscrollcommand=vs.set,xscrollcommand=hs.set);vs.pack(side='right',fill='y');hs.pack(side='bottom',fill='x');tree.pack(fill='both',expand=True)\n"
        "        tree.tag_configure('contact',foreground='#b91c1c');tree.tag_configure('clearance',foreground='#a15c00')\n"
        "        def select(_):\n"
        "            if not tree.selection():return\n"
        "            key=tree.selection()[0]\n"
        "            if self._inspection_pair==key:return\n"
        "            self._inspection_pair=key\n"
        "            if hasattr(self,'_inspection_mark'):self.highlight_inspection(key)\n"
        "        tree.bind('<<TreeviewSelect>>',select)\n"
        "        return tree\n"
        "\n"
        "    def update_collision_tables(self):\n"
        "        if hasattr(self,'collision_count'):self.collision_count.set(self._live_message)\n"
        "        for tree in list(self._collision_tables):\n"
        "            if not tree.winfo_exists():self._collision_tables.remove(tree);continue\n"
        "            old=tree.selection();tree.delete(*tree.get_children())\n"
        "            for row in self._live_rows:\n"
        "                loc='; '.join(f'{p[0]:.1f}, {p[1]:.1f}' for p in row['vehicle_points'])\n"
        "                tree.insert('','end',iid=row['pair'],values=(row['id'],row['pair'],row['plane_a']+' / '+row['plane_b'],row['scope'],row['kind'],f'{row[\"gap\"]:.4g}',f'{row[\"required\"]:g}',loc),tags=('contact' if row['kind']=='Contact / overlap' else 'clearance',))\n"
        "            if old and tree.exists(old[0]):tree.selection_set(old[0])\n"
        "\n"
        "    def collision_window(self):\n"
        "        if getattr(self,'_collision_window',None) is not None and self._collision_window.winfo_exists():self._collision_window.lift();return\n"
        "        w=tk.Toplevel(self.root);self._collision_window=w;w.title('Live collisions — all failing pairs');w.geometry('1090x410');w.transient(self.root)\n"
        "        ttk.Label(w,textvariable=self.collision_count,font=('Segoe UI',11,'bold')).pack(anchor='w',padx=8,pady=5)\n"
        "        self.note(w,'Red = contact / overlap; orange = insufficient clearance or joint spacing. Plane assignments are categorical. Mandatory TAB/link and TAB/rib checks ignore plane separation. Select a row to highlight its contacts.')\n"
        "        self._collision_tables.append(self.build_collision_table(w))\n"
        "        f=self.row(w);ttk.Button(f,text='All tested / exempt pairs',command=self.inspect_contacts).pack(side='left');ttk.Button(f,text='Full scan failures',command=self.scan_failure_window).pack(side='left',padx=5);ttk.Button(f,text='Clear highlight',command=lambda:self.clear_collision_highlight()).pack(side='left')\n"
        "        self.update_collision_tables()\n"
        "\n"
        "    def clear_collision_highlight(self):\n"
        "        self._inspection_pair=None;self.refresh()\n"
        "\n"
        "    def scan_failure_window(self):\n"
        "        r=self.scan_result\n"
        "        if not r or r.get('settings')!=self.settings_safe():return self.status.set('Run a fresh collision scan first.')\n"
        "        w=tk.Toplevel(self.root);w.title('All failing pairs over scanned trajectory');w.geometry('980x500');w.transient(self.root)\n"
        "        self.note(w,'Every failing pair, not just the first failure overall. Select a row and jump to its first failing sampled angle. Counts refer to sampled poses, not separate physical collisions.')\n"
        "        cols=('pair','planes','scope','first','count','min');t=ttk.Treeview(w,columns=cols,show='headings');t.pack(fill='both',expand=True)\n"
        "        for k,n,width in zip(cols,('Failing pair','Assigned planes','Check scope','First angle °','Failed samples','Min gap mm'),(230,125,175,95,95,95)):t.heading(k,text=n);t.column(k,width=width)\n"
        "        ss=r['settings'];fail={}\n"
        "        for angle,_,hits in r.get('marks',[]):\n"
        "            for key in hits:fail.setdefault(key,[]).append(angle)\n"
        "        for key,angles in sorted(fail.items(),key=lambda kv:(min(map(abs,kv[1])),kv[0])):\n"
        "            a,b,scope=contact_planes(key,ss,self.mechanism);first=min(angles,key=abs);gap=r.get('pair_minima',{}).get(key)\n"
        "            t.insert('','end',iid=key,values=(key,a+' / '+b,scope,f'{first:.3f}',len(angles),'—' if gap is None else f'{gap:.4g}'))\n"
        "        def jump(*_):\n"
        "            if not t.selection():return\n"
        "            if self.scan_result is not r or ss!=self.settings_safe():return self.status.set('Scan changed; reopen this report after rescanning.')\n"
        "            key=t.selection()[0];self.stop_play();self.edit.set(False);self.drive.set('Mechanism');self.angle.set(min(fail[key],key=abs));self._inspection_pair=key;self.refresh()\n"
        "        t.bind('<Double-1>',jump);ttk.Button(w,text='Jump to selected failure',command=jump).pack(anchor='w',pady=4)\n"
        "\n"
        "    def draw_joints(self,j,m):\n"
        "        super().draw_joints(j,m)\n"
        "        if not hasattr(self,'_ground_ref'):return\n"
        "        mode=m.mode if m else self.mode.get();ground=ground_joint_keys(mode);real=[];colors=[];refs=[]\n"
        "        for i,(a,b) in enumerate(m.links() if m else []):\n"
        "            if a not in j or b not in j:continue\n"
        "            self.link_labels[i].set_gid('link-'+mode+'-'+a+b)\n"
        "            if a in ground and b in ground:\n"
        "                refs.append([j[a],j[b]])\n"
        "                if self.link_labels[i].get_visible():self.link_labels[i].set_text(f'{a}{b} ground ref.')\n"
        "            else:real.append([j[a],j[b]]);colors.append(edge_color(mode,(a,b)))\n"
        "        self.link_artist.set_segments(real);self.link_artist.set_color(colors)\n"
        "        # Render physical bodies above the thin blue skin, with an outline so\n"
        "        # short links remain visible even when projected onto the same curve.\n"
        "        self.link_artist.set_linewidths([4.6 if col=='#9333ea' else 3.2 for col in colors])\n"
        "        self._ground_ref.set_segments(refs);self._ground_ref.set_visible(self.show_links.get() and self.show_ground_ref.get())\n"
        "\n"
        "    def label_artists(self):\n"
        "        from matplotlib.text import Annotation\n"
        "        return [a for a in self.ax.texts if isinstance(a,Annotation) and a.get_gid() and a.get_visible()]\n"
        "\n"
        "    def refresh(self,*a):\n"
        "        super().refresh(*a)\n"
        "        if not getattr(self,'_labels_ready',False):return\n"
        "        for art in self.label_artists():\n"
        "            offset=self._label_offsets.get(art.get_gid())\n"
        "            if isinstance(offset,(list,tuple)) and len(offset)==2:art.set_position(offset)\n"
        "        if hasattr(self,'_inspection_mark'):\n"
        "            self._inspection_mark.set_visible(False);self._inspection_lines.set_segments([])\n"
        "            if self._inspection_pair:self.highlight_inspection(self._inspection_pair,redraw=False)\n"
        "        self.canvas.draw_idle()\n"
        "\n"
        "    def click(self,e):\n"
        "        busy=any(getattr(self,k,None) is not None for k in ('_measure','_region_draw','boundary_pending','pending','pool','pick_track')) or self.pick_pivot\n"
        "        if self._labels_ready and not busy and e.inaxes==self.ax and e.button==1 and not self.toolbar.mode:\n"
        "            for art in sorted(self.label_artists(),key=lambda a:a.get_zorder(),reverse=True):\n"
        "                # Only the visible text rectangle, not the arrow or its anchor.\n"
        "                from matplotlib.text import Text\n"
        "                bbox=Text.get_window_extent(art,self.canvas.get_renderer()).expanded(1.12,1.25)\n"
        "                if bbox.contains(e.x,e.y):\n"
        "                    self.stop_play();self._label_drag=(art.get_gid(),np.array([e.x,e.y],float),np.array(art.get_position(),float));return\n"
        "        super().click(e)\n"
        "\n"
        "    def motion(self,e):\n"
        "        if self._label_drag is not None:\n"
        "            key,start,offset=self._label_drag\n"
        "            if e.x is not None and e.y is not None:\n"
        "                pos=(offset+(np.array([e.x,e.y])-start)*72/self.fig.dpi).tolist();self._label_offsets[key]=pos\n"
        "                for art in self.label_artists():\n"
        "                    if art.get_gid()==key:art.set_position(pos)\n"
        "                self.canvas.draw_idle()\n"
        "            return\n"
        "        super().motion(e)\n"
        "\n"
        "    def release(self,e):\n"
        "        if self._label_drag is not None:\n"
        "            self._label_drag=None;self.save_label_layout();return\n"
        "        super().release(e)\n"
        "\n"
        "    def save_label_layout(self):\n"
        "        try:self.write_json(self.label_path,self._label_offsets)\n"
        "        except (OSError,ValueError) as e:self.status.set('Label layout not saved: '+str(e))\n"
        "\n"
        "    def reset_label_layout(self):\n"
        "        self._label_offsets={}\n"
        "        for art in self.joint_labels.values():art.set_position((5,5))\n"
        "        for art in self.link_labels:art.set_position((0,-12))\n"
        "        for art in self.pool_labels:art.set_position((6,6))\n"
        "        self.save_label_layout();self.refresh();self.status.set('Label positions reset.')\n"
        "\n"
        "    def clear_measure(self):\n"
        "        self._label_offsets={k:v for k,v in self._label_offsets.items() if not k.startswith('measure-')};super().clear_measure();self.save_label_layout()\n"
        "\n"
        "    def undo_measure(self):\n"
        "        self._label_offsets.pop('measure-'+str(len(self.measurements)-1),None);super().undo_measure();self.save_label_layout()\n"
        "\n"
        "    def display_tools(self):\n"
        "        w=super().display_tools()\n"
        "        if isinstance(w,tk.Toplevel):\n"
        "            self.check(w,'Rib envelopes',self.show_ribs,self.refresh,'Visibility only').pack(anchor='w',padx=8)\n"
        "            self.check(w,'Dashed ground reference (not a physical link)',self.show_ground_ref,self.refresh,'Toggle ground-reference lines').pack(anchor='w',padx=8)\n"
        "            self.button(w,'Reset label positions',self.reset_label_layout,'Restore default annotation positions').pack(anchor='w',padx=8,pady=4)\n"
        "\n"
        "    def build_analysis(self):\n"
        "        super().build_analysis()\n"
        "        f=self.row(self.analysis)\n"
        "        self.button(f,'Inspect current contacts…',self.inspect_contacts,'Show tested and exempt contacts at the current pose').pack(side='left')\n"
        "        self.button(f,'Export diagnostic ZIP',self.export_diagnostics,'Save current geometry, settings, contacts and plot for debugging').pack(side='left',padx=3)\n"
        "        self.heading(self.analysis,'Current pose — all failing pairs');self.collision_count=tk.StringVar(value='Not evaluated');ttk.Label(self.analysis,textvariable=self.collision_count).pack(anchor='w')\n"
        "        self.live_collision_table=self.build_collision_table(self.analysis)\n"
        "        f=self.row(self.analysis);self.button(f,'Expand live collisions…',self.collision_window,'Open live table').pack(side='left');self.button(f,'All scan failures…',self.scan_failure_window,'List every failing pair over the scanned trajectory').pack(side='left',padx=3)\n"
        "\n"
        "    def advanced_menu(self):\n"
        "        menu=tk.Menu(self.root,tearoff=False)\n"
        "        for label,t in [('Files and recording',self.files_id),('Legacy effort tools',self.tab_ids['effort']),('Existing optimizer',self.opt_id)]:menu.add_command(label=label,command=lambda t=t:(self.tabs.add(t),self.tabs.select(t)))\n"
        "        menu.add_command(label='Expanded comparison',command=self.comparison)\n"
        "        menu.add_separator();menu.add_command(label='Inspect current contacts',command=self.inspect_contacts);menu.add_command(label='Export diagnostic ZIP',command=self.export_diagnostics)\n"
        "        menu.add_command(label='Open diagnostics folder',command=lambda:self.open_folder(self.folder/'TAB_Hinge_Diagnostics'))\n"
        "        menu.tk_popup(self.root.winfo_pointerx(),self.root.winfo_pointery())\n"
        "\n"
        "    def edit_pair_clearances(self):\n"
        "        mode=self.mechanism.mode if self.mechanism else self.mode.get()\n"
        "        w=tk.Toplevel(self.root);w.title(mode+' | Select objects and set clearance');w.transient(self.root);w.geometry('720x660')\n"
        "        self.note(w,'Click two or more objects. Every eligible pair among the selection is listed below. The global default is 25.4 mm. A custom pair value replaces that default and may be lower or higher. Zero disables the clearance margin for that pair but never permits physical intersection. The TAB/Rib rule applies to every saved rib.')\n"
        "        default=tk.StringVar(value=self.threshold.get());f=self.row(w);ttk.Label(f,text='Global default [mm]').pack(side='left');ttk.Entry(f,textvariable=default,width=9).pack(side='left',padx=4)\n"
        "        objects=list(COLORS)+['Rib']+['Link '+k for k in physical_link_segments(mode)];valid=set(clearance_pairs_for_mode(mode));values=dict(self.active_pair_clearances(mode));sel={k:tk.BooleanVar(value=False) for k in objects}\n"
        "        # The TAB carrier is a rigid attachment; roll cage vs link is disabled by the current policy.\n"
        "        def eligible(key):\n"
        "            a,b=key.split(' / ')\n"
        "            return key in valid and not ground_support_exempt(mode,a,b,{'v19':self.c19}) and not ('Roll cage' in (a,b) and any(x.startswith('Link ') for x in (a,b)) and self.c19.get('ignore_cage_links',True))\n"
        "        box=ttk.LabelFrame(w,text='1. Select objects',padding=6);box.pack(fill='x',padx=8,pady=4)\n"
        "        selected_text=tk.StringVar();pair_text=tk.StringVar()\n"
        "        def keys():\n"
        "            from itertools import combinations\n"
        "            return [clearance_pair_key(a,b) for a,b in combinations([k for k in objects if sel[k].get()],2) if eligible(clearance_pair_key(a,b))]\n"
        "        def redraw():\n"
        "            selected=keys();selected_text.set(f'{len(selected)} eligible selected pair(s)');tree.delete(*tree.get_children())\n"
        "            try:global_default=float(default.get())\n"
        "            except (TypeError,ValueError):global_default=25.4\n"
        "            for key in sorted(valid):\n"
        "                val=values.get(key);a,b=key.split(' / ');effective=(0. if key==clearance_pair_key('TAB','Roll cage') and val is None else global_default) if val is None else val\n"
        "                if key==clearance_pair_key('TAB','Roll cage') and val is None:\n"
        "                    note='20 mm grace envelope + 0 mm additional gap'\n"
        "                else:\n"
        "                    note=(f'Global default {effective:g} mm' if val is None else f'Custom override {val:g} mm')\n"
        "                if not eligible(key):note+=' / currently excluded'\n"
        "                elif 'TAB' in (a,b) and any(x.startswith('Link ') for x in (a,b)):note+=' / all planes'\n"
        "                elif 'Rib' in (a,b):note+=' / all ribs, all planes'\n"
        "                elif key==clearance_pair_key('TAB','Roll cage'):note+=' / beyond 20 mm grace envelope'\n"
        "                elif not share_plane(self.active_planes(mode),a,b):note+=' / separate planes'\n"
        "                tree.insert('','end',iid=key,values=(key,f'{effective:g}',note),tags=('selected',) if key in selected else ())\n"
        "            pair_text.set('; '.join(selected) if selected else 'Select at least two eligible objects.')\n"
        "        for i,k in enumerate(objects):ttk.Checkbutton(box,text=k,variable=sel[k],command=redraw).grid(row=i//3,column=i%3,sticky='w',padx=6,pady=3)\n"
        "        f=self.row(w);ttk.Label(f,textvariable=selected_text).pack(side='left');ttk.Button(f,text='Clear selection',command=lambda:([v.set(False) for v in sel.values()],redraw())).pack(side='right')\n"
        "        ttk.Label(w,textvariable=pair_text,wraplength=675).pack(anchor='w',padx=8)\n"
        "        f=self.row(w);ttk.Label(f,text='2. Custom minimum [mm]').pack(side='left');amount=tk.StringVar(value='25.4');ttk.Entry(f,textvariable=amount,width=8).pack(side='left',padx=4)\n"
        "        def set_selected(remove=False):\n"
        "            ks=keys()\n"
        "            if not ks:return messagebox.showwarning('No pair','Select two or more eligible objects.',parent=w)\n"
        "            try:\n"
        "                n=0. if remove else float(amount.get())\n"
        "                if n<0 or not math.isfinite(n):raise ValueError('Enter a finite nonnegative clearance.')\n"
        "            except ValueError as e:return messagebox.showerror('Clearance',str(e),parent=w)\n"
        "            for key in ks:\n"
        "                if remove:values.pop(key,None)\n"
        "                else:values[key]=n\n"
        "            redraw()\n"
        "        ttk.Button(f,text='Set selected pairs',command=set_selected).pack(side='left',padx=3);ttk.Button(f,text='Use default',command=lambda:set_selected(True)).pack(side='left')\n"
        "        table=ttk.Frame(w);table.pack(fill='both',expand=True,padx=8,pady=5);tree=ttk.Treeview(table,columns=('pair','minimum','state'),show='headings',height=8);scroll=ttk.Scrollbar(table,orient='vertical',command=tree.yview);tree.configure(yscrollcommand=scroll.set);scroll.pack(side='right',fill='y');tree.pack(fill='both',expand=True)\n"
        "        for k,n,width in [('pair','Object pair',285),('minimum','Custom mm',95),('state','Rule',235)]:tree.heading(k,text=n);tree.column(k,width=width)\n"
        "        tree.tag_configure('selected',background='#e2efff')\n"
        "        def select_row(e):\n"
        "            item=tree.selection()\n"
        "            if not item:return\n"
        "            a,b=item[0].split(' / ')\n"
        "            for k,v in sel.items():v.set(k in (a,b))\n"
        "            if item[0] in values:amount.set(str(values[item[0]]))\n"
        "            redraw()\n"
        "        tree.bind('<Double-1>',select_row)\n"
        "        self.note(w,'Pair values are absolute surface-to-surface gaps and replace the global default; they can reduce or increase it. TAB / roll cage retains the separate 20 mm grace envelope; an optional pair value is measured beyond that envelope. TAB / Rib applies to all ribs. Different-plane ordinary link pairs remain excluded; non-carrier TAB / link pairs are always checked. Joint spacing is configured separately under Requirements → Mounting.')\n"
        "        def apply():\n"
        "            try:\n"
        "                n=float(default.get())\n"
        "                if n<0 or not math.isfinite(n):raise ValueError('Global default must be finite and nonnegative.')\n"
        "                saved=normalize_clearances(mode,values)\n"
        "            except ValueError as e:return messagebox.showerror('Clearance',str(e),parent=w)\n"
        "            self.threshold.set(str(n));self.pair_clearances[mode]=saved;self.settings_changed();self.save_state();w.destroy()\n"
        "        f=self.row(w);ttk.Button(f,text='Cancel',command=w.destroy).pack(side='right');ttk.Button(f,text='Apply clearances',command=apply).pack(side='right',padx=5);redraw();w.grab_set()\n"
        "\n"
        "    def pose_contact_report(self):\n"
        "        r=self.current();s=self.settings();m=self.mechanism\n"
        "        if r is None:raise ValueError('Current angle is unreachable.')\n"
        "        theta=self.angle.get() if self.drive.get()=='Mechanism' else (0 if all(abs(v.get())<EPS for v in self.manual) else 1)\n"
        "        return pose_contact_report(self.collision_geometry(),r,theta,s,m)\n"
        "\n"
        "    def inspect_contacts(self):\n"
        "        w=tk.Toplevel(self.root);w.title('Current pose collision inspector');w.geometry('1020x580');w.transient(self.root)\n"
        "        self.note(w,'Raw contact = before local pin allowance. An inward shared-pin touch may be allowed; an outward departure or crossing is a failure. Effective contact = geometry actually checked by the solver. Red X marks violations; purple rings mark the selected pair, including exempt raw contact. Dashed ground references are not physical members.')\n"
        "        heading=tk.StringVar();ttk.Label(w,textvariable=heading).pack(anchor='w',padx=8)\n"
        "        cols=('pair','status','planes','scope','raw','distance','required','reason');tree=ttk.Treeview(w,columns=cols,show='headings',height=14);tree.pack(fill='both',expand=True,padx=8,pady=4)\n"
        "        for k,n,width in zip(cols,('Pair','Verdict','Assigned planes','Check scope','Raw gap mm','Checked gap mm','Required mm','Reason'),(205,90,110,160,90,105,95,300)):tree.heading(k,text=n);tree.column(k,width=width)\n"
        "        hs=ttk.Scrollbar(w,orient='horizontal',command=tree.xview);hs.pack(fill='x',padx=8);tree.configure(xscrollcommand=hs.set)\n"
        "        tree.tag_configure('FAIL',foreground='#b91c1c');tree.tag_configure('EXEMPT',foreground='#777777')\n"
        "        def update():\n"
        "            tree.delete(*tree.get_children())\n"
        "            try:rows=self.pose_contact_report();heading.set(f'TAB {self.angle.get():.2f}° | {sum(r[\"status\"]==\"FAIL\" for r in rows)} failed pairs | {len(rows)} total pairs')\n"
        "            except Exception as e:heading.set(str(e));return\n"
        "            fmt=lambda v:'—' if v is None else f'{v:.4g}'\n"
        "            for row in sorted(rows,key=lambda r:(r['status']!='FAIL',not r['raw_contact'],r['pair'])):\n"
        "                tree.insert('','end',iid=row['pair'],values=(row['pair'],row['status'],row['plane_a']+' / '+row['plane_b'],row['scope'],fmt(row['raw_gap']),fmt(row['gap']),fmt(row['required']),row['reason']),tags=(row['status'],))\n"
        "        def select(e):\n"
        "            item=tree.selection()\n"
        "            if item:self._inspection_pair=item[0];self.highlight_inspection(item[0])\n"
        "        def clear():self._inspection_pair=None;self.refresh()\n"
        "        def close():clear();w.destroy()\n"
        "        tree.bind('<<TreeviewSelect>>',select);f=self.row(w);ttk.Button(f,text='Refresh current pose',command=update).pack(side='left');ttk.Button(f,text='Clear highlight',command=clear).pack(side='left',padx=5);ttk.Button(f,text='Export diagnostic ZIP',command=self.export_diagnostics).pack(side='left');ttk.Button(f,text='Close',command=close).pack(side='right');w.protocol('WM_DELETE_WINDOW',close);update()\n"
        "\n"
        "    def highlight_inspection(self,key,redraw=True):\n"
        "        live=next((r for r in getattr(self,'_live_rows',[]) if r['pair']==key),None)\n"
        "        if live is not None:\n"
        "            pts=live['points'];self._inspection_mark.set_data(*np.asarray(pts).T if pts else ([],[]));self._inspection_mark.set_visible(bool(pts));self._inspection_lines.set_segments([pts[:2]] if live['kind']!='Contact / overlap' and len(pts)==2 else [])\n"
        "            if redraw:self.canvas.draw_idle()\n"
        "            return\n"
        "        try:\n"
        "            row=next(r for r in self.pose_contact_report() if r['pair']==key);pts=(row['effective_points'] or row['nearest_points']) if row['status']=='FAIL' else (row['raw_points'] or row['effective_points'] or row['nearest_points'])\n"
        "            self._inspection_mark.set_data(*np.asarray(pts).T if pts else ([],[]));self._inspection_mark.set_visible(bool(pts))\n"
        "            self._inspection_lines.set_segments([pts[:2]] if len(pts)==2 else [])\n"
        "        except (ValueError,StopIteration):self._inspection_mark.set_visible(False);self._inspection_lines.set_segments([])\n"
        "        if redraw:self.canvas.draw_idle()\n"
        "\n"
        "    def export_diagnostics(self):\n"
        "        import zipfile, platform, traceback\n"
        "        from importlib.metadata import version,PackageNotFoundError\n"
        "        self.stop_play()\n"
        "        base=self.folder/'TAB_Hinge_Diagnostics'\n"
        "        try:base.mkdir(parents=True,exist_ok=True)\n"
        "        except OSError as e:return self.status.set('Cannot create diagnostics folder: '+str(e))\n"
        "        stamp=datetime.now().strftime('%Y%m%d_%H%M%S_%f');out=base/f'TAB_Hinge_Diagnostic_{stamp}.zip'\n"
        "        # Capture live state even if unapplied or unsaved values are invalid. Do not mutate project saves.\n"
        "        def capture(fn):\n"
        "            try:return fn()\n"
        "            except Exception:return {'error':traceback.format_exc()}\n"
        "        pose=capture(self.current);m=self.mechanism\n"
        "        def plain(x):\n"
        "            if isinstance(x,np.ndarray):return x.tolist()\n"
        "            if isinstance(x,np.generic):return x.item()\n"
        "            raise TypeError(type(x).__name__)\n"
        "        def versions():\n"
        "            result={}\n"
        "            for k in ('numpy','pandas','matplotlib','shapely','scipy','pillow'):\n"
        "                try:result[k]=version(k)\n"
        "                except PackageNotFoundError:result[k]='not installed'\n"
        "            return result\n"
        "        data={'version':'V32.3','timestamp':datetime.now().isoformat(),'python':sys.version,'platform':platform.platform(),'packages':versions(),'scale':SCALE,'origin_csv_mm':self.origin.tolist(),'geometry_hash':self.geometry_hash,'geometry_snapshot':capture(self.snapshot),'settings':capture(self.settings),'requirements_fields':{k:v.get() for k,v in self.fields19.items()},'scan_fields':{k:getattr(self,k).get() for k in ('lo','hi','step','target','threshold','link_half_width','obstacle_half_width','joint_relief_radius','unassigned','seam','live','show_fail_samples')},'mechanism':None if m is None else {'mode':m.mode,'points':m.serial(),'vehicle_points':{k:vehicle(v,self.c19).tolist() for k,v in m.p.items()}},'selected_joint':self.selected_joint.get(),'refine_step':self.refine_step.get(),'drive':self.drive.get(),'angle':self.angle.get(),'manual':capture(lambda:[v.get() for v in self.manual]),'pivot':self.pivot.tolist(),'pose':pose,'scan_result':self.scan_result,'live_status':self.quick_collision.get(),'diagnostic_text':self.collision_label.get(),'current_contacts':capture(self.pose_contact_report),'live_failure_rows':self._live_rows,'collision_geometry_wkt':capture(lambda:{k:g.wkt for k,g in self.collision_geometry().items()}),'label_offsets':self._label_offsets,'measurements':self.measurements,'show_labels':self.show_labels.get(),'show_links':self.show_links.get(),'show_uca':self.show_uca.get(),'show_regions':self.show19.get(),'show_ribs':self.show_ribs.get(),'rib_draft':self.rib_draft(),'rib_contact':self.rib_contact.get(),'show_ground_reference':self.show_ground_ref.get(),'axes_limits':[self.ax.get_xlim(),self.ax.get_ylim()]}\n"
        "        try:\n"
        "            with zipfile.ZipFile(out,'w',zipfile.ZIP_DEFLATED) as z:\n"
        "                z.writestr('diagnostic.json',json.dumps(data,indent=2,default=plain))\n"
        "                z.writestr('README.txt','V32.3 diagnostic snapshot. diagnostic.json is the live state, including exact current pose and raw/effective contact verdicts. Saved files may differ. Ground reference AD/AG is not a physical link. Review the ZIP before sharing; contains the classified section geometry, joint coordinates and saved candidate/preset files. No automatic upload.\\n')\n"
        "                z.write(self.folder/'TAB_Hinge_Section.csv','TAB_Hinge_Section.csv')\n"
        "                z.write(Path(__file__),'TAB_Hinge_Viewer_V32_3.py')\n"
        "                for p in (self.statefile,self.config19,self.designfile,self.presets_file,self.boundary_presets_file,self.label_path,self.folder/'TAB_Hinge_V32_Errors.log'):\n"
        "                    if p.exists():z.write(p,'saved/'+p.name)\n"
        "                try:\n"
        "                    from io import BytesIO\n"
        "                    buf=BytesIO();self.fig.savefig(buf,format='png',dpi=140);z.writestr('current_plot.png',buf.getvalue())\n"
        "                except Exception:z.writestr('plot_error.txt',traceback.format_exc())\n"
        "            self.status.set('Diagnostics exported: '+str(out.resolve()));self.open_folder(base)\n"
        "        except Exception as e:self.status.set('Diagnostic export failed: '+str(e))\n"
        "\n"
        "    def close_viewer(self):\n"
        "        if self._refine_cancel is not None:self._refine_cancel.set()\n"
        "        super().close_viewer()\n"
        "\n"
        "def prepare_v32(folder):\n"
        "    \"\"\"Create V32 files from V31 without overwriting the V31 baseline.\"\"\"\n"
        "    import shutil\n"
        "    folder=Path(folder);prepare_v31(folder)\n"
        "    pairs=[\n"
        "        ('TAB_Hinge_Groups_V31.json','TAB_Hinge_Groups_V32.json'),\n"
        "        ('TAB_Hinge_Designs_V31.json','TAB_Hinge_Designs_V32.json'),\n"
        "        ('TAB_Hinge_Geometry_Presets_V31.json','TAB_Hinge_Geometry_Presets_V32.json'),\n"
        "        ('TAB_Hinge_Boundary_Presets_V31.json','TAB_Hinge_Boundary_Presets_V32.json'),\n"
        "        ('TAB_Hinge_Label_Layout_V31.json','TAB_Hinge_Label_Layout_V32.json'),\n"
        "    ]\n"
        "    for old_name,new_name in pairs:\n"
        "        old,new=folder/old_name,folder/new_name\n"
        "        if new.exists() or not old.exists():continue\n"
        "        if old_name=='TAB_Hinge_Designs_V31.json':\n"
        "            data=json.loads(old.read_text(encoding='utf-8'))\n"
        "            for design in data.get('designs',[]):design['signature']='V32_RESCAN_REQUIRED'\n"
        "            App.write_json(new,data)\n"
        "        else:shutil.copy2(old,new)\n"
        "    settings=folder/'TAB_Hinge_V32_Settings.json'\n"
        "    if not settings.exists():\n"
        "        old=folder/'TAB_Hinge_V31_Settings.json'\n"
        "        data=upgrade32(json.loads(old.read_text(encoding='utf-8'))) if old.exists() else upgrade32(copy.deepcopy(DEFAULT19))\n"
        "        App.write_json(settings,data)\n"
        "\n"
        "\n"
        "class ViewerV32(ViewerV30):\n"
        "    def __init__(self,root,folder=None):\n"
        "        folder=Path(folder or Path(__file__).resolve().parent)\n"
        "        prepare_v32(folder)\n"
        "        super().__init__(root,folder)\n"
        "        self.root.title('Blue Sky Solar | TAB hinge V32.3 — proportional mechanism scaling')\n"
        "        if self.mechanism is not None:self._adopt_upward_direction(self.mechanism,save=False)\n"
        "        self.status.set('V32.3: all-pivot scaling with a best-fit TAB path centre; candidate loading fix retained.')\n"
        "        self.refresh_files()\n"
        "\n"
        "    def _adopt_upward_direction(self,m,save=False):\n"
        "        try:metrics=initial_opening_metrics(m,self.c19,self.collision_geometry())\n"
        "        except (ValueError,KeyError,TypeError):return None\n"
        "        sign=metrics.get('initial_opening_sign')\n"
        "        if sign is not None and sign!=self.c19.get('direction'):\n"
        "            self.c19['direction']=sign\n"
        "            if hasattr(self,'sync_motion'):self.sync_motion()\n"
        "            if save:self.changed19()\n"
        "        return metrics\n"
        "\n"
        "    def install_mechanism(self,m,repair_joint=None):\n"
        "        super().install_mechanism(m,repair_joint=repair_joint)\n"
        "        metrics=self._adopt_upward_direction(m,save=True)\n"
        "        if metrics is None:return\n"
        "        if metrics.get('initial_opening_upward'):\n"
        "            self.status.set(f\"{m.mode} configured; opening sign {metrics['initial_opening_sign']:+d} initially raises the TAB by {metrics['initial_opening_dz']:.4g} mm per 0.5°. Run a fresh collision scan.\")\n"
        "        else:self.status.set('Mechanism configured, but neither initial TAB-angle direction raises the TAB. Optimizer will reject it.')\n"
        "\n"
        "    def scale_current_mechanism(self):\n"
        "        if self.mechanism is None:return self.status.set('Configure or load a mechanism first.')\n"
        "        factor=simpledialog.askfloat('Scale mechanism','Uniform factor for ALL joints, including grounded pivots. Example: 0.90 shortens every link by 10%. The vehicle and TAB skin stay full size.',initialvalue=0.90,minvalue=0.10,maxvalue=3.0,parent=self.root)\n"
        "        if factor is None:return\n"
        "        try:\n"
        "            original=self.mechanism\n"
        "            end=float(self.c19['direction'])*float(self.c19['target'])\n"
        "            samples=scale_path_samples(original,end)\n"
        "            use_fit=messagebox.askyesnocancel('Scale centre','Yes: best-fit centre to minimize TAB path displacement, adjusted if necessary for mounting constraints.\\nNo: centre of the grounded pivots.\\nCancel: leave the mechanism unchanged.',parent=self.root)\n"
        "            if use_fit is None:return\n"
        "            geo=self.collision_geometry()\n"
        "            direction=1 if end>0 else -1\n"
        "            def validate(candidate):\n"
        "                settings=self.settings();settings.update(v19=hinge_side_config(self.c19,candidate),mode19=candidate.mode,planes=self.active_planes(candidate.mode))\n"
        "                self.validate_region(candidate.p,settings)\n"
        "                metrics=initial_opening_metrics(candidate,self.c19,geo)\n"
        "                dz=metrics['initial_opening_deltas'].get(str(direction))\n"
        "                if dz is None or dz<=1e-6:\n"
        "                    raise ValueError('Scaled mechanism does not initially raise the TAB in the original operating direction.')\n"
        "            adjusted=False\n"
        "            if use_fit:anchor,candidate,adjusted=feasible_scale_centre(original,samples,factor,validate)\n"
        "            else:\n"
        "                anchor=np.mean([original.p[k] for k in sorted(ground_joint_keys(original.mode))],axis=0)\n"
        "                candidate=Mechanism(original.mode,scale_mechanism_points(original.mode,original.serial(),factor,anchor))\n"
        "                validate(candidate)\n"
        "            dz=initial_opening_metrics(candidate,self.c19,geo)['initial_opening_deltas'][str(direction)]\n"
        "            deviation=scale_path_deviation(candidate,samples)\n"
        "            if deviation['count']!=len(samples):raise ValueError('The scaled mechanism lost a sampled pose on the original operating branch.')\n"
        "            before=moving_link_length(original);after=moving_link_length(candidate)\n"
        "            change=100.*(after-before)/before if before>EPS else 0.\n"
        "            anchor_yz=vehicle(anchor,self.c19)\n"
        "            ground=sorted(ground_joint_keys(candidate.mode))\n"
        "            displacement=max(float(np.linalg.norm(candidate.p[k]-original.p[k])) for k in ground)\n"
        "            coverage='Original target sampled.' if samples and abs(samples[-1][0]-end)<1e-7 else 'Original path does not reach target at the sampled angles; comparison covers reachable samples only.'\n"
        "            detail=(f\"Scale factor: {factor:.4g} | all joints scaled\\n\"\n"
        "                    f\"Centre ({'placement-adjusted fit' if adjusted else 'best-fit' if use_fit else 'ground centroid'}): Y {anchor_yz[0]:.1f}, Z {anchor_yz[1]:.1f} mm\\n\"\n"
        "                    f\"Ground pivots {', '.join(ground)} move up to {displacement:.2f} mm\\n\"\n"
        "                    f\"Moving-link centreline length: {before:.2f} → {after:.2f} mm ({change:+.1f}%)\\n\"\n"
        "                    f\"Initial upward TAB ΔZ: {dz:.4g} mm per 0.5° (same opening sign)\\n\"\n"
        "                    f\"TAB path deviation: RMS {deviation['rms']:.2f} mm; max {deviation['maximum']:.2f} mm; last sampled pose {deviation['endpoint']:.2f} mm\\n\"\n"
        "                    f\"{coverage}\\n\\n\"\n"
        "                    'Link ratios and angular motion are preserved; full-size TAB translation can change. Apply? A fresh collision scan is required.')\n"
        "            if not messagebox.askyesno('Apply proportional scale',detail,parent=self.root):return\n"
        "            # Preserve the original opening branch even if both directions rise.\n"
        "            self.install_mechanism(candidate)\n"
        "            self.c19['direction']=direction;self.active_design=None;self.sync_motion();self.invalidate();self.update_traces();self.refresh();self.save_state()\n"
        "            self.status.set(f'Uniform scale {factor:.4g} applied to all pivots. Moving-link length {before:.1f} → {after:.1f} mm. Max sampled TAB path deviation {deviation[\"maximum\"]:.1f} mm. Run a fresh collision scan.')\n"
        "        except (ValueError,KeyError,TypeError,OSError) as e:messagebox.showerror('Cannot scale mechanism',str(e),parent=self.root)\n"
        "\n"
        "\n"
        "if __name__=='__main__':\n"
        "    root=tk.Tk()\n"
        "    try:app=ViewerV32(root)\n"
        "    except Exception as exc:\n"
        "        messagebox.showerror('Viewer startup failed',str(exc),parent=root);root.destroy();raise\n"
        "    root.mainloop()\n"
    ),
    4: (
        "\"\"\"V32.4 collaboration and compact refinement extension of tested V32.3.\"\"\"\n"
        "from pathlib import Path\n"
        "import argparse, copy, hashlib, json, math, os, queue, shutil, subprocess, sys, tempfile, threading, uuid, zipfile\n"
        "from datetime import datetime, timezone\n"
        "import tkinter as tk\n"
        "from tkinter import ttk, filedialog, messagebox, simpledialog\n"
        "import numpy as np\n"
        "import TAB_Hinge_Viewer_V32_3 as core\n"
        "\n"
        "VERSION = 'V32.4'\n"
        "CSV = 'TAB_Hinge_Section.csv'\n"
        "PROJECT_FILES = (CSV, 'TAB_Hinge_Groups_V32.json', 'TAB_Hinge_Designs_V32.json',\n"
        "    'TAB_Hinge_V32_Settings.json', 'TAB_Hinge_Geometry_Presets_V32.json',\n"
        "    'TAB_Hinge_Boundary_Presets_V32.json', 'TAB_Hinge_Label_Layout_V32.json')\n"
        "REPORT_FILES = ('bug_report.json', 'bug_screenshot.png')\n"
        "MAX_FILE = 64 * 1024 * 1024\n"
        "MAX_TOTAL = 128 * 1024 * 1024\n"
        "LIB_DIR = 'designs'\n"
        "\n"
        "\n"
        "def json_bytes(obj):\n"
        "    return json.dumps(obj, indent=2, ensure_ascii=False, allow_nan=False).encode('utf-8')\n"
        "\n"
        "\n"
        "def digest(data):\n"
        "    return hashlib.sha256(data).hexdigest()\n"
        "\n"
        "\n"
        "def checked_json(data):\n"
        "    def bad(value): raise ValueError('Nonfinite JSON value: '+value)\n"
        "    return json.loads(data.decode('utf-8-sig'), parse_constant=bad)\n"
        "\n"
        "\n"
        "def check_project_payload(files):\n"
        "    if CSV not in files: raise ValueError('Project has no section CSV.')\n"
        "    from io import BytesIO\n"
        "    df = core.pd.read_csv(BytesIO(files[CSV]))\n"
        "    if not {'CurveID','X','Y'} <= set(df.columns) or df.empty or df['CurveID'].isna().any():\n"
        "        raise ValueError('CSV must contain CurveID, X and Y rows.')\n"
        "    if not np.isfinite(df[['X','Y']].to_numpy(float)).all(): raise ValueError('Invalid CSV coordinates.')\n"
        "    ids = set(map(str,df['CurveID'].unique()))\n"
        "    for name,data in files.items():\n"
        "        if not name.endswith('.json'): continue\n"
        "        obj=checked_json(data)\n"
        "        if not isinstance(obj,dict): raise ValueError(f'{name}: expected JSON object.')\n"
        "        if name == PROJECT_FILES[1]:\n"
        "            if obj.get('geometry_hash') != digest(files[CSV]) or obj.get('scale') != core.SCALE:\n"
        "                raise ValueError('Saved project does not match CSV hash or scale.')\n"
        "            a=obj.get('assignments',{})\n"
        "            if set(a)!=ids or any(v not in core.COLORS for v in a.values()) or not set(obj.get('deleted',[]))<=ids:\n"
        "                raise ValueError('Saved curve assignments do not match CSV.')\n"
        "            if obj.get('mechanism'):\n"
        "                m=obj['mechanism'];core.Mechanism(m['mode'],m['points'])\n"
        "        if name == PROJECT_FILES[2]:\n"
        "            if not isinstance(obj.get('designs'),list): raise ValueError('Invalid candidate library.')\n"
        "            for d in obj['designs']: validate_candidate(d)\n"
        "        if name == PROJECT_FILES[3]: core.upgrade32(copy.deepcopy(obj))\n"
        "    return ids\n"
        "\n"
        "\n"
        "def export_project(folder, output, report=None):\n"
        "    folder,output=Path(folder),Path(output)\n"
        "    files={n:(folder/n).read_bytes() for n in PROJECT_FILES if (folder/n).is_file()}\n"
        "    if report: files.update({n:b for n,b in report.items() if n in REPORT_FILES})\n"
        "    if any(len(v)>MAX_FILE for v in files.values()) or sum(map(len,files.values()))>MAX_TOTAL: raise ValueError('Project exceeds export size limit.')\n"
        "    check_project_payload(files)\n"
        "    manifest={'format':'tab-hinge-project','schema':1,'version':VERSION,'files':{n:digest(b) for n,b in files.items()}}\n"
        "    with tempfile.NamedTemporaryFile(dir=output.parent,suffix='.zip',delete=False) as temp: tmp=Path(temp.name)\n"
        "    try:\n"
        "        with zipfile.ZipFile(tmp,'w',zipfile.ZIP_DEFLATED) as z:\n"
        "            z.writestr('manifest.json',json_bytes(manifest))\n"
        "            for n,b in files.items(): z.writestr(n,b)\n"
        "        os.replace(tmp,output)\n"
        "    finally: tmp.unlink(missing_ok=True)\n"
        "    return output\n"
        "\n"
        "\n"
        "def read_project(archive):\n"
        "    allowed=set(PROJECT_FILES+REPORT_FILES+('manifest.json',))\n"
        "    with zipfile.ZipFile(archive) as z:\n"
        "        infos=z.infolist();names=[i.filename for i in infos]\n"
        "        if len(names)!=len(set(names)) or not set(names)<=allowed or 'manifest.json' not in names:\n"
        "            raise ValueError('Unexpected, duplicate or unsafe archive entries.')\n"
        "        if any(i.file_size>MAX_FILE for i in infos) or sum(i.file_size for i in infos)>MAX_TOTAL: raise ValueError('Archive exceeds size limit.')\n"
        "        manifest=checked_json(z.read('manifest.json'))\n"
        "        if not isinstance(manifest,dict) or manifest.get('format')!='tab-hinge-project' or manifest.get('schema')!=1:\n"
        "            raise ValueError('Unsupported project ZIP format.')\n"
        "        expected=manifest.get('files')\n"
        "        if not isinstance(expected,dict) or set(expected)!=set(names)-{'manifest.json'}: raise ValueError('Incomplete project manifest.')\n"
        "        files={n:z.read(n) for n in expected}\n"
        "        if any(digest(b)!=expected[n] for n,b in files.items()): raise ValueError('Project checksum mismatch.')\n"
        "    check_project_payload(files)\n"
        "    return files\n"
        "\n"
        "\n"
        "def import_project(archive,destination):\n"
        "    destination=Path(destination)\n"
        "    if destination.exists(): raise ValueError('Choose a new folder; existing projects are never overwritten.')\n"
        "    files=read_project(archive)\n"
        "    destination.parent.mkdir(parents=True,exist_ok=True)\n"
        "    staging=Path(tempfile.mkdtemp(prefix='.tab-import-',dir=destination.parent))\n"
        "    try:\n"
        "        for n,b in files.items(): (staging/n).write_bytes(b)\n"
        "        if destination.exists(): raise ValueError('Destination already exists.')\n"
        "        staging.rename(destination)\n"
        "    finally:\n"
        "        if staging.exists(): shutil.rmtree(staging)\n"
        "    return destination\n"
        "\n"
        "\n"
        "def validate_candidate(d):\n"
        "    if not isinstance(d,dict) or not isinstance(d.get('name'),str) or not d['name'].strip(): raise ValueError('Invalid candidate name.')\n"
        "    if d.get('mode') not in core.JOINTS or set(d.get('points',{}))!=set(core.JOINTS[d['mode']]): raise ValueError('Invalid candidate topology or joints.')\n"
        "    core.Mechanism(d['mode'],d['points'])\n"
        "    r=d.get('metrics'); b=r.get('best') if isinstance(r,dict) else None\n"
        "    if not isinstance(b,dict) or not isinstance(r.get('settings'),dict) or any(k not in b for k in ('safe','clear','quality')) or 'hits' not in r:\n"
        "        raise ValueError('Candidate lacks scan metrics.')\n"
        "    for v in (b['safe'],b['clear'],b['quality'],r['hits']):\n"
        "        if v is not None and (not isinstance(v,(int,float)) or not math.isfinite(v)): raise ValueError('Invalid candidate metric.')\n"
        "    if not isinstance(d.get('signature'),str): raise ValueError('Missing candidate signature.')\n"
        "    # Validate fields the existing candidate loader and comparison UI require.\n"
        "    if not {'direction','first','stopped'}<=set(b) or not {'target','threshold','unassigned','seam'}<=set(r['settings']):\n"
        "        raise ValueError('Candidate is missing required motion settings or metrics.')\n"
        "    st=r['settings']\n"
        "    for key in ('target','threshold'):\n"
        "        if not isinstance(st[key],(int,float)) or not math.isfinite(st[key]):raise ValueError('Nonfinite motion setting.')\n"
        "    if not 0<st['target']<=180 or st['threshold']<0:raise ValueError('Invalid opening target or clearance.')\n"
        "    if st.get('drive_coordinate')=='TAB':\n"
        "        try:lo,hi,step=map(float,(st['lo'],st['hi'],st['step']))\n"
        "        except (KeyError,ValueError,TypeError):raise ValueError('Missing motion range.')\n"
        "        if not -180<=lo<=0<=hi<=180 or not .1<=step<=10:raise ValueError('Invalid motion range.')\n"
        "    core.normalized_planes(d['mode'],st.get('planes'));core.normalize_clearances(d['mode'],st.get('pair_clearances'))\n"
        "    if b['first'] is not None and (not isinstance(b['first'],dict) or not {'groups','angle'}<=set(b['first'])):raise ValueError('Invalid first failure.')\n"
        "    return d\n"
        "\n"
        "\n"
        "def shared_record(d,geometry_hash):\n"
        "    validate_candidate(d)\n"
        "    if d['mode']!='4-bar': raise ValueError('Shared library currently supports four-bars.')\n"
        "    if d.get('shared_id'):raise ValueError('Already shared; save a revision with a new name to publish again.')\n"
        "    p=d.get('geometry_snapshot')\n"
        "    if not isinstance(p,dict) or p.get('geometry_hash')!=geometry_hash or p.get('scale')!=core.SCALE:\n"
        "        raise ValueError('Save a fresh candidate with its geometry snapshot first.')\n"
        "    # Do not send detailed diagnostic marks, WKT, or raw vehicle CSV.\n"
        "    r=copy.deepcopy(d['metrics']);r.pop('marks',None)\n"
        "    candidate=copy.deepcopy(d);candidate['metrics']=r;candidate['shortlist']=False\n"
        "    record={'format':'tab-hinge-candidate','schema':1,'geometry_hash':geometry_hash,'scale':core.SCALE,\n"
        "            'created':datetime.now(timezone.utc).isoformat(),'candidate':candidate}\n"
        "    record['id']=digest(json_bytes(candidate))\n"
        "    return record\n"
        "\n"
        "\n"
        "def merge_shared(local,records,geometry_hash,validator=lambda d:None):\n"
        "    result=copy.deepcopy(local); names={d['name'] for d in result};known={d.get('shared_id') for d in result}\n"
        "    for d in result:\n"
        "        try:known.add(shared_record(d,geometry_hash)['id'])\n"
        "        except (ValueError,TypeError,KeyError):pass\n"
        "    added=0;skipped=[]\n"
        "    for rec in records:\n"
        "        try:\n"
        "            if not isinstance(rec,dict) or rec.get('format')!='tab-hinge-candidate' or rec.get('schema')!=1:raise ValueError('Unsupported candidate format.')\n"
        "            if rec.get('geometry_hash')!=geometry_hash or rec.get('scale')!=core.SCALE:raise ValueError('Different geometry or scale.')\n"
        "            d=copy.deepcopy(rec['candidate']);validate_candidate(d)\n"
        "            if d['mode']!='4-bar' or rec.get('id')!=digest(json_bytes(d)):raise ValueError('Invalid topology or checksum.')\n"
        "            if rec['id'] in known:continue\n"
        "            validator(d)\n"
        "            name=d['name'];n=2\n"
        "            while d['name'] in names:d['name']=f'{name} (shared {n})';n+=1\n"
        "            d['shared_id']=rec['id'];d['signature']='V32.4_SHARED_RESCAN_REQUIRED';d['shortlist']=False\n"
        "            result.append(d);known.add(rec['id']);names.add(d['name']);added+=1\n"
        "        except (ValueError,TypeError,KeyError,AttributeError,OverflowError) as e:skipped.append(str(e))\n"
        "    return result,added,skipped\n"
        "\n"
        "\n"
        "def git(repo,*args):\n"
        "    env=dict(os.environ,GIT_TERMINAL_PROMPT='0')\n"
        "    p=subprocess.run(['git','-C',str(repo),*args],capture_output=True,text=True,timeout=60,env=env)\n"
        "    if p.returncode:raise ValueError((p.stderr or p.stdout or 'Git command failed').strip())\n"
        "    return p.stdout.strip()\n"
        "\n"
        "\n"
        "def check_repo(repo):\n"
        "    repo=Path(repo).resolve()\n"
        "    if Path(git(repo,'rev-parse','--show-toplevel')).resolve()!=repo:raise ValueError('Select the root of a dedicated library clone.')\n"
        "    remote=git(repo,'remote','get-url','origin')\n"
        "    from urllib.parse import urlsplit\n"
        "    if remote.startswith('git@github.com:'): path=remote.split(':',1)[1]\n"
        "    else:\n"
        "        u=urlsplit(remote)\n"
        "        if u.hostname!='github.com' or u.scheme not in ('https','ssh'):raise ValueError('Use a GitHub HTTPS or SSH remote.')\n"
        "        path=u.path.lstrip('/')\n"
        "    path=path.removesuffix('.git').rstrip('/').lower()\n"
        "    if len(path.split('/'))!=2 or path=='axelpengineering/axelpengineering':raise ValueError('Use a dedicated GitHub design-library repository, not the public portfolio.')\n"
        "    if git(repo,'status','--porcelain'):raise ValueError('Library clone has uncommitted changes. Commit or resolve them first.')\n"
        "    return remote\n"
        "\n"
        "\n"
        "def pull_library(repo):\n"
        "    check_repo(repo);git(repo,'pull','--ff-only')\n"
        "    directory=Path(repo)/LIB_DIR\n"
        "    records=[];errors=[]\n"
        "    if directory.is_symlink():raise ValueError('Library directory must not be a symbolic link.')\n"
        "    for f in sorted(directory.glob('*.json'))[:2000]:\n"
        "        try:\n"
        "            if f.is_symlink() or f.stat().st_size>MAX_FILE:raise ValueError('Unsafe candidate file.')\n"
        "            records.append(checked_json(f.read_bytes()))\n"
        "        except (OSError,ValueError) as e:errors.append(f'{f.name}: {e}')\n"
        "    return records,errors\n"
        "\n"
        "\n"
        "def publish_library(repo,record):\n"
        "    check_repo(repo);git(repo,'pull','--ff-only')\n"
        "    directory=Path(repo)/LIB_DIR\n"
        "    if directory.is_symlink():raise ValueError('Library directory must not be a symbolic link.')\n"
        "    directory.mkdir(exist_ok=True)\n"
        "    name=record['id']+'.json'\n"
        "    if len(record['id'])!=64 or any(c not in '0123456789abcdef' for c in record['id']):raise ValueError('Invalid design ID.')\n"
        "    dest=directory/name\n"
        "    if dest.exists():\n"
        "        if dest.is_symlink():raise ValueError('Unsafe library file.')\n"
        "        old=checked_json(dest.read_bytes())\n"
        "        if old.get('id')!=record['id'] or digest(json_bytes(old.get('candidate')))!=record['id']:raise ValueError('Existing design ID conflict.')\n"
        "        git(repo,'push')  # also retry an existing unpushed local commit\n"
        "        return 'Already present (synchronized)'\n"
        "    dest.write_bytes(json_bytes(record))\n"
        "    git(repo,'add','--',f'{LIB_DIR}/{name}')\n"
        "    git(repo,'commit','-m','Share four-bar candidate '+record['id'][:12],'--',f'{LIB_DIR}/{name}')\n"
        "    git(repo,'push')  # no force; if rejected, preserve commit for manual reconciliation\n"
        "    return 'Published '+record['id'][:12]\n"
        "\n"
        "\n"
        "def zoom_limits(limits,factor,center=None):\n"
        "    a,b=map(float,limits);center=(a+b)/2 if center is None else float(center)\n"
        "    if not all(map(math.isfinite,(a,b,center,factor))) or factor<=0:raise ValueError('Invalid zoom.')\n"
        "    return center+(a-center)*factor,center+(b-center)*factor\n"
        "\n"
        "\n"
        "def shape_points(kind,center,width,height,config):\n"
        "    center=np.asarray(center,float);width=float(width);height=float(height)\n"
        "    if center.shape!=(2,) or not np.isfinite(center).all() or not all(math.isfinite(x) and x>0 for x in (width,height)):raise ValueError('Enter finite coordinates and positive dimensions.')\n"
        "    if kind=='Rectangle': points=center+np.array([[-width,-height],[width,-height],[width,height],[-width,height]])/2\n"
        "    elif kind=='Ellipse':\n"
        "        a=np.linspace(0,2*np.pi,64,endpoint=False);points=center+np.column_stack([np.cos(a)*width/2,np.sin(a)*height/2])\n"
        "    else:raise ValueError('Unknown shape type.')\n"
        "    return core.drawing(points,config).tolist()\n"
        "\n"
        "\n"
        "def compact_search(m,settings,geo,budget=24,step=10.,seed=42,locks=None,cancel=None,progress=lambda n,k:None):\n"
        "    \"\"\"Local mixed scale/pivot search; every accepted candidate passes the fine scan.\"\"\"\n"
        "    if not 1<=int(budget)<=500 or not math.isfinite(step) or step<=0:raise ValueError('Budget 1–500 and positive step required.')\n"
        "    s=copy.deepcopy(settings);s['step']=min(.5,float(s['step']));s['auto_upward_direction']=False\n"
        "    e=core.Engine19(geo);rng=np.random.default_rng(seed);locks=locks or {};original=m.serial();best=None;best_r=None;near=None;near_rank=None;seen=set();failures={}\n"
        "    def evaluate(p):\n"
        "        nonlocal best,best_r,near,near_rank\n"
        "        key=tuple(round(v,6) for k in m.p for v in p[k])\n"
        "        if key in seen:return\n"
        "        seen.add(key)\n"
        "        try:\n"
        "            candidate=core.Mechanism(m.mode,p);r=e.evaluate(candidate,s)\n"
        "            if not core.full_range_feasible(r):\n"
        "                failures['Motion/clearance'] = failures.get('Motion/clearance',0)+1\n"
        "                b=r.get('best',{});rank=(float(b.get('safe',0)), -float(r.get('hits',0)), float(r.get('score19') or 0),-core.moving_link_length(candidate))\n"
        "                if near_rank is None or rank>near_rank:near,near_rank=candidate,rank\n"
        "                return\n"
        "            length=core.moving_link_length(candidate)\n"
        "            if best is None or (length,-r['score19']) < (core.moving_link_length(best),-best_r['score19']):best,best_r=candidate,r\n"
        "        except (ValueError,ArithmeticError,TypeError,KeyError) as ex:\n"
        "            reason=str(ex).split(':')[-1].strip();failures[reason]=failures.get(reason,0)+1\n"
        "    evaluate(original)\n"
        "    for i in range(int(budget)):\n"
        "        if cancel is not None and cancel.is_set():break\n"
        "        base=best or near or m;p=base.serial()\n"
        "        if i%3==0 and not any(any(v) for v in locks.values()):\n"
        "            factor=(.97,.94,.90)[(i//3)%3];anchor=None\n"
        "            if (i//3)%2==0:\n"
        "                try:\n"
        "                    end=s['hi'] if s['hi']>0 else s['lo'];samples=core.scale_path_samples(base,end,count=15)\n"
        "                    anchor=core.path_fit_scale_centre(base,samples)\n"
        "                except (ValueError,KeyError,ArithmeticError):pass\n"
        "            p=core.scale_mechanism_points(m.mode,p,factor,anchor)\n"
        "        else:\n"
        "            free=[(k,j) for k in m.p for j in range(2) if not locks.get(k,[False,False])[j]]\n"
        "            if not free:break\n"
        "            k,j=free[i%len(free)];p[k][j]+=float(rng.choice([-1,1]))*step*(1 if i<budget/2 else .5)\n"
        "        evaluate(p);progress(i+1,int(budget))\n"
        "    return best,best_r,failures,len(seen)\n"
        "\n"
        "\n"
        "class ViewerV34(core.ViewerV32):\n"
        "    def __init__(self,root,folder=None):\n"
        "        self._compact_notes=[];self._show_notes=False;self._report={};self._library_repo=None;self._local_cancel=None;self._sync_busy=False;self._auto_job=None\n"
        "        super().__init__(root,folder)\n"
        "        root.title('Blue Sky Solar | TAB hinge V32.4 — collaboration')\n"
        "        self.canvas.mpl_connect('scroll_event',self.scroll_zoom)\n"
        "        menu=tk.Menu(root);project=tk.Menu(menu,tearoff=False);menu.add_cascade(label='Project',menu=project)\n"
        "        for label,fn in [('Export project ZIP…',self.export_shared_project),('Import project ZIP…',self.import_shared_project),('Open project folder',lambda:self.open_folder(self.folder)),('Report a bug…',self.report_bug)]:project.add_command(label=label,command=fn)\n"
        "        view=tk.Menu(menu,tearoff=False);menu.add_cascade(label='View',menu=view)\n"
        "        view.add_command(label='Zoom out',command=lambda:self.zoom(1.5));view.add_command(label='Zoom in',command=lambda:self.zoom(1/1.5));view.add_command(label='Fit',command=self.fit);view.add_command(label='Toggle instructions',command=self.toggle_notes)\n"
        "        tools=tk.Menu(menu,tearoff=False);menu.add_cascade(label='Tools',menu=tools);tools.add_command(label='Create shape…',command=self.create_shape);tools.add_command(label='Compact refinement…',command=self.start_compact);tools.add_command(label='Cancel compact refinement',command=self.cancel_compact)\n"
        "        shared=tk.Menu(menu,tearoff=False);menu.add_cascade(label='Shared library',menu=shared)\n"
        "        for label,fn in [('Choose GitHub clone…',self.choose_repo),('Pull designs',self.pull_designs),('Publish selected four-bar…',self.publish_design)]:shared.add_command(label=label,command=fn)\n"
        "        self.auto_pull=tk.BooleanVar(value=False);self.auto_publish=tk.BooleanVar(value=False)\n"
        "        shared.add_separator();shared.add_checkbutton(label='Auto-pull every 2 minutes',variable=self.auto_pull,command=self.toggle_auto_pull)\n"
        "        shared.add_checkbutton(label='Auto-publish newly saved four-bars',variable=self.auto_publish,command=self.toggle_auto_publish)\n"
        "        root.config(menu=menu)\n"
        "        self.status.set('V32.4 | Project sharing, shapes, zoom and compact refinement in menu.')\n"
        "\n"
        "    def note(self,parent,text):\n"
        "        if len(text)<110 or isinstance(parent,tk.Toplevel):return super().note(parent,text)\n"
        "        label=ttk.Label(parent,text=text,wraplength=445,justify='left');self._compact_notes.append((parent,label))\n"
        "        if self._show_notes:label.pack(anchor='w',pady=3)\n"
        "\n"
        "    def toggle_notes(self):\n"
        "        self._show_notes=not self._show_notes\n"
        "        for parent,label in self._compact_notes:\n"
        "            if not label.winfo_exists():continue\n"
        "            if not self._show_notes:label.pack_forget();continue\n"
        "            siblings=parent.winfo_children();later=next((w for w in siblings[siblings.index(label)+1:] if w.winfo_manager()=='pack'),None)\n"
        "            if later:label.pack(anchor='w',pady=3,before=later)\n"
        "            else:label.pack(anchor='w',pady=3)\n"
        "\n"
        "    def zoom(self,factor,x=None,y=None):\n"
        "        self.ax.set_xlim(*zoom_limits(self.ax.get_xlim(),factor,x));self.ax.set_ylim(*zoom_limits(self.ax.get_ylim(),factor,y));self.canvas.draw_idle()\n"
        "    def scroll_zoom(self,event):\n"
        "        if event.inaxes is self.ax and not self.toolbar.mode:self.zoom(1.25 if event.button=='down' else .8,event.xdata,event.ydata)\n"
        "\n"
        "    def export_shared_project(self):\n"
        "        out=filedialog.asksaveasfilename(parent=self.root,defaultextension='.zip',filetypes=[('Project ZIP','*.zip')],initialfile='TAB_Hinge_Project.zip')\n"
        "        if not out:return\n"
        "        try:\n"
        "            self.save_state();self.save_designs();report=self._report if self._report and messagebox.askyesno('Include bug report?','Include the current bug description and optional screenshot?',parent=self.root) else None\n"
        "            export_project(self.folder,out,report);self.status.set('Project exported: '+out)\n"
        "        except Exception as e:messagebox.showerror('Export failed',str(e),parent=self.root)\n"
        "\n"
        "    def import_shared_project(self):\n"
        "        archive=filedialog.askopenfilename(parent=self.root,filetypes=[('Project ZIP','*.zip')]);\n"
        "        if not archive:return\n"
        "        parent=filedialog.askdirectory(parent=self.root,title='Choose parent folder for imported project')\n"
        "        if not parent:return\n"
        "        name=simpledialog.askstring('New project','New folder name',initialvalue='TAB_Hinge_Imported_'+datetime.now().strftime('%Y%m%d_%H%M%S'),parent=self.root)\n"
        "        if not name:return\n"
        "        try:\n"
        "            if Path(name).name!=name or name in ('.','..') or '\\\\' in name or ':' in name:raise ValueError('Enter a simple new folder name.')\n"
        "            dest=import_project(archive,Path(parent)/name)\n"
        "            subprocess.Popen([sys.executable,str(Path(__file__).resolve()),'--project',str(dest)])\n"
        "            self.status.set('Imported project opened separately: '+str(dest))\n"
        "        except Exception as e:messagebox.showerror('Import failed',str(e),parent=self.root)\n"
        "\n"
        "    def report_bug(self):\n"
        "        w=tk.Toplevel(self.root);w.title('Report a bug');w.transient(self.root);w.geometry('510x360')\n"
        "        ttk.Label(w,text='What happened? Include expected behaviour and steps to reproduce.').pack(anchor='w',padx=8,pady=6)\n"
        "        text=tk.Text(w,height=10,wrap='word');text.pack(fill='both',expand=True,padx=8);image_path=tk.StringVar();ttk.Label(w,textvariable=image_path,wraplength=480).pack(anchor='w',padx=8)\n"
        "        ttk.Button(w,text='Attach screenshot (optional)…',command=lambda:image_path.set(filedialog.askopenfilename(parent=w,filetypes=[('Images','*.png *.jpg *.jpeg *.webp')]))).pack(anchor='w',padx=8)\n"
        "        def submit():\n"
        "            try:\n"
        "                desc=text.get('1.0','end').strip()\n"
        "                if not desc:raise ValueError('Enter a description.')\n"
        "                report={'bug_report.json':json_bytes({'version':VERSION,'timestamp':datetime.now().isoformat(),'description':desc})}\n"
        "                if image_path.get():\n"
        "                    from PIL import Image\n"
        "                    from io import BytesIO\n"
        "                    path=Path(image_path.get())\n"
        "                    if path.stat().st_size>16*1024*1024:raise ValueError('Screenshot must be under 16 MB.')\n"
        "                    with Image.open(path) as im:\n"
        "                        if im.width*im.height>25_000_000:raise ValueError('Screenshot is too large.')\n"
        "                        buf=BytesIO();im.convert('RGB').save(buf,format='PNG');report['bug_screenshot.png']=buf.getvalue()\n"
        "                self._report=report;w.destroy();self.export_diagnostics()\n"
        "            except Exception as e:messagebox.showerror('Bug report',str(e),parent=w)\n"
        "        ttk.Button(w,text='Export diagnostic ZIP',command=submit).pack(pady=8)\n"
        "\n"
        "    def export_diagnostics(self):\n"
        "        base=self.folder/'TAB_Hinge_Diagnostics';before=set(base.glob('*.zip'));opener=self.open_folder\n"
        "        self.open_folder=lambda p:None\n"
        "        try:super().export_diagnostics()\n"
        "        finally:self.open_folder=opener\n"
        "        new=set(base.glob('*.zip'))-before\n"
        "        if len(new)==1:\n"
        "            path=new.pop()\n"
        "            try:\n"
        "                temp=path.with_suffix('.tmp')\n"
        "                try:\n"
        "                    with zipfile.ZipFile(path) as old,zipfile.ZipFile(temp,'w',zipfile.ZIP_DEFLATED) as z:\n"
        "                        for item in old.infolist():\n"
        "                            data=old.read(item.filename)\n"
        "                            if item.filename=='diagnostic.json':\n"
        "                                obj=json.loads(data);obj['version']=VERSION;obj['base_version']='V32.3';data=json.dumps(obj,indent=2).encode('utf-8')\n"
        "                            z.writestr(item.filename,data)\n"
        "                        z.write(Path(__file__),'TAB_Hinge_Viewer_V32_4.py')\n"
        "                        for n,b in self._report.items():z.writestr(n,b)\n"
        "                    os.replace(temp,path)\n"
        "                finally:temp.unlink(missing_ok=True)\n"
        "                self.status.set('Diagnostic ZIP (V32.4) saved: '+str(path));opener(base)\n"
        "            except Exception as e:self.status.set('Diagnostic saved; report append failed: '+str(e))\n"
        "\n"
        "    def create_shape(self):\n"
        "        w=tk.Toplevel(self.root);w.title('Create collision shape');w.transient(self.root)\n"
        "        vals={'Name':'Obstacle','Type':'Polygon (draw)','Checks':'All moving','Plane':'ALL','Y centre':'0','Z centre':'0','Width mm':'50','Height mm':'50'}\n"
        "        fields={}\n"
        "        for key,val in vals.items():\n"
        "            f=ttk.Frame(w);f.pack(fill='x',padx=8,pady=2);ttk.Label(f,text=key,width=15).pack(side='left');v=tk.StringVar(value=val);fields[key]=v\n"
        "            options={'Type':['Polygon (draw)','Rectangle','Ellipse'],'Checks':['All moving','TAB body','Links']}.get(key)\n"
        "            (ttk.Combobox(f,textvariable=v,values=options,state='readonly') if options else ttk.Entry(f,textvariable=v)).pack(side='left')\n"
        "        def submit():\n"
        "            try:\n"
        "                name=fields['Name'].get().strip();plane=core.plane_names(fields['Plane'].get());kind=fields['Type'].get()\n"
        "                if not name or len(name)>80 or ' vs ' in name or any(r['name']==name for r in self.c19['regions']):raise ValueError('Choose a unique shape name without \" vs \".')\n"
        "                if ',' in plane:raise ValueError('Choose one plane or ALL.')\n"
        "                rule=dict(name=name,plane=plane,role=fields['Checks'].get(),when='Motion',exclude=True)\n"
        "                if kind=='Polygon (draw)':w.destroy();self.draw19(rule);return\n"
        "                rule['points']=shape_points(kind,[float(fields['Y centre'].get()),float(fields['Z centre'].get())],fields['Width mm'].get(),fields['Height mm'].get(),self.c19)\n"
        "                self.c19['regions'].append(rule);self.update_regions();self.show19.set(True);self.changed19();w.destroy()\n"
        "            except Exception as e:messagebox.showerror('Create shape',str(e),parent=w)\n"
        "        ttk.Button(w,text='Create',command=submit).pack(pady=8)\n"
        "\n"
        "    def choose_repo(self):\n"
        "        if self._sync_busy:return self.status.set('Finish the current sync first.')\n"
        "        self.auto_publish.set(False);self.auto_pull.set(False);self.toggle_auto_pull()\n"
        "        p=filedialog.askdirectory(parent=self.root,title='Select dedicated shared GitHub repository clone')\n"
        "        if p:self._library_repo=Path(p);self.status.set('Shared library clone: '+p)\n"
        "\n"
        "    def toggle_auto_pull(self):\n"
        "        if self._auto_job is not None:self.root.after_cancel(self._auto_job);self._auto_job=None\n"
        "        if not self.auto_pull.get():return\n"
        "        if self._library_repo is None:\n"
        "            self.choose_repo()\n"
        "            if self._library_repo is None:return\n"
        "            self.auto_pull.set(True)\n"
        "        def tick():\n"
        "            self._auto_job=None\n"
        "            if not self.auto_pull.get():return\n"
        "            if not self._sync_busy and self._opt is None and self._local_cancel is None and self._refine_cancel is None:self.pull_designs()\n"
        "            self._auto_job=self.root.after(120000,tick)\n"
        "        self._auto_job=self.root.after(120000,tick)\n"
        "\n"
        "    def toggle_auto_publish(self):\n"
        "        if not self.auto_publish.get():return\n"
        "        if self._library_repo is None:\n"
        "            self.choose_repo()\n"
        "            if self._library_repo is None:return\n"
        "        self.auto_publish.set(messagebox.askyesno('Enable auto-publish?','Every newly saved four-bar will be sent to the selected GitHub clone. Verify repository privacy and permission to share joint geometry. Existing designs are not sent.',parent=self.root))\n"
        "\n"
        "    def add_design(self):\n"
        "        count=len(self.designs);super().add_design()\n"
        "        if not getattr(self,'auto_publish',None) or not self.auto_publish.get() or len(self.designs)<=count:return\n"
        "        d=self.designs[-1]\n"
        "        if d['mode']!='4-bar':return\n"
        "        if self._sync_busy:return self.status.set('Saved locally; sync is busy. Publish this candidate manually.')\n"
        "        try:rec=shared_record(d,self.geometry_hash)\n"
        "        except Exception as e:return self.status.set('Saved locally; auto-publish skipped: '+str(e))\n"
        "        self._sync(lambda repo:publish_library(repo,rec),lambda s:self.status.set(s))\n"
        "\n"
        "    def _sync(self,fn,done):\n"
        "        if self._sync_busy:return self.status.set('A library sync is already running.')\n"
        "        if self._library_repo is None:self.choose_repo()\n"
        "        if self._library_repo is None:return\n"
        "        repo=self._library_repo;self._sync_busy=True;q=queue.Queue();self.status.set('Synchronizing library…')\n"
        "        def worker():\n"
        "            try:q.put((True,fn(repo)))\n"
        "            except Exception as e:q.put((False,str(e)))\n"
        "        def poll():\n"
        "            try:ok,result=q.get_nowait()\n"
        "            except queue.Empty:self.root.after(150,poll);return\n"
        "            self._sync_busy=False\n"
        "            try:\n"
        "                if not ok:raise ValueError(result)\n"
        "                done(result)\n"
        "            except Exception as e:messagebox.showerror('Library sync',str(e),parent=self.root)\n"
        "        threading.Thread(target=worker,daemon=True).start();self.root.after(100,poll)\n"
        "\n"
        "    def pull_designs(self):\n"
        "        def done(value):\n"
        "            records,errors=value\n"
        "            def validate(d):self.validate_snapshot(d['geometry_snapshot']);core.validate_candidate_snapshot(self,core.Mechanism(d['mode'],d['points']),d,d['geometry_snapshot'])\n"
        "            new,n,skipped=merge_shared(self.designs,records,self.geometry_hash,validate)\n"
        "            if n:self.write_json(self.designfile,{'designs':new});self.designs=new;self.update_library()\n"
        "            self.status.set(f'Library: {n} new designs; {len(errors)+len(skipped)} rejected. Rescan imported candidates.')\n"
        "            if errors or skipped:messagebox.showwarning('Skipped designs','\\n'.join((errors+skipped)[:8]),parent=self.root)\n"
        "        self._sync(pull_library,done)\n"
        "\n"
        "    def publish_design(self):\n"
        "        i=self.chosen()\n"
        "        if i is None:return self.status.set('Select a saved four-bar in Designs.')\n"
        "        try:rec=shared_record(self.designs[i],self.geometry_hash)\n"
        "        except Exception as e:return messagebox.showerror('Publish design',str(e),parent=self.root)\n"
        "        if not messagebox.askyesno('Publish to shared repository','This shares joint coordinates, settings and classified geometry metadata. No CSV, reports or screenshots. Confirm your repository is private or you have permission to share.',parent=self.root):return\n"
        "        self._sync(lambda repo:publish_library(repo,rec),lambda s:self.status.set(s))\n"
        "\n"
        "    def start_compact(self):\n"
        "        if self._local_cancel is not None or self._opt is not None or self._refine_cancel is not None:return self.status.set('Another optimization is active.')\n"
        "        if not self.mechanism:return self.status.set('Load a mechanism first.')\n"
        "        budget=simpledialog.askinteger('Compact refinement','Trial budget (each candidate receives a fine scan)',initialvalue=24,minvalue=1,maxvalue=500,parent=self.root)\n"
        "        if budget is None:return\n"
        "        try:\n"
        "            settings=copy.deepcopy(self.settings());geo=self.collision_geometry();m=core.Mechanism(self.mechanism.mode,self.mechanism.serial());step=float(self.refine_step.get());sig=self.signature();locks=copy.deepcopy(self.c19.get('locks',{}));seed=int(self.c19.get('seed',42))\n"
        "            if 'TAB' not in geo:raise ValueError('Classify TAB first.')\n"
        "        except Exception as e:return messagebox.showerror('Refinement',str(e),parent=self.root)\n"
        "        q=queue.Queue();cancel=threading.Event();self._local_cancel=cancel;self.stop_play()\n"
        "        def worker():\n"
        "            try:q.put(('done',compact_search(m,settings,geo,budget,step,seed,locks,cancel,lambda n,k:q.put(('progress',(n,k))))))\n"
        "            except Exception as e:q.put(('error',str(e)))\n"
        "        def poll():\n"
        "            try:\n"
        "                while True:\n"
        "                    kind,result=q.get_nowait()\n"
        "                    if kind=='progress':self.status.set(f'Compact search {result[0]}/{result[1]}');continue\n"
        "                    self._local_cancel=None\n"
        "                    if kind=='error':raise ValueError(result)\n"
        "                    best,r,rejected,count=result\n"
        "                    if cancel.is_set():return self.status.set('Compact search cancelled; mechanism unchanged.')\n"
        "                    if self.signature()!=sig or self.settings()!=settings or self.mechanism is None or self.mechanism.serial()!=m.serial():return self.status.set('Project changed during search; result discarded.')\n"
        "                    if best is None:return self.status.set(f'No feasible candidate in {count} evaluations: '+str(rejected)[:160])\n"
        "                    old=core.moving_link_length(m);new=core.moving_link_length(best)\n"
        "                    if new>=old-1e-6:return self.status.set(f'No shorter feasible design in {count} evaluations.')\n"
        "                    if messagebox.askyesno('Compact candidate',f'Length {old:.1f} → {new:.1f} mm. Fine scan passed. Apply?',parent=self.root):\n"
        "                        self.install_mechanism(best);self.save_state();self.status.set('Compact candidate applied; save as new design.')\n"
        "                    return\n"
        "            except queue.Empty:self.root.after(100,poll)\n"
        "            except Exception as e:self._local_cancel=None;messagebox.showerror('Refinement',str(e),parent=self.root)\n"
        "        threading.Thread(target=worker,daemon=True).start();self.root.after(100,poll)\n"
        "\n"
        "    def cancel_compact(self):\n"
        "        if self._local_cancel:self._local_cancel.set();self.status.set('Cancelling after current scan…')\n"
        "    def start_opt(self):\n"
        "        if self._local_cancel is not None:return self.status.set('Cancel compact refinement first.')\n"
        "        return super().start_opt()\n"
        "    def refine(self):\n"
        "        if self._local_cancel is not None:return self.status.set('Cancel compact refinement first.')\n"
        "        return super().refine()\n"
        "    def close_viewer(self):\n"
        "        self.cancel_compact()\n"
        "        if self._sync_busy and not messagebox.askyesno('Library sync running','Close while the sync is running? A local commit may need a manual push.',parent=self.root):return\n"
        "        self.auto_pull.set(False);self.toggle_auto_pull()\n"
        "        # Flush pending Matplotlib redraws before destroying the Tk root.\n"
        "        try:self.root.update_idletasks()\n"
        "        except tk.TclError:pass\n"
        "        super().close_viewer()\n"
        "\n"
        "\n"
        "if __name__=='__main__':\n"
        "    parser=argparse.ArgumentParser();parser.add_argument('--project',type=Path,default=Path(__file__).resolve().parent);args=parser.parse_args()\n"
        "    root=tk.Tk()\n"
        "    try:app=ViewerV34(root,args.project)\n"
        "    except Exception as e:messagebox.showerror('Viewer startup failed',str(e),parent=root);root.destroy();raise\n"
        "    root.mainloop()\n"
    ),
    5: (
        "\"\"\"V32.5: undo/redo, BAB no-dip rule and adaptive compact search.\"\"\"\n"
        "import argparse, copy, math, queue, threading, subprocess, sys, os, zipfile, json\n"
        "from pathlib import Path\n"
        "from datetime import datetime\n"
        "import tkinter as tk\n"
        "from tkinter import ttk, messagebox, filedialog, simpledialog\n"
        "import numpy as np\n"
        "import TAB_Hinge_Viewer_V32_4 as previous\n"
        "core = previous.core\n"
        "VERSION = 'V32.5'\n"
        "PATH_RULE = 'bab-upper-envelope-and-seams-v1'\n"
        "TOL = .1  # mm; numerical/linework tolerance, NOT clearance allowance\n"
        "\n"
        "\n"
        "def lines(g):\n"
        "    if g.geom_type == 'Polygon':\n"
        "        yield np.asarray(g.exterior.coords)[:, :2]\n"
        "        for ring in g.interiors: yield np.asarray(ring.coords)[:, :2]\n"
        "    elif hasattr(g, 'geoms'):\n"
        "        for part in g.geoms: yield from lines(part)\n"
        "    elif hasattr(g, 'coords'):\n"
        "        a=np.asarray(g.coords)\n"
        "        if len(a): yield a[:, :2]\n"
        "\n"
        "\n"
        "class OpeningPath:\n"
        "    \"\"\"Conservative projected BAB upper convex envelope, plus closed TAB seams.\n"
        "    Piecewise-linear margin is exact along each sampled TAB segment: extrema\n"
        "    occur at vertices or at intersections with envelope breakpoints.\n"
        "    \"\"\"\n"
        "    def __init__(self, geo, config):\n"
        "        if any(k not in geo or geo[k].is_empty for k in ('TAB','BAB')):\n"
        "            raise ValueError('Classify TAB and BAB before checking the opening path.')\n"
        "        self.c=config\n"
        "        paths=list(lines(geo['TAB']));self.points=np.vstack(paths)\n"
        "        self.a=np.vstack([p[:-1] for p in paths]);self.b=np.vstack([p[1:] for p in paths])\n"
        "        if not len(self.a):raise ValueError('TAB needs line or polygon geometry.')\n"
        "        bp=core.vehicle(np.vstack(list(lines(geo['BAB']))),config)\n"
        "        # Upper convex chain, bridging gaps deliberately rather than permitting\n"
        "        # the TAB to enter the projected interior through an unclassified gap.\n"
        "        top={}\n"
        "        for y,z in bp:top[y]=max(top.get(y,-math.inf),z)\n"
        "        chain=[]\n"
        "        for p in sorted(top.items()):\n"
        "            while len(chain)>=2:\n"
        "                a,b=chain[-2:];cross=(b[0]-a[0])*(p[1]-b[1])-(b[1]-a[1])*(p[0]-b[0])\n"
        "                if cross<0:break\n"
        "                chain.pop()\n"
        "            chain.append(p)\n"
        "        if len(chain)<2:raise ValueError('BAB needs a nonzero horizontal extent.')\n"
        "        self.y,self.z=np.asarray(chain).T\n"
        "        # Both outboard closed TAB seam points, not attachment pivots.\n"
        "        pv=core.vehicle(self.points,config);self.seams=[]\n"
        "        for sign in (-1,1):\n"
        "            ids=np.flatnonzero(sign*pv[:,0]>=max(sign*pv[:,0])-1e-6)\n"
        "            self.seams.append(self.points[ids[np.argmin(pv[ids,1])]])\n"
        "        self.seams=np.array(self.seams);self.seam_z=core.vehicle(self.seams,config)[:,1]\n"
        "        self.closed_margin=self.envelope_margin(np.eye(2),np.zeros(2))\n"
        "        # Do not hide a bad closed geometry with an arbitrary baseline offset.\n"
        "    def envelope_margin(self,R,T):\n"
        "        p=core.vehicle(self.points@R.T+T,self.c);mask=(p[:,0]>=self.y[0])&(p[:,0]<=self.y[-1]);vals=[]\n"
        "        if mask.any():vals.append(float(np.min(p[mask,1]-np.interp(p[mask,0],self.y,self.z))))\n"
        "        a=core.vehicle(self.a@R.T+T,self.c);b=core.vehicle(self.b@R.T+T,self.c)\n"
        "        dx=b[:,0]-a[:,0];moving=np.abs(dx)>1e-12\n"
        "        for y,z in zip(self.y,self.z):\n"
        "            mask=moving&(y>=np.minimum(a[:,0],b[:,0]))&(y<=np.maximum(a[:,0],b[:,0]))\n"
        "            if mask.any():\n"
        "                t=(y-a[mask,0])/dx[mask];vals.append(float(np.min(a[mask,1]+t*(b[mask,1]-a[mask,1])-z)))\n"
        "        return min(vals) if vals else None\n"
        "    def margin(self,pose):\n"
        "        R,T=pose[:2];env=self.envelope_margin(R,T)\n"
        "        seam=float(np.min(core.vehicle(self.seams@R.T+T,self.c)[:,1]-self.seam_z))\n"
        "        return min(seam,env) if env is not None else seam\n"
        "    def check(self,m,s,max_step=.5):\n"
        "        first=None;worst=None;worst_angle=None;count=0;reached=True\n"
        "        lift_deg=float(s.get('v19',{}).get('initial_lift_deg',5.))\n"
        "        if not math.isfinite(lift_deg) or not .5<=lift_deg<=20:raise ValueError('Initial lift check must be 0.5–20 degrees.')\n"
        "        for end in (float(s['lo']),float(s['hi'])):\n"
        "            if end==0:continue\n"
        "            end=math.copysign(min(abs(end),lift_deg),end)\n"
        "            step=min(max_step,float(s['step']));n=max(1,math.ceil(abs(end)/step))\n"
        "            angles=sorted(set([min(.1,abs(end)),*np.linspace(0,abs(end),n+1)[1:]]))\n"
        "            for angle in angles:\n"
        "                a=math.copysign(angle,end);solved=m.solve_tab(a)\n"
        "                if solved is None:reached=False;break\n"
        "                R,T=solved[1][:2];env=self.envelope_margin(R,T)\n"
        "                seam=float(np.min(core.vehicle(self.seams@R.T+T,self.c)[:,1]-self.seam_z))\n"
        "                # Only new descent into the projected envelope is relevant to lift-off.\n"
        "                margin=min(seam,env-min(0.,self.closed_margin or 0.)) if env is not None else seam\n"
        "                count+=1\n"
        "                if worst is None or margin<worst:worst,worst_angle=margin,a\n"
        "                if margin < -TOL and (first is None or abs(a)<abs(first)):first=a\n"
        "        return dict(rule=PATH_RULE,passed=first is None and reached and count>0,first_angle=first,worst_margin=worst,worst_angle=worst_angle,samples=count,complete=reached,lift_window_deg=lift_deg,closed_projected_margin=self.closed_margin)\n"
        "\n"
        "\n"
        "_original_evaluate=core.Engine19.evaluate\n"
        "_original_feasible=core.full_range_feasible\n"
        "\n"
        "def evaluate_with_path(self,m,s):\n"
        "    r=_original_evaluate(self,m,s)\n"
        "    if s.get('opening_path_rule')==PATH_RULE:\n"
        "        actual=r['settings'];path=OpeningPath(self.geo,actual['v19']).check(m,actual)\n"
        "        r['opening_path']=path;r['path_failed']=not path['passed'];r['full_range_feasible']=full_range_feasible(r)\n"
        "        # Help the global search rank infeasible path candidates without treating\n"
        "        # the new restriction as a fabricated physical collision.\n"
        "        if r['path_failed'] and path['worst_margin'] is not None:\n"
        "            r['score19']=max(0.,r['score19']-min(100.,max(0.,-path['worst_margin'])*2))\n"
        "    return r\n"
        "\n"
        "def full_range_feasible(r):\n"
        "    return _original_feasible(r) and not r.get('path_failed',False) and (r.get('settings',{}).get('opening_path_rule')!=PATH_RULE or r.get('opening_path',{}).get('passed',False))\n"
        "\n"
        "# The legacy global search, local refinement and regular scans all use this engine.\n"
        "core.Engine19.evaluate=evaluate_with_path\n"
        "core.full_range_feasible=full_range_feasible\n"
        "\n"
        "\n"
        "def adaptive_search(m,settings,geo,budget=48,step=10.,seed=42,locks=None,cancel=None,progress=lambda n,k:None):\n"
        "    \"\"\"Seeded, multi-scale, bidirectional local search. Fine-rescan every winner.\"\"\"\n"
        "    if not 1<=int(budget)<=500 or not math.isfinite(step) or step<=0:raise ValueError('Budget 1–500; positive step required.')\n"
        "    s=copy.deepcopy(settings);s.update(opening_path_rule=PATH_RULE,auto_upward_direction=False)\n"
        "    fine=dict(s,step=min(.5,float(s['step'])));coarse=dict(s,step=min(2.,max(.5,float(s['step']))))\n"
        "    engine=core.Engine19(geo);rng=np.random.default_rng(seed);locks=locks or {};original=m.serial();best=None;best_r=None;near=None;near_rank=None;seen=set();failures={};count=0\n"
        "    free=[(k,j) for k in m.p for j in range(2) if not locks.get(k,[False,False])[j]]\n"
        "    def reject(reason):failures[reason]=failures.get(reason,0)+1\n"
        "    def evaluate(p,baseline=False):\n"
        "        nonlocal best,best_r,near,near_rank,count\n"
        "        if cancel is not None and cancel.is_set():return\n"
        "        # Reapply exact locks, even for combined moves.\n"
        "        for k in original:\n"
        "            for j in range(2):\n"
        "                if locks.get(k,[False,False])[j]:p[k][j]=original[k][j]\n"
        "        key=tuple(round(v,7) for k in original for v in p[k])\n"
        "        if key in seen:return\n"
        "        seen.add(key);count+=1\n"
        "        try:\n"
        "            candidate=core.Mechanism(m.mode,p);r=engine.evaluate(candidate,fine if baseline else coarse)\n"
        "            if core.full_range_feasible(r) and not baseline and coarse['step']!=fine['step']:\n"
        "                if cancel is not None and cancel.is_set():return\n"
        "                r=engine.evaluate(candidate,fine)\n"
        "            if core.full_range_feasible(r):\n"
        "                length=core.moving_link_length(candidate)\n"
        "                if best is None or (length,-r['score19'])<(core.moving_link_length(best),-best_r['score19']):best,best_r=candidate,r\n"
        "            else:\n"
        "                path=r.get('opening_path',{});dip=max(0.,-(path.get('worst_margin') or 0.));b=r['best'];reason='Opening path dips' if r.get('path_failed') else 'Motion / clearance / access';reject(reason)\n"
        "                rank=(min(b['safe'],s['target']),-dip,-r['hits'],float(r.get('clearance_margin') or 0),float(r.get('score19') or 0),-core.moving_link_length(candidate))\n"
        "                if near_rank is None or rank>near_rank:near,near_rank=candidate,rank\n"
        "        except (ValueError,ArithmeticError,TypeError,KeyError) as e:reject(str(e))\n"
        "    evaluate(copy.deepcopy(original),True)\n"
        "    if not free:return best,best_r,failures,count\n"
        "    i=0;attempts=0;coordinate_cursor=0;level=0;stagnation=0;last_best=math.inf if best is None else core.moving_link_length(best)\n"
        "    while i<int(budget) and attempts<int(budget)*8:\n"
        "        if cancel is not None and cancel.is_set():break\n"
        "        attempts+=1;base=best or near or m;p=base.serial();h=step*max(.125,.5**level);slot=attempts-1\n"
        "        if slot%5==0 and len(free)==2*len(original):\n"
        "            end=s['hi'] if s['hi'] else s['lo'];samples=core.scale_path_samples(base,end,count=11)\n"
        "            factor=1-max(.005,.04*.5**level)\n"
        "            anchor=core.path_fit_scale_centre(base,samples) if (slot//5)%2==0 else None\n"
        "            if anchor is not None and 'TAB' in geo and 'BAB' in geo:\n"
        "                try:\n"
        "                    _,scaled,_=core.feasible_scale_centre(base,samples,factor,lambda candidate:engine.validate_region(candidate.p,dict(s,mode19=candidate.mode)))\n"
        "                    p=scaled.serial()\n"
        "                except ValueError:p=core.scale_mechanism_points(m.mode,p,factor,anchor)\n"
        "            else:p=core.scale_mechanism_points(m.mode,p,factor,anchor)\n"
        "        elif slot%5==4:\n"
        "            for k,j in free:\n"
        "                if rng.random()<.5:p[k][j]+=float(rng.choice([-1,1]))*h\n"
        "        else:\n"
        "            # Each free coordinate is tried in BOTH directions before repeating.\n"
        "            t=coordinate_cursor;coordinate_cursor+=1;k,j=free[(t//2)%len(free)];p[k][j]+=h*(1 if t%2==0 else -1)\n"
        "        before=count;evaluate(p)\n"
        "        if count==before:\n"
        "            if attempts%max(6,len(free))==0:level=min(3,level+1)\n"
        "            continue\n"
        "        i+=1;current=math.inf if best is None else core.moving_link_length(best)\n"
        "        if current<last_best-1e-7:last_best=current;stagnation=0\n"
        "        else:stagnation+=1\n"
        "        if stagnation>=max(6,len(free)):level=min(3,level+1);stagnation=0\n"
        "        progress(i,int(budget))\n"
        "    return best,best_r,failures,count\n"
        "\n"
        "\n"
        "class History:\n"
        "    def __init__(self,limit=30):self.undo=[];self.redo=[];self.limit=limit\n"
        "    def record(self,label,before,after):\n"
        "        if before==after:return\n"
        "        self.undo.append((label,copy.deepcopy(before)));self.undo=self.undo[-self.limit:];self.redo.clear()\n"
        "    def take(self,redo,current):\n"
        "        source,target=(self.redo,self.undo) if redo else (self.undo,self.redo)\n"
        "        if not source:return None\n"
        "        label,state=source.pop();target.append((label,copy.deepcopy(current)));return label,state\n"
        "\n"
        "\n"
        "class ViewerV35(previous.ViewerV34):\n"
        "    def __init__(self,root,folder=None):\n"
        "        self.history=History();self._history_ready=False;self._history_depth=0\n"
        "        super().__init__(root,folder)\n"
        "        previous.VERSION=VERSION\n"
        "        root.title('Blue Sky Solar | TAB hinge V32.5 — undo and no-dip optimization')\n"
        "        menu=root.nametowidget(root.cget('menu'));edit=tk.Menu(menu,tearoff=False);menu.insert_cascade(1,label='Edit',menu=edit)\n"
        "        edit.add_command(label='Undo',accelerator='Ctrl+Z',command=lambda:self.history_move(False));edit.add_command(label='Redo',accelerator='Ctrl+Y',command=lambda:self.history_move(True))\n"
        "        f=self.row(self.global_plot_panel);self.undo_btn=ttk.Button(f,text='Undo',command=lambda:self.history_move(False));self.undo_btn.pack(side='left');self.redo_btn=ttk.Button(f,text='Redo',command=lambda:self.history_move(True));self.redo_btn.pack(side='left',padx=4)\n"
        "        root.bind('<Control-z>',lambda e:self.history_key(e,False),add='+');root.bind('<Control-y>',lambda e:self.history_key(e,True),add='+')\n"
        "        self._history_ready=True;self.history_buttons();self.update_library();self.status.set('V32.5 | Undo/redo • full opening path constraint • adaptive compact refinement')\n"
        "    def settings(self):return dict(super().settings(),opening_path_rule=PATH_RULE)\n"
        "    def history_key(self,e,redo):\n"
        "        if isinstance(e.widget,(tk.Entry,ttk.Entry,tk.Text,ttk.Combobox)):return\n"
        "        self.history_move(redo);return 'break'\n"
        "    def history_buttons(self):\n"
        "        if hasattr(self,'undo_btn'):\n"
        "            self.undo_btn.configure(state='normal' if self.history.undo else 'disabled');self.redo_btn.configure(state='normal' if self.history.redo else 'disabled')\n"
        "    def history_state(self):\n"
        "        keys=('lo','hi','step','target','threshold','link_half_width','obstacle_half_width','joint_relief_radius','unassigned','seam')\n"
        "        return copy.deepcopy(dict(snapshot=self.snapshot(),mechanism=None if self.mechanism is None else dict(mode=self.mechanism.mode,points=self.mechanism.serial()),config=self.c19,planes=self.plane_assignments,rules=self.pair_clearances,opts={k:getattr(self,k).get() for k in keys},active=self.active_design,drive=self.drive.get(),name=self.name.get(),mode=self.mode.get()))\n"
        "    def history_restore(self,s):\n"
        "        self.stop_play();self.cancel_picking();self.edit.set(False);self._history_depth+=1\n"
        "        try:\n"
        "            self.c19=copy.deepcopy(s['config']);self.plane_assignments=copy.deepcopy(s['planes']);self.pair_clearances=copy.deepcopy(s['rules'])\n"
        "            m=s['mechanism'];self.mechanism=None if m is None else core.Mechanism(m['mode'],m['points'])\n"
        "            self.mode.set(m['mode'] if m else s['mode'])\n"
        "            self.drive.set(s['drive'] if m else 'Manual');self.active_design=s['active'];self.name.set(s['name'])\n"
        "            for k,v in s['opts'].items():getattr(self,k).set(v)\n"
        "            self.apply_snapshot(s['snapshot']);self.c19=copy.deepcopy(s['config']);self.sync_fields();self.sync_motion();self.apply_axes()\n"
        "            for k,v in s['opts'].items():getattr(self,k).set(v)\n"
        "            self.active_design=s['active'];self.name.set(s['name']);self.invalidate();self.update_joint_table();self.update_library();self.update_traces();self.refresh();self.save_state()\n"
        "        finally:self._history_depth-=1\n"
        "    def history_move(self,redo):\n"
        "        if self._local_cancel is not None or self._opt is not None or self._refine_cancel is not None:return self.status.set('Cancel optimization before undo/redo.')\n"
        "        current=self.history_state();old=copy.deepcopy((self.history.undo,self.history.redo));item=self.history.take(redo,current)\n"
        "        if not item:return self.status.set('Nothing to '+('redo' if redo else 'undo')+'.')\n"
        "        label,state=item\n"
        "        try:self.history_restore(state)\n"
        "        except Exception as e:\n"
        "            self.history.undo,self.history.redo=old\n"
        "            try:self.history_restore(current)\n"
        "            except Exception:pass\n"
        "            messagebox.showerror('Undo / redo',str(e),parent=self.root);return\n"
        "        self.history_buttons();self.status.set(('Redid ' if redo else 'Undid ')+label+'; run a fresh scan.')\n"
        "    def history_action(self,label,fn,*args,**kwargs):\n"
        "        if not self._history_ready or self._history_depth:return fn(*args,**kwargs)\n"
        "        before=self.history_state();self._history_depth+=1\n"
        "        try:return fn(*args,**kwargs)\n"
        "        finally:\n"
        "            self._history_depth-=1;self.history.record(label,before,self.history_state());self.history_buttons()\n"
        "    def install_mechanism(self,m,repair_joint=None):return self.history_action('mechanism edit',super().install_mechanism,m,repair_joint=repair_joint)\n"
        "    def clear_points(self):return self.history_action('clear mechanism',super().clear_points)\n"
        "    def load_design(self):return self.history_action('load candidate',super().load_design)\n"
        "    def load_opt(self):return self.history_action('load optimizer result',super().load_opt)\n"
        "    def load_preset(self):return self.history_action('load geometry preset',super().load_preset)\n"
        "    def assign(self):return self.history_action('curve assignment',super().assign)\n"
        "    def exclude_curves(self,*a):return self.history_action('exclude curves',super().exclude_curves,*a)\n"
        "    def restore_curves(self):return self.history_action('restore curves',super().restore_curves)\n"
        "    def apply19(self):return self.history_action('apply requirements',super().apply19)\n"
        "    def delete_region(self):return self.history_action('delete shape',super().delete_region)\n"
        "    def create_shape(self):\n"
        "        w=tk.Toplevel(self.root);w.title('Create collision shape');w.transient(self.root)\n"
        "        vals={'Name':'Obstacle','Type':'Polygon (draw)','Checks':'All moving','Plane':'ALL','Y centre':'0','Z centre':'0','Width mm':'50','Height mm':'50'}\n"
        "        fields={}\n"
        "        for key,val in vals.items():\n"
        "            f=ttk.Frame(w);f.pack(fill='x',padx=8,pady=2);ttk.Label(f,text=key,width=15).pack(side='left');v=tk.StringVar(value=val);fields[key]=v\n"
        "            options={'Type':['Polygon (draw)','Rectangle','Ellipse'],'Checks':['All moving','TAB body','Links']}.get(key)\n"
        "            (ttk.Combobox(f,textvariable=v,values=options,state='readonly') if options else ttk.Entry(f,textvariable=v)).pack(side='left')\n"
        "        def submit():\n"
        "            try:\n"
        "                name=fields['Name'].get().strip();plane=core.plane_names(fields['Plane'].get());kind=fields['Type'].get()\n"
        "                if not name or len(name)>80 or ' vs ' in name or any(r['name']==name for r in self.c19['regions']):raise ValueError('Choose a unique shape name without \" vs \".')\n"
        "                if ',' in plane:raise ValueError('Choose one plane or ALL.')\n"
        "                rule=dict(name=name,plane=plane,role=fields['Checks'].get(),when='Motion',exclude=True)\n"
        "                if kind=='Polygon (draw)':w.destroy();self.draw19(rule);return\n"
        "                rule['points']=previous.shape_points(kind,[float(fields['Y centre'].get()),float(fields['Z centre'].get())],fields['Width mm'].get(),fields['Height mm'].get(),self.c19)\n"
        "                def apply():\n"
        "                    self.c19['regions'].append(rule);self.update_regions();self.show19.set(True);self.changed19()\n"
        "                self.history_action('create shape',apply);w.destroy()\n"
        "            except Exception as e:messagebox.showerror('Create shape',str(e),parent=w)\n"
        "        ttk.Button(w,text='Create',command=submit).pack(pady=8)\n"
        "\n"
        "    def click(self,e):\n"
        "        if getattr(self,'_region_draw',None) is not None and e.button==3:\n"
        "            return self.history_action('finish shape',super().click,e)\n"
        "        return super().click(e)\n"
        "    def set_boundary(self,*a,**k):return self.history_action('set boundary',super().set_boundary,*a,**k)\n"
        "    def clear_boundary(self):return self.history_action('clear boundary',super().clear_boundary)\n"
        "    def clear_exclusion(self):return self.history_action('clear exclusion',super().clear_exclusion)\n"
        "    def load_boundary_preset(self):return self.history_action('load boundaries',super().load_boundary_preset)\n"
        "    def undo_delete(self):return self.history_action('restore deleted curves',super().undo_delete)\n"
        "    def finish_rib(self):return self.history_action('finish rib',super().finish_rib)\n"
        "    def delete_rib(self):return self.history_action('delete rib',super().delete_rib)\n"
        "    def clear_ribs(self):return self.history_action('clear ribs',super().clear_ribs)\n"
        "    def toggle_rib(self):return self.history_action('toggle rib',super().toggle_rib)\n"
        "    def scan_text(self,r):\n"
        "        text=super().scan_text(r);p=(r or {}).get('opening_path')\n"
        "        if p:\n"
        "            margin=p['worst_margin'];text+='\\nOpening path: '+('PASS' if p['passed'] else 'FAIL')+(' | minimum margin %.2f mm'%margin if margin is not None else '')+(' | first dip %.2f°'%p['first_angle'] if p['first_angle'] is not None else '')\n"
        "        return text\n"
        "    def update_scan_summary(self):\n"
        "        old=getattr(self,'_summary_result',None);super().update_scan_summary()\n"
        "        if self.scan_result is not old and hasattr(self,'scan_table') and self.scan_result:\n"
        "            p=self.scan_result.get('opening_path');\n"
        "            if p:self.scan_table.insert('','end',values=('Opening path','PASS' if p['passed'] else ('Dip at %.2f°'%p['first_angle'] if p['first_angle'] is not None else 'Incomplete')))\n"
        "    def advice(self,r):\n"
        "        text=super().advice(r)\n"
        "        if r.get('path_failed'):text+='\\nOpening path violates BAB upper envelope or closed seam height; inspect first dip.'\n"
        "        return text\n"
        "    def jump_failure(self):\n"
        "        r=self.scan_result or {};p=r.get('opening_path',{});a=p.get('first_angle');coll=[b['first']['angle'] for b in r.get('branches',[]) if b.get('first')]\n"
        "        if a is not None and (not coll or abs(a)<=min(map(abs,coll))) and r.get('settings')==self.settings_safe():\n"
        "            self.stop_play();self.edit.set(False);self.drive.set('Mechanism');self.angle.set(a);self.refresh();return self.status.set(f'Opening path dip at TAB {a:.2f}°')\n"
        "        return super().jump_failure()\n"
        "    def start_compact(self):\n"
        "        # Reuse the UI worker, but capture this search function for this release.\n"
        "        return self.start_adaptive_compact()\n"
        "    def start_adaptive_compact(self):\n"
        "        if self._local_cancel is not None or self._opt is not None or self._refine_cancel is not None:return self.status.set('Another optimization is active.')\n"
        "        if not self.mechanism:return self.status.set('Load a mechanism first.')\n"
        "        budget=simpledialog.askinteger('Compact refinement','Trial budget (each candidate receives a fine scan)',initialvalue=48,minvalue=1,maxvalue=500,parent=self.root)\n"
        "        if budget is None:return\n"
        "        try:\n"
        "            settings=copy.deepcopy(self.settings());geo=self.collision_geometry();m=core.Mechanism(self.mechanism.mode,self.mechanism.serial());step=float(self.refine_step.get());sig=self.signature();locks=copy.deepcopy(self.c19.get('locks',{}));seed=int(self.c19.get('seed',42))\n"
        "            if not {'TAB','BAB'}<=set(geo):raise ValueError('Classify TAB and BAB first.')\n"
        "        except Exception as e:return messagebox.showerror('Refinement',str(e),parent=self.root)\n"
        "        q=queue.Queue();cancel=threading.Event();self._local_cancel=cancel;self.stop_play()\n"
        "        def worker():\n"
        "            try:q.put(('done',adaptive_search(m,settings,geo,budget,step,seed,locks,cancel,lambda n,k:q.put(('progress',(n,k))))))\n"
        "            except Exception as e:q.put(('error',str(e)))\n"
        "        def poll():\n"
        "            try:\n"
        "                while True:\n"
        "                    kind,result=q.get_nowait()\n"
        "                    if kind=='progress':self.status.set(f'Compact search {result[0]}/{result[1]}');continue\n"
        "                    self._local_cancel=None\n"
        "                    if kind=='error':raise ValueError(result)\n"
        "                    best,r,rejected,count=result\n"
        "                    if cancel.is_set():return self.status.set('Compact search cancelled; mechanism unchanged.')\n"
        "                    if self.signature()!=sig or self.settings()!=settings or self.mechanism is None or self.mechanism.serial()!=m.serial():return self.status.set('Project changed during search; result discarded.')\n"
        "                    if best is None:return self.status.set(f'No feasible candidate in {count} evaluations: '+str(rejected)[:160])\n"
        "                    old=core.moving_link_length(m);new=core.moving_link_length(best)\n"
        "                    if new>=old-1e-6:return self.status.set(f'No shorter feasible design in {count} evaluations.')\n"
        "                    if messagebox.askyesno('Compact candidate',f'Length {old:.1f} → {new:.1f} mm. Fine scan passed. Apply?',parent=self.root):\n"
        "                        self.install_mechanism(best);self.save_state();self.status.set('Compact candidate applied; save as new design.')\n"
        "                    return\n"
        "            except queue.Empty:self.root.after(100,poll)\n"
        "            except Exception as e:self._local_cancel=None;messagebox.showerror('Refinement',str(e),parent=self.root)\n"
        "        threading.Thread(target=worker,daemon=True).start();self.root.after(100,poll)\n"
        "\n"
        "    def import_shared_project(self):\n"
        "        archive=filedialog.askopenfilename(parent=self.root,filetypes=[('Project ZIP','*.zip')])\n"
        "        if not archive:return\n"
        "        parent=filedialog.askdirectory(parent=self.root,title='Choose parent folder for imported project')\n"
        "        if not parent:return\n"
        "        name=simpledialog.askstring('New project','New folder name',initialvalue='TAB_Hinge_Imported_'+datetime.now().strftime('%Y%m%d_%H%M%S'),parent=self.root)\n"
        "        if not name:return\n"
        "        try:\n"
        "            if Path(name).name!=name or name in ('.','..') or '\\\\' in name or ':' in name:raise ValueError('Enter a simple new folder name.')\n"
        "            dest=previous.import_project(archive,Path(parent)/name);subprocess.Popen([sys.executable,str(Path(__file__).resolve()),'--project',str(dest)]);self.status.set('Imported project opened separately: '+str(dest))\n"
        "        except Exception as e:messagebox.showerror('Import failed',str(e),parent=self.root)\n"
        "    def export_diagnostics(self):\n"
        "        base=self.folder/'TAB_Hinge_Diagnostics';before=set(base.glob('*.zip'));opener=self.open_folder;self.open_folder=lambda p:None\n"
        "        try:super().export_diagnostics()\n"
        "        finally:self.open_folder=opener\n"
        "        new=set(base.glob('*.zip'))-before\n"
        "        if len(new)==1:\n"
        "            path=new.pop();temp=path.with_suffix('.tmp')\n"
        "            try:\n"
        "                with zipfile.ZipFile(path) as old,zipfile.ZipFile(temp,'w',zipfile.ZIP_DEFLATED) as z:\n"
        "                    for info in old.infolist():\n"
        "                        data=old.read(info.filename)\n"
        "                        if info.filename=='diagnostic.json':\n"
        "                            d=json.loads(data);d['version']=VERSION;d['opening_path']=(self.scan_result or {}).get('opening_path');data=json.dumps(d,indent=2).encode()\n"
        "                        z.writestr(info.filename,data)\n"
        "                    z.write(Path(__file__),'TAB_Hinge_Viewer_V32_5.py')\n"
        "                os.replace(temp,path);self.status.set('Diagnostic ZIP (V32.5) saved: '+str(path));opener(base)\n"
        "            except Exception as e:self.status.set('Diagnostic saved; V32.5 append failed: '+str(e))\n"
        "            finally:temp.unlink(missing_ok=True)\n"
        "\n"
        "# Preserve V32.4 sharing and all existing saves; override only new application behavior.\n"
        "if __name__=='__main__':\n"
        "    parser=argparse.ArgumentParser();parser.add_argument('--project',type=Path,default=Path(__file__).resolve().parent);args=parser.parse_args();root=tk.Tk()\n"
        "    try:app=ViewerV35(root,args.project)\n"
        "    except Exception as e:messagebox.showerror('Viewer startup failed',str(e),parent=root);root.destroy();raise\n"
        "    root.mainloop()\n"
    ),
    6: (
        "\"\"\"V32.6 — seam lift-off clearance, routed rigid links and search recommendations.\"\"\"\n"
        "import argparse, copy, json, math, queue, threading, subprocess, sys, os, zipfile\n"
        "from pathlib import Path\n"
        "from datetime import datetime\n"
        "import tkinter as tk\n"
        "from tkinter import ttk, messagebox, filedialog, simpledialog\n"
        "import numpy as np\n"
        "from shapely.geometry import LineString, Point, Polygon\n"
        "import TAB_Hinge_Viewer_V32_5 as prev\n"
        "core=prev.core\n"
        "VERSION='V32.6'\n"
        "RULE='routed-links-and-liftoff-v1'\n"
        "DEFAULTS=dict(closed_grace_deg=5., max_material_link=0., max_total_material=0., min_transmission=0., compact_budget=64, compact_step=10., compact_max_move=0., link_routes={})\n"
        "\n"
        "\n"
        "def config6(c):\n"
        "    c=c or {}; out={**copy.deepcopy(DEFAULTS),**{k:copy.deepcopy(c[k]) for k in DEFAULTS if k in c}}\n"
        "    for k in DEFAULTS:\n"
        "        if k=='link_routes':continue\n"
        "        v=float(out[k]);limit=20 if k=='closed_grace_deg' else 90 if k=='min_transmission' else 500 if k=='compact_budget' else math.inf\n"
        "        if not math.isfinite(v) or v<0 or v>limit:raise ValueError(f'Invalid {k} (0–{limit:g}).')\n"
        "        if k=='compact_budget' and (v<1 or v!=int(v)):raise ValueError('Compact budget must be an integer 1–500.')\n"
        "        if k=='compact_step' and v<=0:raise ValueError('Compact step must be positive.')\n"
        "        out[k]=int(v) if k=='compact_budget' else v\n"
        "    if not isinstance(out['link_routes'],dict):raise ValueError('Invalid link routes.')\n"
        "    for mode, routes in out['link_routes'].items():\n"
        "        if mode not in core.JOINTS or not isinstance(routes,dict):raise ValueError('Unknown routed topology.')\n"
        "        for name,coords in routes.items():\n"
        "            if len(core.physical_link_segments(mode).get(name,()))!=1:raise ValueError('Drawn routing supports binary moving links only.')\n"
        "            validate_route(coords)\n"
        "    return out\n"
        "\n"
        "\n"
        "def validate_route(coords):\n"
        "    p=np.asarray(coords,float)\n"
        "    if p.ndim!=2 or p.shape[1]!=2 or not 2<=len(p)<=32 or not np.isfinite(p).all() or np.max(np.abs(p))>100:raise ValueError('Route needs 2–32 finite local vertices (within 100 pin spans).')\n"
        "    if not np.allclose(p[0],[0,0],atol=1e-10,rtol=0) or not np.allclose(p[-1],[1,0],atol=1e-10,rtol=0):raise ValueError('Route must start/end at its two pins.')\n"
        "    if np.any(np.linalg.norm(np.diff(p,axis=0),axis=1)<1e-8) or not LineString(p).is_simple:raise ValueError('Route cannot double back, repeat vertices or cross itself.')\n"
        "    p[0]=[0,0];p[-1]=[1,0]\n"
        "    return p\n"
        "\n"
        "\n"
        "def encode_route(a,b,waypoints):\n"
        "    a,b=np.asarray(a,float),np.asarray(b,float);d=b-a;den=float(d@d)\n"
        "    if den<=1e-12:raise ValueError('Pins coincide.')\n"
        "    v=np.asarray([a,*waypoints,b],float)-a;n=np.array([-d[1],d[0]])\n"
        "    return validate_route(np.column_stack([v@d/den,v@n/den])).tolist()\n"
        "\n"
        "\n"
        "def route_points(a,b,route):\n"
        "    a,b=np.asarray(a,float),np.asarray(b,float);d=b-a;p=validate_route(route)\n"
        "    return a+p[:,0,None]*d+p[:,1,None]*np.array([-d[1],d[0]])\n"
        "\n"
        "\n"
        "def route_for(mode,name,s):\n"
        "    return s.get('v19',{}).get('link_routes',{}).get(mode,{}).get(name)\n"
        "\n"
        "\n"
        "def member_lines(mode,name,points,s):\n"
        "    edges=core.physical_link_segments(mode)[name];route=route_for(mode,name,s)\n"
        "    if route is not None:\n"
        "        if len(edges)!=1:raise ValueError('Only binary links can be routed.')\n"
        "        a,b=edges[0];return [route_points(points[a],points[b],route)] if a in points and b in points else []\n"
        "    return [np.asarray([points[a],points[b]],float) for a,b in edges if a in points and b in points]\n"
        "\n"
        "\n"
        "def member_lengths(m,s):\n"
        "    return {name:sum(float(LineString(p).length) for p in member_lines(m.mode,name,m.p,s)) for name in core.physical_link_segments(m.mode)}\n"
        "\n"
        "\n"
        "def length_limits(m,s):\n"
        "    lengths=member_lengths(m,s);c=config6(s.get('v19',{}));total=sum(lengths.values());fail=[]\n"
        "    if c['max_material_link']:\n"
        "        fail.extend(f'{k}: material length {v:.1f} > {c[\"max_material_link\"]:g} mm' for k,v in lengths.items() if v>c['max_material_link']+1e-7)\n"
        "    if c['max_total_material'] and total>c['max_total_material']+1e-7:fail.append(f'Total material length {total:.1f} > {c[\"max_total_material\"]:g} mm')\n"
        "    return lengths,total,fail\n"
        "\n"
        "\n"
        "_old_geoms=core.App.moving_link_geometries\n"
        "_old_pairs=core.Engine19.collision_pairs\n"
        "_old_pin=core.tab_link_contact_shape\n"
        "_old_check=core.check19\n"
        "_old_branches=core.App.branches\n"
        "_old_eval=core.Engine19.evaluate\n"
        "_old_feasible=core.full_range_feasible\n"
        "_old_report=core.pose_contact_report\n"
        "_old_validate_snapshot=core.validate_candidate_snapshot\n"
        "_old_validate_candidate=prev.previous.validate_candidate\n"
        "_old_payload=prev.previous.check_project_payload\n"
        "\n"
        "\n"
        "def moving_geometries(self,r,m,s):\n"
        "    bodies=_old_geoms(self,r,m,s)\n"
        "    if m is None:return bodies\n"
        "    for name in core.physical_link_segments(m.mode):\n"
        "        if route_for(m.mode,name,s) is None:continue\n"
        "        key='Link '+name\n"
        "        if key not in bodies:continue\n"
        "        g=core.unary_union([LineString(p) for p in member_lines(m.mode,name,r[3],s)])\n"
        "        width=float(s.get('link_half_width',0.))\n"
        "        if width:g=g.buffer(width,quad_segs=16)\n"
        "        bodies[key]=(bodies[key][0],g)\n"
        "    return bodies\n"
        "\n"
        "\n"
        "def routed_pin(name,shape,tab,r,m,s,skin,interior):\n"
        "    route=route_for(m.mode,name.removeprefix('Link '),s)\n"
        "    if route is None:return _old_pin(name,shape,tab,r,m,s,skin,interior)\n"
        "    R,T,_,j,_=r;carrier=set(core.carrier_edge(m.mode));allowed=set()\n"
        "    a,b=core.physical_link_segments(m.mode)[name.removeprefix('Link ')][0]\n"
        "    points=route_points(j[a],j[b],route);p=(points-T)@R\n"
        "    radius=max(core.PIN_NUMERICAL_CUT,float(s.get('link_half_width',0))+float(s.get('obstacle_half_width',0))+float(s.get('joint_relief_radius',0))+core.required_clearance(f'{name} vs TAB',s)+core.PIN_NUMERICAL_CUT)\n"
        "    hits=LineString(p).intersection(skin);exact=[]\n"
        "    for k,i,n in ((a,0,1),(b,-1,-2)):\n"
        "        if k not in carrier:continue\n"
        "        pin=Point(p[i]);dist=skin.distance(pin)\n"
        "        if dist<=core.PIN_CONTACT_TOL:\n"
        "            if not core.tab_pin_departure(p[i],p[n],skin,interior):return shape,'Routed link departs shared pin through TAB exterior'\n"
        "            exact.append(pin);allowed.add(k)\n"
        "        elif dist<=radius and interior is not None and interior.contains(pin) and not skin.covers(pin):allowed.add(k)\n"
        "    if not hits.is_empty:\n"
        "        if not exact or not hits.difference(core.unary_union([q.buffer(core.PIN_CONTACT_TOL) for q in exact])).is_empty:return shape,'Physical routed-link/TAB crossing beyond shared pin'\n"
        "    if not allowed:return shape,'Mandatory routed TAB/link check (all planes)'\n"
        "    effective=shape.difference(core.unary_union([Point(j[k]).buffer(radius,quad_segs=24) for k in allowed]))\n"
        "    return (shape,'Routed link entirely inside pin footprint') if effective.is_empty else (effective,'Inward routed attachment footprint; remaining route checked')\n"
        "\n"
        "\n"
        "def check_placement(points,mode,s,geo,partial=False):\n"
        "    # Keep all previous mounting, pin, region and span checks; replace only\n"
        "    # straight centreline interior checks for routed binary members.\n"
        "    c=s.get('v19',{});routes=c.get('link_routes',{}).get(mode,{})\n"
        "    if not routes:return _old_check(points,mode,s,geo,partial)\n"
        "    config6(c);bands=core.role_regions(geo,s);ground=core.ground_joint_keys(mode);carrier=set(core.carrier_edge(mode));deck=core.canopy_deck(geo,c) if 'TAB' in geo else None\n"
        "    for k,v in points.items():\n"
        "        role='BAB' if k in ground else 'TAB' if k in carrier else 'Internal';p=Point(v)\n"
        "        if deck is not None and core.vehicle(v,c)[1]>deck+1e-6:raise ValueError(f'{k}: above canopy mounting deck (Z={deck:.2f} mm)')\n"
        "        if role in bands and not bands[role].covers(p):raise ValueError(f'{k}: outside {role} mounting region')\n"
        "        if bands and not Polygon(c['interior']).buffer(1e-7).covers(p):raise ValueError(f'{k}: outside interior design space')\n"
        "        for reg in c.get('regions',[]):\n"
        "            if reg.get('when','Closed')!='Closed' or reg['role'] not in ('All joints',role):continue\n"
        "            planes=core.joint_planes(mode,k,s)\n"
        "            if reg['plane']!='ALL' and 'ALL' not in planes and reg['plane'] not in planes:continue\n"
        "            if Polygon(reg['points']).covers(p)==reg['exclude']:raise ValueError(f'{k}: violates region {reg[\"name\"]}')\n"
        "    if bands:\n"
        "        outer=core.below_deck(Polygon(c['interior']),geo,c).buffer(1e-7)\n"
        "        for name in core.physical_link_segments(mode):\n"
        "            for p in member_lines(mode,name,points,s):\n"
        "                if not outer.covers(LineString(p)):raise ValueError(f'{name}: closed routed link leaves interior')\n"
        "    for i,(k,p) in enumerate(points.items()):\n"
        "        for l,q in list(points.items())[i+1:]:\n"
        "            if np.linalg.norm(np.asarray(p)-q)<c.get('spacing',0.):raise ValueError(f'{k}/{l}: minimum joint spacing')\n"
        "    for a,b in core.topology_edges(mode):\n"
        "        if a not in points or b not in points or (a in ground and b in ground):continue\n"
        "        d=np.linalg.norm(np.asarray(points[a])-points[b]);\n"
        "        if d<c.get('min_link',0.) or (c.get('max_link',0.) and d>c['max_link']):raise ValueError(f'{a}{b}: link length limit')\n"
        "\n"
        "\n"
        "def grace_active(r,theta,s,m):\n"
        "    # Only actual linkage-driven poses, not arbitrary manual translations.\n"
        "    g=float(s.get('v19',{}).get('closed_grace_deg',0.))\n"
        "    return s.get('release_rule')==RULE and s.get('seam',False) and m is not None and bool(r[3]) and 0<abs(theta)<=g+1e-10\n"
        "\n"
        "\n"
        "def collision_pairs(self,r,theta,s,m):\n"
        "    pairs=_old_pairs(self,r,theta,s,m);key='TAB vs BAB'\n"
        "    if key in pairs and grace_active(r,theta,s,m):\n"
        "        a,b=pairs[key];gap=float(a.distance(b))\n"
        "        # Only waive insufficient clearance for separated surfaces. Never waive\n"
        "        # an actual overlap/contact at nonzero angle, even with buffer widths.\n"
        "        if not a.intersects(b) and gap>1e-7 and gap+1e-9<core.required_clearance(key,s):pairs.pop(key)\n"
        "    return pairs\n"
        "\n"
        "\n"
        "def branches(self,m,s):\n"
        "    if s.get('release_rule')!=RULE or not s.get('seam') or not s.get('v19',{}).get('closed_grace_deg'):return _old_branches(self,m,s)\n"
        "    g=float(s['v19']['closed_grace_deg']);out=[]\n"
        "    for end in (float(s['lo']),float(s['hi'])):\n"
        "        extent=abs(end);n=math.ceil(extent/float(s['step']));angles=list(np.linspace(0,extent,n+1));edge=min(extent,g)\n"
        "        if edge>0:angles.extend(np.linspace(0,edge,math.ceil(edge/.5)+1));angles.append(min(.1,edge))\n"
        "        if extent>g:angles.append(min(extent,g+.001))\n"
        "        branch=[]\n"
        "        for a in sorted(set(float(x) for x in angles)):\n"
        "            a=math.copysign(a,end);pose=m.solve_tab(a)\n"
        "            if pose is None:break\n"
        "            branch.append((a,pose[1]))\n"
        "        out.append(branch)\n"
        "    return out\n"
        "\n"
        "\n"
        "def report(geo,r,theta,s,m):\n"
        "    rows=_old_report(geo,r,theta,s,m)\n"
        "    for row in rows:\n"
        "        if row['pair']=='TAB vs BAB' and row['status']=='EXEMPT' and grace_active(r,theta,s,m) and not row['raw_contact']:\n"
        "            row['reason']='Closed lift-off grace: separated TAB/BAB surfaces; clearance waived until grace angle'\n"
        "    return rows\n"
        "\n"
        "\n"
        "def candidate_config(d):\n"
        "    \"\"\"A legacy candidate must not inherit a different candidate's bent links.\"\"\"\n"
        "    saved=d.get('metrics',{}).get('settings',{}).get('v19') or {}\n"
        "    snapshot=(d.get('geometry_snapshot') or {}).get('v19_requirements') or {}\n"
        "    return config6({**saved,**snapshot})\n"
        "\n"
        "\n"
        "def validate_snapshot(viewer,m,d,p):\n"
        "    cfg=candidate_config(d);d=copy.deepcopy(d);p=copy.deepcopy(p)\n"
        "    settings=d.setdefault('metrics',{}).setdefault('settings',{});settings['v19']={**(settings.get('v19') or {}),**cfg}\n"
        "    p['v19_requirements']={**(p.get('v19_requirements') or {}),**cfg}\n"
        "    return _old_validate_snapshot(viewer,m,d,p)\n"
        "\n"
        "\n"
        "def validate_candidate(d):\n"
        "    result=_old_validate_candidate(d);candidate_config(d);return result\n"
        "\n"
        "\n"
        "def check_payload(files):\n"
        "    result=_old_payload(files)\n"
        "    if prev.previous.PROJECT_FILES[3] in files:config6(prev.previous.checked_json(files[prev.previous.PROJECT_FILES[3]]))\n"
        "    return result\n"
        "\n"
        "\n"
        "def feasible(r):\n"
        "    return _old_feasible(r) and not r.get('extra_constraint_failed',False)\n"
        "\n"
        "\n"
        "def evaluate(self,m,s):\n"
        "    if s.get('release_rule')!=RULE:return _old_eval(self,m,s)\n"
        "    config=config6(s.get('v19',{}));lengths,total,fail=length_limits(m,s)\n"
        "    # Reject length-limited candidates before expensive motion evaluation in\n"
        "    # the compact search; regular scans still give full diagnostics.\n"
        "    r=_old_eval(self,m,s);v=r['v19_metrics'];v['pin_span_length']=v['length'];v['length']=total;v['min_link']=min(lengths.values());v['max_link']=max(lengths.values());v['member_material_lengths']=lengths\n"
        "    mass=r['settings']['v19'].get('link_linear_mass_kg_m');v['estimated_link_mass_kg']=None if mass is None else total/1000*float(mass)\n"
        "    q=r['best'].get('quality');minimum=config['min_transmission']\n"
        "    if minimum and (q is None or q+1e-7<minimum):fail.append(f'Transmission angle {q if q is not None else \"unavailable\"} below {minimum:g}°')\n"
        "    r['extra_constraints']=fail;r['extra_constraint_failed']=bool(fail);r['full_range_feasible']=feasible(r)\n"
        "    score=core.score19(r,r['settings']['v19']);dip=max(0.,-((r.get('opening_path') or {}).get('worst_margin') or 0.))\n"
        "    r['score19']=max(0.,score-min(100.,2*dip)-min(100.,10*len(fail)))\n"
        "    return r\n"
        "\n"
        "core.App.moving_link_geometries=moving_geometries;core.Engine19.moving_link_geometries=moving_geometries\n"
        "core.tab_link_contact_shape=routed_pin;core.check19=check_placement;core.Engine19.collision_pairs=collision_pairs\n"
        "core.validate_candidate_snapshot=validate_snapshot;prev.previous.validate_candidate=validate_candidate;prev.previous.check_project_payload=check_payload\n"
        "core.App.branches=branches;core.Engine19.branches=branches;core.pose_contact_report=report;core.Engine19.evaluate=evaluate;core.full_range_feasible=feasible\n"
        "\n"
        "\n"
        "def rejection(r):\n"
        "    reasons=[]\n"
        "    if r.get('path_failed'):reasons.append('Opening path dips')\n"
        "    if r.get('direction_failed'):reasons.append('Initial opening direction')\n"
        "    if r.get('target_failed'):reasons.append('Opening target')\n"
        "    if r.get('access_failed'):reasons.append('Access')\n"
        "    if r.get('hits'):reasons.append('Collision / clearance')\n"
        "    if r.get('extra_constraint_failed'):reasons.extend(r.get('extra_constraints',[]))\n"
        "    return reasons or (['Unreachable / incomplete'] if not feasible(r) else [])\n"
        "\n"
        "\n"
        "def search6(m,s,geo,budget=64,step=10.,seed=42,locks=None,cancel=None,progress=lambda n,k:None):\n"
        "    \"\"\"Search around both feasible and promising infeasible designs; never apply a failure.\"\"\"\n"
        "    cfg=config6(s.get('v19',{}));s=copy.deepcopy(s);s.update(release_rule=RULE,opening_path_rule=prev.PATH_RULE,auto_upward_direction=False)\n"
        "    if not 1<=int(budget)<=500 or not math.isfinite(step) or step<=0:raise ValueError('Budget 1–500, positive step required.')\n"
        "    base=m.serial();free=[(k,i) for k in base for i in range(2) if not (locks or {}).get(k,[False,False])[i]];rng=np.random.default_rng(seed);engine=core.Engine19(geo)\n"
        "    fine=dict(s,step=min(.5,float(s['step'])));coarse=dict(s,step=min(2.,max(.5,float(s['step']))));seen=set();stats={};best=None;near=None;baseline=None;n=0\n"
        "    def cancelled():return cancel is not None and cancel.is_set()\n"
        "    def count(reason):stats[reason]=stats.get(reason,0)+1\n"
        "    def rank_near(item):\n"
        "        candidate,r,total=item[:3];b=r['best'];path=r.get('opening_path',{})\n"
        "        return (min(b['safe'],s['target']),-len(rejection(r)),-max(0.,-(path.get('worst_margin') or 0.)),-r['hits']/max(1,r.get('total',r['hits'])),r.get('clearance_margin') or 0.,r['score19'],-total)\n"
        "    def trial(p,initial=False):\n"
        "        nonlocal best,near,baseline,n\n"
        "        if cancelled():return\n"
        "        for k in base:\n"
        "            for i in range(2):\n"
        "                if (k,i) not in free:p[k][i]=base[k][i]\n"
        "            maxmove=cfg['compact_max_move'];delta=np.asarray(p[k])-base[k];d=np.linalg.norm(delta)\n"
        "            if maxmove and d>maxmove:p[k]=(np.asarray(base[k])+delta*(maxmove/d)).tolist()\n"
        "        key=tuple(round(x,7) for k in base for x in p[k]);\n"
        "        if key in seen:return\n"
        "        seen.add(key);n+=1\n"
        "        try:\n"
        "            candidate=core.Mechanism(m.mode,p);lengths,total,limits=length_limits(candidate,s)\n"
        "            if limits and not initial:\n"
        "                for reason in limits:count(reason.split(':')[0]+' length limit')\n"
        "                return\n"
        "            r=engine.evaluate(candidate,fine if initial else coarse)\n"
        "            if feasible(r) and not initial and coarse['step']!=fine['step']:\n"
        "                if cancelled():return\n"
        "                r=engine.evaluate(candidate,fine)\n"
        "            item=(candidate,r,total)\n"
        "            if initial:baseline=item\n"
        "            if feasible(r):\n"
        "                if best is None or (total,-r['score19'])<(best[2],-best[1]['score19']):best=item\n"
        "            else:\n"
        "                for why in rejection(r):count(why)\n"
        "                rank=rank_near(item)\n"
        "                if near is None or rank>near[3]:near=(*item,rank)\n"
        "        except (ValueError,ArithmeticError,KeyError,TypeError) as e:count(str(e))\n"
        "    trial(copy.deepcopy(base),True);attempts=0;cursor=0\n"
        "    while free and n<budget+1 and attempts<budget*10 and not cancelled():\n"
        "        i=attempts;attempts+=1;source=(best or near or (m,))[0] if i%7!=6 else m;p=source.serial();h=step*max(.125,.5**(i//max(12,4*len(free))))\n"
        "        if i%7==0 and len(free)==2*len(base):\n"
        "            end=s['hi'] or s['lo'];samples=core.scale_path_samples(source,end,count=11);anchor=core.path_fit_scale_centre(source,samples);factor=1-max(.005,.04*h/step)\n"
        "            try:_,scaled,_=core.feasible_scale_centre(source,samples,factor,lambda c:engine.validate_region(c.p,dict(s,mode19=c.mode)));p=scaled.serial()\n"
        "            except (ValueError,TypeError):p=core.scale_mechanism_points(m.mode,p,factor,anchor)\n"
        "        elif i%7 in (4,5,6):\n"
        "            for k,j in free:\n"
        "                if rng.random()<.6:p[k][j]+=float(rng.uniform(-h,h))\n"
        "        else:\n"
        "            k,j=free[(cursor//2)%len(free)];p[k][j]+=h*(1 if cursor%2==0 else -1);cursor+=1\n"
        "        trial(p);progress(min(budget,max(0,n-1)),budget)\n"
        "    # Verify the near miss at the same resolution before offering coordinates.\n"
        "    if near and not cancelled() and (near[1]['settings']['step']>fine['step']):\n"
        "        try:\n"
        "            r=engine.evaluate(near[0],fine);item=(near[0],r,near[2]);near=(*item,rank_near(item));\n"
        "            if feasible(r) and (best is None or near[2]<best[2]):best=near[:3]\n"
        "        except (ValueError,ArithmeticError,KeyError,TypeError):near=None\n"
        "    if baseline and not feasible(baseline[1]) and (near is None or rank_near(baseline)>near[3]):near=(*baseline,rank_near(baseline))\n"
        "    return dict(baseline=baseline,best=best,near=near,rejected=stats,evaluations=n,cancelled=cancelled())\n"
        "\n"
        "\n"
        "def recommendation_text(m,result,s):\n"
        "    lines=[f\"Evaluations: {result['evaluations']} (baseline included). Fine rescans are additional.\"]\n"
        "    base=result.get('baseline');best=result.get('best');near=result.get('near');chosen=best or near\n"
        "    if base:\n"
        "        b=base[1];lines.append(f\"Original: {base[2]:.1f} mm material | safe {b['best']['safe']:.2f}° | {b['hits']} failing poses\")\n"
        "    if chosen:\n"
        "        candidate,r,length=chosen[:3];b=r['best'];passed=feasible(r)\n"
        "        lines.append(f\"\\n{'VERIFIED FEASIBLE' if passed else 'NEAR MISS — DO NOT APPLY AS FEASIBLE'}: {length:.1f} mm | safe {b['safe']:.2f}° | transmission {b.get('quality')}° | {r['hits']} failing poses\")\n"
        "        if b.get('first'):lines.append(f\"First collision at {b['first']['angle']:.2f}°: \"+', '.join(b['first']['groups']))\n"
        "        path=r.get('opening_path',{});\n"
        "        if path.get('first_angle') is not None:lines.append(f\"First dip {path['first_angle']:.2f}°, worst margin {path.get('worst_margin')} mm\")\n"
        "        lines.extend(rejection(r));lines.append('\\nRecommended coordinates (vehicle mm):\\nJoint       Y          Z         ΔY         ΔZ')\n"
        "        c=s['v19']\n"
        "        for k,p in candidate.p.items():\n"
        "            old=core.vehicle(m.p[k],c);new=core.vehicle(p,c);d=new-old;lines.append(f'{k:5} {new[0]:10.2f} {new[1]:10.2f} {d[0]:10.2f} {d[1]:10.2f}')\n"
        "        lengths=r.get('v19_metrics',{}).get('member_material_lengths',{});lines.append('\\nMember lengths: '+', '.join(f'{k} {v:.1f} mm' for k,v in lengths.items()))\n"
        "        if not passed and candidate.serial()==m.serial():lines.append('No improvement over the original was verified. The coordinates above are the baseline, not a new design.')\n"
        "        if not passed:lines.append('Inspect the named failing pair at its first angle. Adjust a route or an unlocked pivot, then rescan; this is not an accepted candidate.')\n"
        "    else:lines.append('No evaluable candidate. Review mounting and length limits, and coordinate locks.')\n"
        "    if result['rejected']:lines.append('\\nMost common rejection reasons:');lines.extend(f'{k}: {v}' for k,v in sorted(result['rejected'].items(),key=lambda kv:-kv[1])[:8])\n"
        "    return '\\n'.join(lines)\n"
        "\n"
        "\n"
        "class ViewerV36(prev.ViewerV35):\n"
        "    def __init__(self,root,folder=None):\n"
        "        self._route_draw=None\n"
        "        super().__init__(root,folder);prev.previous.VERSION=VERSION\n"
        "        self.c19.update(config6(self.c19));root.title('Blue Sky Solar | TAB hinge V32.6 — routed links and lift-off')\n"
        "        menu=root.nametowidget(root.cget('menu'));tools=next((root.nametowidget(menu.entrycget(i,'menu')) for i in range(menu.index('end')+1) if menu.type(i)=='cascade' and menu.entrycget(i,'label')=='Tools'),None)\n"
        "        if tools is not None:\n"
        "            tools.add_separator();tools.add_command(label='Draw rigid link…',command=self.draw_link);tools.add_command(label='Straighten link…',command=self.straighten_link);tools.add_command(label='Lift-off / optimizer settings…',command=self.options6)\n"
        "        f=self.row(self.opt_tab);ttk.Button(f,text='Search settings…',command=self.options6).pack(side='left');ttk.Button(f,text='Compact search',command=self.start_compact).pack(side='left',padx=4);ttk.Button(f,text='Recommendations',command=self.show_advice).pack(side='left')\n"
        "        self.status.set('V32.6 | Draw rigid link and lift-off/search settings in Tools.');self.invalidate();self.update_library();self.refresh()\n"
        "    def settings(self):\n"
        "        s=super().settings();s['release_rule']=RULE;s['v19'].update(config6(s['v19']));return s\n"
        "    def load_design(self):\n"
        "        i=self.chosen()\n"
        "        if i is None:return super().load_design()\n"
        "        def load():\n"
        "            old=copy.deepcopy(self.c19);cfg=candidate_config(self.designs[i]);self.c19.update(cfg)\n"
        "            try:\n"
        "                super(ViewerV36,self).load_design()\n"
        "                if self._candidate_load_ok:self.c19.update(cfg);self.save_state();self.refresh()\n"
        "                else:self.c19=old;self.sync_fields();self.refresh()\n"
        "            except Exception:\n"
        "                self.c19=old;self.sync_fields();self.refresh();raise\n"
        "        return self.history_action('load candidate',load)\n"
        "\n"
        "    def options6(self):\n"
        "        w=tk.Toplevel(self.root);w.title('Lift-off and optimization constraints');w.transient(self.root);cfg=config6(self.c19);fields={}\n"
        "        cfg.update({k:float(self.c19.get(k,0)) for k in ('min_link','max_link','spacing')})\n"
        "        entries=[('Min pin-to-pin length (mm)','min_link'),('Max pin-to-pin length (mm)','max_link'),('Min joint spacing (mm)','spacing'),('TAB/BAB grace (°; 0 = off)','closed_grace_deg'),('Max member material length (mm)','max_material_link'),('Max total material length (mm)','max_total_material'),('Min transmission angle (°)','min_transmission'),('Compact trial budget','compact_budget'),('Initial search step (mm)','compact_step'),('Max pivot shift in compact search (mm)','compact_max_move')]\n"
        "        for label,k in entries:\n"
        "            f=ttk.Frame(w,padding=4);f.pack(fill='x');ttk.Label(f,text=label,width=42).pack(side='left');v=tk.StringVar(value=str(cfg[k]));fields[k]=v;ttk.Entry(f,textvariable=v,width=10).pack(side='left')\n"
        "        ttk.Label(w,text='0 disables optional limits. Grace requires the TAB/BAB seam option.\\nActual contact remains a failure; original pin-span limits still apply.',justify='left').pack(padx=8,pady=5)\n"
        "        def apply():\n"
        "            try:\n"
        "                updated=config6(dict(cfg,**{k:v.get() for k,v in fields.items()}))\n"
        "                for k in ('min_link','max_link','spacing'):\n"
        "                    v=float(fields[k].get())\n"
        "                    if not math.isfinite(v) or v<0:raise ValueError('Pin limits and spacing must be finite and nonnegative.')\n"
        "                    updated[k]=v\n"
        "                if updated['max_link'] and updated['min_link']>updated['max_link']:raise ValueError('Minimum span exceeds maximum span.')\n"
        "                def save():self.c19.update(updated);self.sync_fields();self.changed19()\n"
        "                self.history_action('lift-off/search settings',save);w.destroy()\n"
        "            except (ValueError,TypeError) as e:messagebox.showerror('Invalid setting',str(e),parent=w)\n"
        "        ttk.Button(w,text='Apply',command=apply).pack(pady=8)\n"
        "    def select_member(self,title):\n"
        "        if self.mechanism is None:self.status.set('Load a mechanism first.');return None\n"
        "        names=[k for k,e in core.physical_link_segments(self.mechanism.mode).items() if len(e)==1]\n"
        "        name=simpledialog.askstring(title,'Binary moving link: '+', '.join(names),parent=self.root)\n"
        "        if name is None:return None\n"
        "        name=name.strip().upper()\n"
        "        if name not in names:messagebox.showerror(title,'Select one of '+', '.join(names),parent=self.root);return None\n"
        "        return name\n"
        "    def draw_link(self):\n"
        "        name=self.select_member('Draw rigid link')\n"
        "        if name is None:return\n"
        "        self.stop_play();self.cancel_picking();self.reset();self.edit.set(False);self.drive.set('Mechanism');self.angle.set(0.)\n"
        "        self._route_draw=(self.mechanism.mode,name,self.mechanism.serial(),[]);self.status.set(f'{name}: click waypoints between the pins; right-click to finish; Esc cancels.');self.refresh()\n"
        "    def cancel_picking(self,*a,**k):\n"
        "        self._route_draw=None;return super().cancel_picking(*a,**k)\n"
        "    def click(self,e):\n"
        "        draw=self._route_draw\n"
        "        if draw is None:return super().click(e)\n"
        "        if e.inaxes!=self.ax or self.toolbar.mode:return\n"
        "        mode,name,points,way=draw\n"
        "        if self.mechanism is None or self.mechanism.mode!=mode or self.mechanism.serial()!=points:self._route_draw=None;return self.status.set('Mechanism changed; route cancelled.')\n"
        "        if e.button==1 and e.xdata is not None:\n"
        "            if len(way)>=30:return self.status.set('Maximum 30 intermediate points. Right-click to finish.')\n"
        "            way.append([float(e.xdata),float(e.ydata)]);self.refresh();return\n"
        "        if e.button==3:\n"
        "            a,b=core.physical_link_segments(mode)[name][0]\n"
        "            try:\n"
        "                route=encode_route(points[a],points[b],way);updated=copy.deepcopy(self.c19.get('link_routes',{}));updated.setdefault(mode,{})[name]=route\n"
        "                config6(dict(self.c19,link_routes=updated));s=self.settings();s['v19']['link_routes']=updated;core.check19(self.mechanism.p,mode,s,self.collision_geometry())\n"
        "                self._route_draw=None\n"
        "                def save():self.c19['link_routes']=updated;self.changed19()\n"
        "                self.history_action('draw rigid link',save);self.status.set(f'{name} routed. Pin geometry unchanged; run a fresh scan.')\n"
        "            except (ValueError,TypeError) as ex:messagebox.showerror('Invalid link route',str(ex),parent=self.root)\n"
        "    def straighten_link(self):\n"
        "        name=self.select_member('Straighten link')\n"
        "        if name is None:return\n"
        "        def save():self.c19.get('link_routes',{}).get(self.mechanism.mode,{}).pop(name,None);self.changed19()\n"
        "        self.history_action('straighten link',save)\n"
        "    def draw_joints(self,j,m):\n"
        "        super().draw_joints(j,m)\n"
        "        if not m or not hasattr(self,'_ground_ref') or not hasattr(self,'c19'):return\n"
        "        s={'v19':self.c19};ground=core.ground_joint_keys(m.mode);real=[];colors=[]\n"
        "        for i,(a,b) in enumerate(m.links()):\n"
        "            if a not in j or b not in j or (a in ground and b in ground):continue\n"
        "            name=next((k for k,edges in core.physical_link_segments(m.mode).items() if edges==((a,b),) or edges==((b,a),)),None)\n"
        "            route=route_for(m.mode,name,s) if name else None\n"
        "            if route is not None:\n"
        "                x,y=core.physical_link_segments(m.mode)[name][0];p=route_points(j[x],j[y],route);real.append(p)\n"
        "                art=self.link_labels[i];art.xy=p[len(p)//2];art.set_text(f'{name} routed {LineString(p).length:.1f}')\n"
        "            else:real.append([j[a],j[b]])\n"
        "            colors.append(core.edge_color(m.mode,(a,b)))\n"
        "        self.link_artist.set_segments(real);self.link_artist.set_color(colors)\n"
        "        draw=self._route_draw\n"
        "        if draw and self.mechanism and draw[0]==m.mode:\n"
        "            a,b=core.physical_link_segments(m.mode)[draw[1]][0];p=np.array([draw[2][a],*draw[3],draw[2][b]]);self.link_artist.set_segments(real+[p]);self.link_artist.set_color(colors+['#e11d94']);self.link_artist.set_visible(True)\n"
        "    def scan_text(self,r):\n"
        "        text=super().scan_text(r)\n"
        "        if r and r.get('settings',{}).get('release_rule')==RULE:\n"
        "            text+='\\nLift-off grace: %.2f° (TAB/BAB clearance only)'%r['settings']['v19'].get('closed_grace_deg',0.)\n"
        "            text+=' | Material length %.1f mm'%r.get('v19_metrics',{}).get('length',0.)\n"
        "            if r.get('extra_constraints'):text+='\\nLimits: '+'; '.join(r['extra_constraints'])\n"
        "        return text\n"
        "    def advice(self,r):\n"
        "        text=super().advice(r)\n"
        "        if r.get('extra_constraints'):text+='\\nConstraint failures: '+'; '.join(r['extra_constraints'])\n"
        "        b=r['best'];f=b.get('first')\n"
        "        if f and 'TAB vs BAB' in f['groups']:text+='\\nCheck the actual seam lift-off. Increase grace only for positive separation, not physical overlap.'\n"
        "        if f and any('Link ' in k for k in f['groups']):text+='\\nTry a routed rigid member for the named link; its pins remain unchanged. Verify its entire sweep.'\n"
        "        return text\n"
        "    def show_advice(self):\n"
        "        selected=self.opt_list.curselection() if hasattr(self,'opt_list') else ()\n"
        "        if selected and selected[0]<len(self._results):\n"
        "            mode,p,r=self._results[selected[0]];m=core.Mechanism(mode,p);cfg=r['settings']['v19'];origin=self.mechanism if self.mechanism and self.mechanism.mode==mode else m\n"
        "            result=dict(evaluations=0,baseline=None,best=(m,r,r['v19_metrics']['length']),near=None,rejected={})\n"
        "            text=recommendation_text(origin,result,r['settings']).replace('Evaluations: 0 (baseline included). Fine rescans are additional.','Selected global-search result; offsets relative to current same-topology mechanism (or zero if topology differs).')\n"
        "            return self.text_window('Global search recommendation',text)\n"
        "        r=self.scan_result\n"
        "        if not r:return self.status.set('Run a scan or compact search first.')\n"
        "        self.text_window('Mechanism recommendations',self.advice(r)+'\\n\\n'+self.scan_text(r))\n"
        "    def text_window(self,title,text):\n"
        "        w=tk.Toplevel(self.root);w.title(title);w.geometry('720x500');f=ttk.Frame(w);f.pack(fill='both',expand=True);t=tk.Text(f,wrap='word',font=('Consolas',10));bar=ttk.Scrollbar(f,command=t.yview);t.configure(yscrollcommand=bar.set);bar.pack(side='right',fill='y');t.pack(fill='both',expand=True);t.insert('1.0',text);t.configure(state='disabled');return w\n"
        "    def start_adaptive_compact(self):\n"
        "        if self._local_cancel is not None or self._opt is not None or self._refine_cancel is not None:return self.status.set('Another optimization is active.')\n"
        "        if not self.mechanism:return self.status.set('Load a mechanism first.')\n"
        "        if not self.save_opt_inputs():return\n"
        "        try:\n"
        "            cfg=config6(self.c19);s=copy.deepcopy(self.settings());geo=self.collision_geometry();m=core.Mechanism(self.mechanism.mode,self.mechanism.serial());sig=self.signature();locks=copy.deepcopy(self.c19.get('locks',{}));seed=int(self.c19.get('seed',42))\n"
        "            if not {'TAB','BAB'}<=set(geo):raise ValueError('Classify TAB and BAB first.')\n"
        "        except Exception as e:return messagebox.showerror('Compact search',str(e),parent=self.root)\n"
        "        budget=cfg['compact_budget'];step=cfg['compact_step'];q=queue.Queue();cancel=threading.Event();self._local_cancel=cancel;self.stop_play()\n"
        "        def worker():\n"
        "            try:q.put(('done',search6(m,s,geo,budget,step,seed,locks,cancel,lambda n,k:q.put(('progress',(n,k))))))\n"
        "            except Exception as e:q.put(('error',str(e)))\n"
        "        def poll():\n"
        "            try:\n"
        "                while True:\n"
        "                    kind,res=q.get_nowait()\n"
        "                    if kind=='progress':self.status.set(f'Compact search {res[0]}/{res[1]}');continue\n"
        "                    self._local_cancel=None\n"
        "                    if kind=='error':raise ValueError(res)\n"
        "                    if cancel.is_set():return self.status.set('Cancelled; design unchanged.')\n"
        "                    if self.signature()!=sig or self.settings()!=s or self.mechanism is None or self.mechanism.serial()!=m.serial():return self.status.set('Project changed during search; result discarded.')\n"
        "                    w=self.text_window('Compact search recommendations',recommendation_text(m,res,s));best=res['best']\n"
        "                    if best and best[0].serial()!=m.serial() and (not res['baseline'] or not feasible(res['baseline'][1]) or best[2]<res['baseline'][2]-1e-6):\n"
        "                        def apply():\n"
        "                            if self.signature()!=sig or self.settings()!=s or self.mechanism is None or self.mechanism.serial()!=m.serial():return messagebox.showerror('Stale result','Project changed; rerun search.',parent=w)\n"
        "                            self.install_mechanism(best[0]);self.save_state();w.destroy();self.status.set('Verified compact candidate applied; save as a new design.')\n"
        "                        ttk.Button(w,text='Apply verified candidate',command=apply).pack(pady=5)\n"
        "                    self.status.set(f'Compact search finished: {res[\"evaluations\"]} evaluations.');return\n"
        "            except queue.Empty:self.root.after(100,poll)\n"
        "            except Exception as e:self._local_cancel=None;messagebox.showerror('Compact search',str(e),parent=self.root)\n"
        "        threading.Thread(target=worker,daemon=True).start();self.root.after(100,poll)\n"
        "    def import_shared_project(self):\n"
        "        archive=filedialog.askopenfilename(parent=self.root,filetypes=[('Project ZIP','*.zip')])\n"
        "        if not archive:return\n"
        "        parent=filedialog.askdirectory(parent=self.root,title='Choose parent folder for imported project')\n"
        "        if not parent:return\n"
        "        name=simpledialog.askstring('New project','New folder name',initialvalue='TAB_Hinge_Imported_'+datetime.now().strftime('%Y%m%d_%H%M%S'),parent=self.root)\n"
        "        if not name:return\n"
        "        try:\n"
        "            if Path(name).name!=name or name in ('.','..') or '\\\\' in name or ':' in name:raise ValueError('Enter a simple new folder name.')\n"
        "            dest=prev.previous.import_project(archive,Path(parent)/name);subprocess.Popen([sys.executable,str(Path(__file__).resolve()),'--project',str(dest)]);self.status.set('Imported project opened separately: '+str(dest))\n"
        "        except Exception as e:messagebox.showerror('Import failed',str(e),parent=self.root)\n"
        "    def export_diagnostics(self):\n"
        "        base=self.folder/'TAB_Hinge_Diagnostics';before=set(base.glob('*.zip'));opener=self.open_folder;self.open_folder=lambda p:None\n"
        "        try:super().export_diagnostics()\n"
        "        finally:self.open_folder=opener\n"
        "        new=set(base.glob('*.zip'))-before\n"
        "        if len(new)==1:\n"
        "            path=new.pop();tmp=path.with_suffix('.tmp')\n"
        "            try:\n"
        "                with zipfile.ZipFile(path) as old,zipfile.ZipFile(tmp,'w',zipfile.ZIP_DEFLATED) as z:\n"
        "                    for info in old.infolist():\n"
        "                        data=old.read(info.filename)\n"
        "                        if info.filename=='diagnostic.json':\n"
        "                            d=json.loads(data);d['version']=VERSION;d['release_settings']=config6(self.c19);data=json.dumps(d,indent=2).encode()\n"
        "                        z.writestr(info.filename,data)\n"
        "                    z.write(Path(__file__),'TAB_Hinge_Viewer_V32_6.py')\n"
        "                os.replace(tmp,path);self.status.set('V32.6 diagnostic saved: '+str(path));opener(base)\n"
        "            except Exception as e:self.status.set('Diagnostic saved; V32.6 append failed: '+str(e))\n"
        "            finally:tmp.unlink(missing_ok=True)\n"
        "\n"
        "if __name__=='__main__':\n"
        "    parser=argparse.ArgumentParser();parser.add_argument('--project',type=Path,default=Path(__file__).resolve().parent);args=parser.parse_args();root=tk.Tk()\n"
        "    try:app=ViewerV36(root,args.project)\n"
        "    except Exception as e:messagebox.showerror('Viewer startup failed',str(e),parent=root);root.destroy();raise\n"
        "    root.mainloop()\n"
    ),
    7: (
        "\"\"\"V32.7: angular pivot editing, goal constraints, batch rescan and staged optimizer UI.\"\"\"\n"
        "import argparse, copy, json, math, queue, threading, subprocess, sys, hashlib\n"
        "from pathlib import Path\n"
        "from types import SimpleNamespace\n"
        "from datetime import datetime\n"
        "import tkinter as tk\n"
        "from tkinter import ttk, messagebox, filedialog\n"
        "import numpy as np\n"
        "try:\n"
        "    import TAB_Hinge_Viewer_V32_6 as prev\n"
        "except ModuleNotFoundError as exc:\n"
        "    if __name__=='__main__':\n"
        "        message=f\"Missing dependency: {exc.name}. Extract the ENTIRE V32.7 patch into one folder; keep all included Python modules together. Install requirements.txt if a Python package is missing.\"\n"
        "        try:\n"
        "            root=tk.Tk();root.withdraw();messagebox.showerror('Missing dependency',message,parent=root);root.destroy()\n"
        "        except tk.TclError:pass\n"
        "        raise SystemExit(message)\n"
        "    raise\n"
        "core=prev.core\n"
        "VERSION='V32.7'\n"
        "# Label, comparator, result section/key, default target, unit.\n"
        "GOALS={\n"
        " 'access':('UCA access margin at 90°','min','v19_metrics','access',0.,'mm'),\n"
        " 'gap':('Service gap','min','v19_metrics','gap',25.4,'mm'),\n"
        " 'clearance':('Minimum clearance margin','min',None,'clearance_margin',0.,'mm'),\n"
        " 'transmission':('Minimum safe transmission angle','min','best','quality',30.,'°'),\n"
        " 'seam':('Minimum sampled seam gap (1/5/10°)','min','v19_metrics','seam',0.,'mm'),\n"
        " 'sweep':('Swept hull area','max','v19_metrics','sweep',200000.,'mm²'),\n"
        " 'length':('Total moving-link material length','max','v19_metrics','length',1200.,'mm'),\n"
        " 'elevation':('TAB elevation margin at 90°','min','v19_metrics','elevation_margin',0.,'mm'),\n"
        "}\n"
        "\n"
        "def goal_config(c):\n"
        "    raw=(c or {}).get('goal_constraints',{})\n"
        "    if not isinstance(raw,dict):raise ValueError('Goal constraints must be a dictionary.')\n"
        "    out={}\n"
        "    for k,value in raw.items():\n"
        "        if k not in GOALS:raise ValueError('Unknown goal: '+str(k))\n"
        "        v=float(value)\n"
        "        if not math.isfinite(v):raise ValueError('Goal limit must be finite: '+k)\n"
        "        if k in ('gap','transmission','seam','sweep','length') and v<0:raise ValueError('Negative goal limit: '+k)\n"
        "        if k=='transmission' and v>90:raise ValueError('Transmission angle must be 0–90°.')\n"
        "        out[k]=v\n"
        "    return out\n"
        "\n"
        "def goal_checks(r,c):\n"
        "    out=[]\n"
        "    for key,limit in goal_config(c).items():\n"
        "        name,op,section,field,_,unit=GOALS[key];value=(r.get(section,{}) if section else r).get(field)\n"
        "        if key=='seam':\n"
        "            value=min(value.values()) if isinstance(value,dict) and all(k in value for k in ('1','5','10')) else None\n"
        "        try:valid=value is not None and math.isfinite(float(value))\n"
        "        except (TypeError,ValueError):valid=False\n"
        "        passed=valid and (float(value)>=limit-1e-7 if op=='min' else float(value)<=limit+1e-7)\n"
        "        out.append(dict(goal=key,label=name,op=op,limit=limit,value=float(value) if valid else None,unit=unit,passed=bool(passed)))\n"
        "    return out\n"
        "\n"
        "_old_evaluate=core.Engine19.evaluate\n"
        "_old_feasible=core.full_range_feasible\n"
        "_old_score=core.score19\n"
        "\n"
        "def score(r,c):\n"
        "    if r.get('settings',{}).get('goal_rule')!=VERSION:return _old_score(r,c)\n"
        "    cfg=copy.deepcopy(c);weights=list(cfg['weights'])\n"
        "    for i,key in enumerate(GOALS):\n"
        "        if key in goal_config(cfg):weights[i]=0.\n"
        "    cfg['weights']=weights\n"
        "    return _old_score(r,cfg) if sum(weights)>0 else 0.\n"
        "\n"
        "def feasible(r):\n"
        "    return _old_feasible(r) and not r.get('goal_constraint_failed',False) and not r.get('batch_error')\n"
        "\n"
        "def evaluate(self,m,s):\n"
        "    r=_old_evaluate(self,m,s)\n"
        "    if s.get('goal_rule')!=VERSION:return r\n"
        "    checks=goal_checks(r,r['settings']['v19']);r['goal_checks']=checks\n"
        "    fails=[f'{x[\"label\"]}: {x[\"value\"] if x[\"value\"] is not None else \"unavailable\"} {x[\"unit\"]}; requires {\"≥\" if x[\"op\"]==\"min\" else \"≤\"} {x[\"limit\"]:g} {x[\"unit\"]}' for x in checks if not x['passed']]\n"
        "    r['goal_constraint_failed']=bool(fails);r['extra_constraints']=list(r.get('extra_constraints',[]))+fails;r['extra_constraint_failed']=bool(r['extra_constraints']);r['full_range_feasible']=feasible(r)\n"
        "    penalty=sum(20. if x['value'] is None else min(20.,10.*abs(x['value']-x['limit'])/max(1.,abs(x['limit']))) for x in checks if not x['passed'])\n"
        "    r['score19']=max(0.,r['score19']-penalty)\n"
        "    return r\n"
        "\n"
        "core.score19=score;core.Engine19.evaluate=evaluate;core.full_range_feasible=feasible\n"
        "\n"
        "\n"
        "def angle_point(point,anchor,angle,relative=True):\n"
        "    p=np.asarray(point,float);a=np.asarray(anchor,float);delta=p-a;radius=float(np.linalg.norm(delta));angle=float(angle)\n"
        "    if not np.isfinite(p).all() or not np.isfinite(a).all() or not math.isfinite(angle) or radius<=core.EPS:raise ValueError('Use distinct points and a finite angle.')\n"
        "    theta=math.radians(angle)+(math.atan2(delta[1],delta[0]) if relative else 0.)\n"
        "    return (a+radius*np.array([math.cos(theta),math.sin(theta)])).tolist()\n"
        "\n"
        "\n"
        "def complete_metrics(d,default_settings):\n"
        "    \"\"\"Readable legacy rows without inventing metrics. Preserve existing fields.\"\"\"\n"
        "    r=d.get('metrics')\n"
        "    if not isinstance(r,dict):r={};d['metrics']=r\n"
        "    if not isinstance(r.get('settings'),dict):r['settings']={}\n"
        "    saved=r['settings'];r['settings']={**copy.deepcopy(default_settings),**saved}\n"
        "    if not isinstance(r.get('best'),dict):r['best']={}\n"
        "    for k,v in dict(safe=0.,clear=None,quality=None,first=None,stopped=True,safe_input=0.,reach=0.,rot=0.).items():r['best'].setdefault(k,v)\n"
        "    for k,v in dict(hits=0,total=0,branches=[],marks=[],pair_minima={},global_clear=None,global_clear_pair=None,max_rot=0.,clearance_margin=None).items():r.setdefault(k,v)\n"
        "    d.setdefault('signature','UNSCANNED');return r\n"
        "\n"
        "\n"
        "def scan_saved(d,current,snapshot,all_curves,geom_hash,planes,pairs):\n"
        "    \"\"\"Evaluate a frozen saved snapshot; never restore it into the running UI.\"\"\"\n"
        "    d=copy.deepcopy(d);mode=d['mode'];m=core.Mechanism(mode,d['points']);saved_snapshot=d.get('geometry_snapshot');p=saved_snapshot or snapshot\n"
        "    if p.get('geometry_hash')!=geom_hash or p.get('scale')!=core.SCALE:raise ValueError('Different geometry CSV or scale.')\n"
        "    assignments=p['assignments'];deleted=set(p.get('deleted',[]))\n"
        "    if set(assignments)!=set(all_curves) or not deleted<=set(all_curves) or any(v not in core.COLORS for v in assignments.values()):raise ValueError('Saved curve IDs or classifications are invalid.')\n"
        "    source=SimpleNamespace(curves={k:v for k,v in all_curves.items() if k not in deleted},assignment=assignments,collision_cache=None)\n"
        "    geo=core.App.collision_geometry(source)\n"
        "    if not {'TAB','BAB'}<=set(geo):raise ValueError('Classify TAB and BAB in saved geometry first.')\n"
        "    stored=(d.get('metrics') or {}).get('settings',{}) or {};s={**copy.deepcopy(current),**copy.deepcopy(stored)}\n"
        "    cfg=core.upgrade32(stored.get('v19'),base=current['v19']);cfg=core.upgrade32(p.get('v19_requirements') if saved_snapshot else None,base=cfg)\n"
        "    cfg.update(prev.candidate_config(d));cfg['goal_constraints']=goal_config({**(stored.get('v19') or {}),**((p.get('v19_requirements') or {}) if saved_snapshot else {})})\n"
        "    # Keep saved setup/geometry, use current release's validation rules. Fine scan.\n"
        "    s.update(v19=cfg,mode19=mode,planes=core.normalized_planes(mode,stored.get('planes',planes[mode])),pair_clearances=core.normalize_clearances(mode,stored.get('pair_clearances',pairs[mode])),boundary=p.get('boundary') if p.get('restrict') else None,exclusion=p.get('exclusion') if p.get('restrict_exclusion') else None,release_rule=prev.RULE,opening_path_rule=prev.prev.PATH_RULE,goal_rule=VERSION,auto_upward_direction=False,step=min(.5,float(s.get('step',.5))))\n"
        "    sig=hashlib.sha256(json.dumps([geom_hash,core.SCALE,assignments,sorted(deleted)],sort_keys=True).encode()).hexdigest()\n"
        "    s['closed_groups']=list(p.get('closed_groups',[])) if p.get('closed_signature')==sig else []\n"
        "    r=core.Engine19(geo).evaluate(m,s)\n"
        "    r['batch_geometry_source']='saved snapshot' if saved_snapshot else 'current geometry fallback';d['metrics']=r;d['signature']=sig;return d\n"
        "\n"
        "\n"
        "class ViewerV37(prev.ViewerV36):\n"
        "    def __init__(self,root,folder=None):\n"
        "        self._batch_cancel=None;self._allow_input=False\n"
        "        super().__init__(root,folder);prev.prev.previous.VERSION=VERSION\n"
        "        self.c19['goal_constraints']=goal_config(self.c19)\n"
        "        root.title('Blue Sky Solar | TAB hinge V32.7 — optimizer workflow')\n"
        "        self.tabs.add(self.opt_id,text='6 Optimize');self.tabs.tab(self.opt_id,state='normal')\n"
        "        f=ttk.Frame(self.opt_tab,padding=(4,3));children=self.opt_tab.winfo_children();f.pack(fill='x',before=children[0] if children else None)\n"
        "        ttk.Label(f,text='Search workflow',font=('Segoe UI',11,'bold')).pack(anchor='w')\n"
        "        row=self.row(f)\n"
        "        for label,fn in [('1 Rough search',self.rough_search),('2 Refine',lambda:self.local_stage(False)),('3 Fine polish',lambda:self.local_stage(True))]:ttk.Button(row,text=label,command=fn).pack(side='left',padx=2)\n"
        "        row=self.row(f);ttk.Button(row,text='Goals / constraints',command=self.goal_window).pack(side='left');ttk.Button(row,text='Limits / search settings',command=self.options6).pack(side='left',padx=3)\n"
        "        row=self.row(f);ttk.Button(row,text='How it works',command=self.optimizer_help).pack(side='left');ttk.Button(row,text='Cancel local search',command=self.cancel_compact).pack(side='left',padx=3)\n"
        "        ttk.Label(f,text='Rough → load a verified result → refine → fine polish',wraplength=405).pack(anchor='w')\n"
        "        row=self.row(self.mech);ttk.Button(row,text='Change point angle…',command=self.point_angle).pack(side='left')\n"
        "        row=self.row(self.library);ttk.Button(row,text='Scan everything',command=self.scan_everything).pack(side='left');ttk.Button(row,text='Cancel batch',command=self.cancel_batch).pack(side='left',padx=4)\n"
        "        self.update_library();self.status.set('V32.7 | Optimize tab • batch scan • angular pivot editing')\n"
        "    def settings(self):\n"
        "        s=super().settings();s['goal_rule']=VERSION;s['v19']['goal_constraints']=goal_config(s['v19']);return s\n"
        "    def tab_changed(self,*args):\n"
        "        super().tab_changed(*args)\n"
        "        if hasattr(self,'opt_id') and self.tabs.tab(self.opt_id,'state')=='hidden':\n"
        "            self.tabs.add(self.opt_id,text='6 Optimize',state='normal')\n"
        "    def update_guide(self):\n"
        "        super().update_guide()\n"
        "        if hasattr(self,'opt_id') and self.tabs.select()==self.opt_id and hasattr(self,'guide_title'):\n"
        "            self.guide_title.set('Optimize the mechanism');self.guide_text.set('Set limits, search broadly, then refine a verified candidate.');self.next_btn.configure(state='disabled')\n"
        "    def validate_region(self,points,settings=None):\n"
        "        # UI placement is intentionally permissive; Engine19 is never bypassed.\n"
        "        if settings is None:return\n"
        "        return super().validate_region(points,settings)\n"
        "    def install_mechanism(self,m,repair_joint=None):\n"
        "        result=super().install_mechanism(m,repair_joint)\n"
        "        try:core.Engine19(self.collision_geometry()).validate_region(m.p,dict(self.settings(),mode19=m.mode))\n"
        "        except (ValueError,KeyError,TypeError) as e:self.status.set('Geometry loaded as an unverified seed — mounting/length check: '+str(e))\n"
        "        return result\n"
        "    def load_design(self):\n"
        "        i=self.chosen()\n"
        "        if i is None:return super().load_design()\n"
        "        d=self.designs[i];p=d.get('geometry_snapshot') or {};stored=(d.get('metrics') or {}).get('settings') or {}\n"
        "        goals=goal_config({**(stored.get('v19') or {}),**(p.get('v19_requirements') or {})})\n"
        "        def load():\n"
        "            super(ViewerV37,self).load_design()\n"
        "            if self._candidate_load_ok:\n"
        "                self.c19['goal_constraints']=goals;self.save_state();self.refresh()\n"
        "        return self.history_action('load candidate',load)\n"
        "    def update_library(self):\n"
        "        # Legacy metrics may have holes; display placeholders rather than crash.\n"
        "        if not hasattr(self,'table'):return\n"
        "        try:s=self.settings_safe() or {}\n"
        "        except (AttributeError,TypeError,KeyError):s={}\n"
        "        for d in self.designs:complete_metrics(d,s)\n"
        "        self.table.delete(*self.table.get_children());sig=self.signature()\n"
        "        def fmt(v):return '—' if v is None else f'{v:.1f}' if isinstance(v,(int,float)) else str(v)\n"
        "        for i,d in enumerate(self.designs):\n"
        "            r=d['metrics'];b=r['best'];known=bool(r.get('total')) and not r.get('batch_error');same=d.get('signature')==sig and {k:v for k,v in r['settings'].items() if k!='step'}=={k:v for k,v in s.items() if k!='step'}\n"
        "            flag=('YES ' if d.get('shortlist') else '')+('ERROR' if r.get('batch_error') else 'UNSCANNED' if not known else ('PASS' if feasible(r) else 'FAIL')+(' *' if not same else ''))\n"
        "            try:ratio=self.ratio_string(core.Mechanism(d['mode'],d['points']))\n"
        "            except (ValueError,KeyError,TypeError):ratio='Invalid geometry'\n"
        "            self.table.insert('','end',iid=str(i),values=(d.get('name','Unnamed'),d.get('mode','?'),fmt(b.get('safe')) if known else '—',fmt(b.get('clear')) if known else '—',fmt(b.get('quality')) if known else '—',r.get('hits') if known else '—',flag,ratio))\n"
        "    def design_selected(self,event=None):\n"
        "        i=self.chosen()\n"
        "        if i is None:return\n"
        "        r=self.designs[i]['metrics']\n"
        "        if r.get('batch_error') or not r.get('total'):return self.guidance.set(r.get('batch_error','No complete scan. Use Scan everything.'))\n"
        "        try:return super().design_selected(event)\n"
        "        except (KeyError,TypeError,ValueError):self.guidance.set('Stored results incomplete. Use Scan everything.')\n"
        "    def scan_text(self,r):\n"
        "        text=super().scan_text(r)\n"
        "        if r and r.get('goal_checks'):\n"
        "            text+='\\nGoal constraints: '+ '; '.join(f\"{x['label']} {'PASS' if x['passed'] else 'FAIL'} ({x['value'] if x['value'] is not None else 'unavailable'} {x['unit']}; {'≥' if x['op']=='min' else '≤'} {x['limit']:g})\" for x in r['goal_checks'])\n"
        "        return text\n"
        "    def point_angle(self):\n"
        "        if self.mechanism is None:return self.status.set('Load a mechanism first.')\n"
        "        m=self.mechanism;keys=list(m.p);w=tk.Toplevel(self.root);w.title('Change point angle');w.transient(self.root)\n"
        "        point=tk.StringVar(value=self.selected_joint.get() if self.selected_joint.get() in keys else keys[0]);anchor=tk.StringVar(value=next(k for k in keys if k!=point.get()));ang=tk.StringVar(value='5');relative=tk.BooleanVar(value=True)\n"
        "        for label,v in [('Move joint',point),('Rotate about joint',anchor)]:\n"
        "            f=self.row(w);ttk.Label(f,text=label,width=20).pack(side='left');ttk.Combobox(f,textvariable=v,values=keys,state='readonly',width=6).pack(side='left')\n"
        "        f=self.row(w);ttk.Label(f,text='Angle (degrees)',width=20).pack(side='left');ttk.Entry(f,textvariable=ang,width=10).pack(side='left');ttk.Checkbutton(w,text='Relative rotation (off = absolute bearing from +Y)',variable=relative).pack(anchor='w');ttk.Label(w,text='Positive angle rotates toward +Z; pivot spacing stays constant.').pack(anchor='w')\n"
        "        def apply():\n"
        "            try:\n"
        "                if self.mechanism is not m:raise ValueError('Mechanism changed; reopen editor.')\n"
        "                k,a=point.get(),anchor.get();p=m.serial();v=angle_point(core.vehicle(p[k],self.c19),core.vehicle(p[a],self.c19),float(ang.get()),relative.get());p[k]=core.drawing(v,self.c19).tolist();self.install_mechanism(core.Mechanism(m.mode,p),repair_joint=k);self.save_state();w.destroy()\n"
        "            except (ValueError,KeyError,TypeError) as e:messagebox.showerror('Point angle',str(e),parent=w)\n"
        "        ttk.Button(w,text='Apply angle',command=apply).pack(pady=5)\n"
        "    def goal_window(self):\n"
        "        w=tk.Toplevel(self.root);w.title('Goals and hard constraints');w.transient(self.root);cfg=goal_config(self.c19);fields={}\n"
        "        ttk.Label(w,text='Checked = hard requirement, unchecked = weighted objective.').pack(anchor='w',padx=6)\n"
        "        for key,(label,op,_,__,default,unit) in GOALS.items():\n"
        "            f=self.row(w);enabled=tk.BooleanVar(value=key in cfg);v=tk.StringVar(value=str(cfg.get(key,default)));ttk.Checkbutton(f,text=label,variable=enabled,width=35).pack(side='left');ttk.Label(f,text='≥' if op=='min' else '≤').pack(side='left');ttk.Entry(f,textvariable=v,width=10).pack(side='left');ttk.Label(f,text=unit).pack(side='left');fields[key]=(enabled,v)\n"
        "        def apply():\n"
        "            try:\n"
        "                goals=goal_config({'goal_constraints':{k:v.get() for k,(b,v) in fields.items() if b.get()}})\n"
        "                def save():self.c19['goal_constraints']=goals;self.changed19()\n"
        "                self.history_action('goal constraints',save);w.destroy()\n"
        "            except (ValueError,TypeError) as e:messagebox.showerror('Invalid goal',str(e),parent=w)\n"
        "        ttk.Button(w,text='Apply',command=apply).pack(pady=5)\n"
        "    def optimizer_help(self):\n"
        "        self.text_window('Optimizer workflow','1. Rough search: differential evolution samples joint coordinates across selected topology mounting regions; 2° screening, top leaders verified at 0.5° or finer.\\n2. Load a verified result, or manually place a rough seed. Refine: local proportional scaling, individual and combined perturbations, multiple centres; 10 mm initial step.\\n3. Fine polish: same local search with 2 mm initial step and larger budget.\\nHard constraints reject infeasible candidates. Weighted global objectives are normalized; constrained goals are removed from the weighted score. Local compact search minimizes material length, using score as a tie breaker. Near misses are advice only. Missing constraint metrics fail; scan sampling is not continuous verification. Coordinate locks apply to the active topology. No guarantee of a global optimum.')\n"
        "    def busy(self):return self._batch_cancel is not None or self._local_cancel is not None or self._opt is not None or self._refine_cancel is not None\n"
        "    def rough_search(self):\n"
        "        if self.busy():return self.status.set('Another operation is active.')\n"
        "        return self.start_opt()\n"
        "    def local_stage(self,fine):\n"
        "        if self.busy():return self.status.set('Another operation is active.')\n"
        "        if self.mechanism is None:return self.status.set('Load a mechanism or rough result first.')\n"
        "        step=2. if fine else 10.;budget=max(int(self.c19.get('compact_budget',64)),96 if fine else 48)\n"
        "        if not messagebox.askyesno('Fine polish' if fine else 'Refine',f'Use {step:g} mm initial step and {budget} trials? Other limits and locks remain unchanged.',parent=self.root):return\n"
        "        self.c19.update(compact_step=step,compact_budget=budget);return self.start_compact()\n"
        "    def refine(self):\n"
        "        if self._batch_cancel is not None:return self.status.set('Cancel batch scan first.')\n"
        "        return super().refine()\n"
        "    def start_opt(self):\n"
        "        if self._batch_cancel is not None:return self.status.set('Cancel batch scan first.')\n"
        "        return super().start_opt()\n"
        "    def start_compact(self):\n"
        "        if self._batch_cancel is not None:return self.status.set('Cancel batch scan first.')\n"
        "        return super().start_compact()\n"
        "    def scan_everything(self):\n"
        "        if self.busy():return self.status.set('Another operation is active.')\n"
        "        if not self.designs:return self.status.set('No saved designs.')\n"
        "        if not messagebox.askyesno('Scan everything','Rescan all saved mechanisms with their own saved geometry and settings, using current validation rules and ≤0.5° steps? Original library will be backed up. Active mechanism will not change.',parent=self.root):return\n"
        "        try:\n"
        "            initial=copy.deepcopy(self.designs);s=copy.deepcopy(self.settings());p=self.snapshot();curves=copy.deepcopy(self.all_curves);h=self.geometry_hash;planes={m:self.active_planes(m) for m in core.JOINTS};pairs={m:self.active_pair_clearances(m) for m in core.JOINTS}\n"
        "        except Exception as e:return messagebox.showerror('Batch scan',str(e),parent=self.root)\n"
        "        cancel=threading.Event();self._batch_cancel=cancel;q=queue.Queue();self.status.set('Batch scan started…')\n"
        "        def worker():\n"
        "            updated=[]\n"
        "            for i,d in enumerate(initial):\n"
        "                if cancel.is_set():break\n"
        "                try:out=scan_saved(d,s,p,curves,h,planes,pairs)\n"
        "                except Exception as e:\n"
        "                    out=copy.deepcopy(d);r=complete_metrics(out,s);r['batch_error']=str(e);r['full_range_feasible']=False;out['signature']='BATCH_RESCAN_FAILED'\n"
        "                updated.append(out);q.put(('progress',i+1))\n"
        "            q.put(('done',updated))\n"
        "        def poll():\n"
        "            try:\n"
        "                while True:\n"
        "                    kind,val=q.get_nowait()\n"
        "                    if kind=='progress':self.status.set(f'Scanning saved designs {val}/{len(initial)}');continue\n"
        "                    self._batch_cancel=None\n"
        "                    if cancel.is_set():return self.status.set('Batch cancelled; library unchanged.')\n"
        "                    if self.designs!=initial:return self.status.set('Library changed during batch; results discarded.')\n"
        "                    backup=self.designfile.with_name(self.designfile.stem+'_before_batch_'+datetime.now().strftime('%Y%m%d_%H%M%S_%f')+'.json');self.write_json(backup,{'designs':initial});self.write_json(self.designfile,{'designs':val});self.designs=val;self.update_library();errors=sum(bool(d['metrics'].get('batch_error')) for d in val);passed=sum(feasible(d['metrics']) for d in val);self.status.set(f'Batch complete: {passed} pass, {len(val)-passed-errors} fail, {errors} errors. Backup saved.');self.text_window('Batch scan summary','\\n'.join(f'{d.get(\"name\")}: '+(d['metrics'].get('batch_error') or ('PASS' if feasible(d['metrics']) else 'FAIL')+' | '+d['metrics'].get('batch_geometry_source','')) for d in val));return\n"
        "            except queue.Empty:self.root.after(100,poll)\n"
        "            except Exception as e:self._batch_cancel=None;messagebox.showerror('Batch scan',str(e),parent=self.root)\n"
        "        threading.Thread(target=worker,daemon=True).start();self.root.after(100,poll)\n"
        "    def cancel_batch(self):\n"
        "        if self._batch_cancel:self._batch_cancel.set();self.status.set('Cancelling batch after current scan…')\n"
        "    def close_viewer(self):\n"
        "        self.cancel_batch();super().close_viewer()\n"
        "    def import_shared_project(self):\n"
        "        # Parent launches its own module. Keep imported projects on this release.\n"
        "        archive=filedialog.askopenfilename(parent=self.root,filetypes=[('Project ZIP','*.zip')]);\n"
        "        if not archive:return\n"
        "        parent=filedialog.askdirectory(parent=self.root,title='Choose parent folder for imported project')\n"
        "        if not parent:return\n"
        "        from tkinter import simpledialog\n"
        "        name=simpledialog.askstring('New project','New folder name',initialvalue='TAB_Hinge_Imported_'+datetime.now().strftime('%Y%m%d_%H%M%S'),parent=self.root)\n"
        "        if not name:return\n"
        "        try:\n"
        "            if Path(name).name!=name or name in ('.','..') or '\\\\' in name or ':' in name:raise ValueError('Enter a simple new folder name.')\n"
        "            dest=prev.prev.previous.import_project(archive,Path(parent)/name);subprocess.Popen([sys.executable,str(Path(__file__).resolve()),'--project',str(dest)]);self.status.set('Imported project opened separately: '+str(dest))\n"
        "        except Exception as e:messagebox.showerror('Import failed',str(e),parent=self.root)\n"
        "\n"
        "if __name__=='__main__':\n"
        "    parser=argparse.ArgumentParser();parser.add_argument('--project',type=Path,default=Path(__file__).resolve().parent);args=parser.parse_args();root=tk.Tk()\n"
        "    try:app=ViewerV37(root,args.project)\n"
        "    except Exception as e:messagebox.showerror('Viewer startup failed',str(e),parent=root);root.destroy();raise\n"
        "    root.mainloop()\n"
    ),
    8: (
        "\"\"\"V32.8: TAB-driven kinematic limit diagnostics and project-folder recovery.\"\"\"\n"
        "import argparse, copy, json, math, queue, threading, subprocess, sys, hashlib\n"
        "from pathlib import Path\n"
        "from types import SimpleNamespace\n"
        "from datetime import datetime\n"
        "import tkinter as tk\n"
        "from tkinter import ttk, messagebox, filedialog\n"
        "import numpy as np\n"
        "try:\n"
        "    import TAB_Hinge_Viewer_V32_6 as prev\n"
        "except ModuleNotFoundError as exc:\n"
        "    if __name__=='__main__':\n"
        "        message=f\"Missing dependency: {exc.name}. Extract the ENTIRE V32.8 patch into one folder; keep all included Python modules together. Install requirements.txt if a Python package is missing.\"\n"
        "        try:\n"
        "            root=tk.Tk();root.withdraw();messagebox.showerror('Missing dependency',message,parent=root);root.destroy()\n"
        "        except tk.TclError:pass\n"
        "        raise SystemExit(message)\n"
        "    raise\n"
        "core=prev.core\n"
        "VERSION='V32.8'\n"
        "# Label, comparator, result section/key, default target, unit.\n"
        "GOALS={\n"
        " 'access':('UCA access margin at 90°','min','v19_metrics','access',0.,'mm'),\n"
        " 'gap':('Service gap','min','v19_metrics','gap',25.4,'mm'),\n"
        " 'clearance':('Minimum clearance margin','min',None,'clearance_margin',0.,'mm'),\n"
        " 'transmission':('Minimum safe transmission angle','min','best','quality',30.,'°'),\n"
        " 'seam':('Minimum sampled seam gap (1/5/10°)','min','v19_metrics','seam',0.,'mm'),\n"
        " 'sweep':('Swept hull area','max','v19_metrics','sweep',200000.,'mm²'),\n"
        " 'length':('Total moving-link material length','max','v19_metrics','length',1200.,'mm'),\n"
        " 'elevation':('TAB elevation margin at 90°','min','v19_metrics','elevation_margin',0.,'mm'),\n"
        " 'change_point':('Minimum kinematic reach (lock-out)','min','kinematic_limit','reach',100.,'°'),\n"
        "}\n"
        "\n"
        "def goal_config(c):\n"
        "    raw=(c or {}).get('goal_constraints',{})\n"
        "    if not isinstance(raw,dict):raise ValueError('Goal constraints must be a dictionary.')\n"
        "    out={}\n"
        "    for k,value in raw.items():\n"
        "        if k not in GOALS:raise ValueError('Unknown goal: '+str(k))\n"
        "        v=float(value)\n"
        "        if not math.isfinite(v):raise ValueError('Goal limit must be finite: '+k)\n"
        "        if k in ('gap','transmission','seam','sweep','length') and v<0:raise ValueError('Negative goal limit: '+k)\n"
        "        if k=='change_point' and not 0<=v<=180:raise ValueError('Kinematic reach must be 0–180°.')\n"
        "        if k=='transmission' and v>90:raise ValueError('Transmission angle must be 0–90°.')\n"
        "        out[k]=v\n"
        "    return out\n"
        "\n"
        "def kinematic_limit(m,s):\n"
        "    \"\"\"Conservative sampled extent of the closed-connected TAB-driven branch.\n"
        "    Independent of collisions; no assembly-branch switching or exact singularity claim.\n"
        "    The existing inverse solver samples AB in increments of 0.25 degrees.\n"
        "    \"\"\"\n"
        "    branches=m.tab_branches(); details={}\n"
        "    for sign in (-1,1):\n"
        "        branch=branches.get(sign);key='CCW' if sign>0 else 'CW'\n"
        "        if branch is None:\n"
        "            details[key]=dict(reach=0.,input_angle=None,reason='No invertible branch from closed');continue\n"
        "        tab,crank=branch;extent=min(180.,abs(float(tab[-1])));angle=float(crank[-1])\n"
        "        if extent>=180.-1e-8:reason='180° solver horizon; limit not established beyond this'\n"
        "        elif abs(angle)>=360.-1e-8:reason='360° input search horizon'\n"
        "        else:\n"
        "            next_pose=m.solve(angle+math.copysign(.25,angle))\n"
        "            reason='Closure limit near next input sample' if next_pose is None else 'TAB rotation reversal or inverse-branch limit near next sample'\n"
        "        details[key]=dict(reach=extent,input_angle=angle,reason=reason)\n"
        "    active=[]\n"
        "    if float(s.get('lo',0.))<0:active.append('CW')\n"
        "    if float(s.get('hi',0.))>0:active.append('CCW')\n"
        "    if not active:active=['CCW' if s.get('v19',{}).get('direction',1)>0 else 'CW']\n"
        "    reach=min(details[k]['reach'] for k in active)\n"
        "    return dict(reach=reach,branches=details,active=active,margin=reach-float(s.get('target',0.)))\n"
        "\n"
        "\n"
        "def limit_text(info):\n"
        "    lines=['Last verified reachable TAB angle (kinematic only):']\n"
        "    for k,v in info['branches'].items():\n"
        "        lines.append(f\"{k}: {v['reach']:.2f}° — {v['reason']}\")\n"
        "    lines.append(f\"Selected opening range: {info['reach']:.2f}°; margin to target: {info['margin']:+.2f}°.\")\n"
        "    lines.append('This is a sampled conservative reach, not the exact singular angle or collision-free opening. A closure limit or TAB-angle reversal can stop the branch; a classical Grashof change point is a special all-collinear configuration.')\n"
        "    return '\\n'.join(lines)\n"
        "\n"
        "\n"
        "def goal_checks(r,c):\n"
        "    out=[]\n"
        "    for key,limit in goal_config(c).items():\n"
        "        name,op,section,field,_,unit=GOALS[key];value=(r.get(section,{}) if section else r).get(field)\n"
        "        if key=='seam':\n"
        "            value=min(value.values()) if isinstance(value,dict) and all(k in value for k in ('1','5','10')) else None\n"
        "        try:valid=value is not None and math.isfinite(float(value))\n"
        "        except (TypeError,ValueError):valid=False\n"
        "        passed=valid and (float(value)>=limit-1e-7 if op=='min' else float(value)<=limit+1e-7)\n"
        "        out.append(dict(goal=key,label=name,op=op,limit=limit,value=float(value) if valid else None,unit=unit,passed=bool(passed)))\n"
        "    return out\n"
        "\n"
        "_old_evaluate=core.Engine19.evaluate\n"
        "_old_feasible=core.full_range_feasible\n"
        "_old_score=core.score19\n"
        "\n"
        "def score(r,c):\n"
        "    if r.get('settings',{}).get('goal_rule')!=VERSION:return _old_score(r,c)\n"
        "    cfg=copy.deepcopy(c);weights=list(cfg['weights'])\n"
        "    for i,key in enumerate(list(GOALS)[:8]):\n"
        "        if key in goal_config(cfg):weights[i]=0.\n"
        "    cfg['weights']=weights\n"
        "    return _old_score(r,cfg) if sum(weights)>0 else 0.\n"
        "\n"
        "def feasible(r):\n"
        "    return _old_feasible(r) and not r.get('goal_constraint_failed',False) and not r.get('batch_error')\n"
        "\n"
        "def evaluate(self,m,s):\n"
        "    r=_old_evaluate(self,m,s)\n"
        "    if s.get('goal_rule')!=VERSION:return r\n"
        "    r['kinematic_limit']=kinematic_limit(m,r['settings']);checks=goal_checks(r,r['settings']['v19']);r['goal_checks']=checks\n"
        "    fails=[f'{x[\"label\"]}: {x[\"value\"] if x[\"value\"] is not None else \"unavailable\"} {x[\"unit\"]}; requires {\"≥\" if x[\"op\"]==\"min\" else \"≤\"} {x[\"limit\"]:g} {x[\"unit\"]}' for x in checks if not x['passed']]\n"
        "    r['goal_constraint_failed']=bool(fails);r['extra_constraints']=list(r.get('extra_constraints',[]))+fails;r['extra_constraint_failed']=bool(r['extra_constraints']);r['full_range_feasible']=feasible(r)\n"
        "    penalty=sum(20. if x['value'] is None else min(20.,10.*abs(x['value']-x['limit'])/max(1.,abs(x['limit']))) for x in checks if not x['passed'])\n"
        "    r['score19']=max(0.,r['score19']-penalty)\n"
        "    return r\n"
        "\n"
        "core.score19=score;core.Engine19.evaluate=evaluate;core.full_range_feasible=feasible\n"
        "\n"
        "\n"
        "def angle_point(point,anchor,angle,relative=True):\n"
        "    p=np.asarray(point,float);a=np.asarray(anchor,float);delta=p-a;radius=float(np.linalg.norm(delta));angle=float(angle)\n"
        "    if not np.isfinite(p).all() or not np.isfinite(a).all() or not math.isfinite(angle) or radius<=core.EPS:raise ValueError('Use distinct points and a finite angle.')\n"
        "    theta=math.radians(angle)+(math.atan2(delta[1],delta[0]) if relative else 0.)\n"
        "    return (a+radius*np.array([math.cos(theta),math.sin(theta)])).tolist()\n"
        "\n"
        "\n"
        "def complete_metrics(d,default_settings):\n"
        "    \"\"\"Readable legacy rows without inventing metrics. Preserve existing fields.\"\"\"\n"
        "    r=d.get('metrics')\n"
        "    if not isinstance(r,dict):r={};d['metrics']=r\n"
        "    if not isinstance(r.get('settings'),dict):r['settings']={}\n"
        "    saved=r['settings'];r['settings']={**copy.deepcopy(default_settings),**saved}\n"
        "    if not isinstance(r.get('best'),dict):r['best']={}\n"
        "    for k,v in dict(safe=0.,clear=None,quality=None,first=None,stopped=True,safe_input=0.,reach=0.,rot=0.).items():r['best'].setdefault(k,v)\n"
        "    for k,v in dict(hits=0,total=0,branches=[],marks=[],pair_minima={},global_clear=None,global_clear_pair=None,max_rot=0.,clearance_margin=None).items():r.setdefault(k,v)\n"
        "    d.setdefault('signature','UNSCANNED');return r\n"
        "\n"
        "\n"
        "def scan_saved(d,current,snapshot,all_curves,geom_hash,planes,pairs):\n"
        "    \"\"\"Evaluate a frozen saved snapshot; never restore it into the running UI.\"\"\"\n"
        "    d=copy.deepcopy(d);mode=d['mode'];m=core.Mechanism(mode,d['points']);saved_snapshot=d.get('geometry_snapshot');p=saved_snapshot or snapshot\n"
        "    if p.get('geometry_hash')!=geom_hash or p.get('scale')!=core.SCALE:raise ValueError('Different geometry CSV or scale.')\n"
        "    assignments=p['assignments'];deleted=set(p.get('deleted',[]))\n"
        "    if set(assignments)!=set(all_curves) or not deleted<=set(all_curves) or any(v not in core.COLORS for v in assignments.values()):raise ValueError('Saved curve IDs or classifications are invalid.')\n"
        "    source=SimpleNamespace(curves={k:v for k,v in all_curves.items() if k not in deleted},assignment=assignments,collision_cache=None)\n"
        "    geo=core.App.collision_geometry(source)\n"
        "    if not {'TAB','BAB'}<=set(geo):raise ValueError('Classify TAB and BAB in saved geometry first.')\n"
        "    stored=(d.get('metrics') or {}).get('settings',{}) or {};s={**copy.deepcopy(current),**copy.deepcopy(stored)}\n"
        "    cfg=core.upgrade32(stored.get('v19'),base=current['v19']);cfg=core.upgrade32(p.get('v19_requirements') if saved_snapshot else None,base=cfg)\n"
        "    cfg.update(prev.candidate_config(d));cfg['goal_constraints']=goal_config({**(stored.get('v19') or {}),**((p.get('v19_requirements') or {}) if saved_snapshot else {})})\n"
        "    # Keep saved setup/geometry, use current release's validation rules. Fine scan.\n"
        "    s.update(v19=cfg,mode19=mode,planes=core.normalized_planes(mode,stored.get('planes',planes[mode])),pair_clearances=core.normalize_clearances(mode,stored.get('pair_clearances',pairs[mode])),boundary=p.get('boundary') if p.get('restrict') else None,exclusion=p.get('exclusion') if p.get('restrict_exclusion') else None,release_rule=prev.RULE,opening_path_rule=prev.prev.PATH_RULE,goal_rule=VERSION,auto_upward_direction=False,step=min(.5,float(s.get('step',.5))))\n"
        "    sig=hashlib.sha256(json.dumps([geom_hash,core.SCALE,assignments,sorted(deleted)],sort_keys=True).encode()).hexdigest()\n"
        "    s['closed_groups']=list(p.get('closed_groups',[])) if p.get('closed_signature')==sig else []\n"
        "    r=core.Engine19(geo).evaluate(m,s)\n"
        "    r['batch_geometry_source']='saved snapshot' if saved_snapshot else 'current geometry fallback';d['metrics']=r;d['signature']=sig;return d\n"
        "\n"
        "\n"
        "class ViewerV38(prev.ViewerV36):\n"
        "    def __init__(self,root,folder=None):\n"
        "        self._batch_cancel=None;self._allow_input=False\n"
        "        super().__init__(root,folder);prev.prev.previous.VERSION=VERSION\n"
        "        self.c19['goal_constraints']=goal_config(self.c19)\n"
        "        root.title('Blue Sky Solar | TAB hinge V32.8 — optimizer workflow')\n"
        "        self.tabs.add(self.opt_id,text='6 Optimize');self.tabs.tab(self.opt_id,state='normal')\n"
        "        f=ttk.Frame(self.opt_tab,padding=(4,3));children=self.opt_tab.winfo_children();f.pack(fill='x',before=children[0] if children else None)\n"
        "        ttk.Label(f,text='Search workflow',font=('Segoe UI',11,'bold')).pack(anchor='w')\n"
        "        row=self.row(f)\n"
        "        for label,fn in [('1 Rough search',self.rough_search),('2 Refine',lambda:self.local_stage(False)),('3 Fine polish',lambda:self.local_stage(True))]:ttk.Button(row,text=label,command=fn).pack(side='left',padx=2)\n"
        "        row=self.row(f);ttk.Button(row,text='Goals / constraints',command=self.goal_window).pack(side='left');ttk.Button(row,text='Limits / search settings',command=self.options6).pack(side='left',padx=3)\n"
        "        row=self.row(f);ttk.Button(row,text='How it works',command=self.optimizer_help).pack(side='left');ttk.Button(row,text='Cancel local search',command=self.cancel_compact).pack(side='left',padx=3)\n"
        "        ttk.Label(f,text='Rough → load a verified result → refine → fine polish',wraplength=405).pack(anchor='w')\n"
        "        row=self.row(self.mech);ttk.Button(row,text='Rotate joint about pivot…',command=self.point_angle).pack(side='left')\n"
        "        row=self.row(self.library);ttk.Button(row,text='Scan everything',command=self.scan_everything).pack(side='left');ttk.Button(row,text='Cancel batch',command=self.cancel_batch).pack(side='left',padx=4)\n"
        "        row=self.row(self.analysis);ttk.Button(row,text='Change point / lock-out angle',command=self.show_kinematic_limit).pack(side='left')\n"
        "        row=self.row(self.opt_tab);ttk.Button(row,text='Change point / lock-out angle',command=self.show_kinematic_limit).pack(side='left')\n"
        "        self.update_library();self.status.set('V32.8 | Optimize tab • batch scan • kinematic limit')\n"
        "    def settings(self):\n"
        "        s=super().settings();s['goal_rule']=VERSION;s['v19']['goal_constraints']=goal_config(s['v19']);return s\n"
        "    def tab_changed(self,*args):\n"
        "        super().tab_changed(*args)\n"
        "        if hasattr(self,'opt_id') and self.tabs.tab(self.opt_id,'state')=='hidden':\n"
        "            self.tabs.add(self.opt_id,text='6 Optimize',state='normal')\n"
        "    def update_guide(self):\n"
        "        super().update_guide()\n"
        "        if hasattr(self,'opt_id') and self.tabs.select()==self.opt_id and hasattr(self,'guide_title'):\n"
        "            self.guide_title.set('Optimize the mechanism');self.guide_text.set('Set limits, search broadly, then refine a verified candidate.');self.next_btn.configure(state='disabled')\n"
        "    def validate_region(self,points,settings=None):\n"
        "        # UI placement is intentionally permissive; Engine19 is never bypassed.\n"
        "        if settings is None:return\n"
        "        return super().validate_region(points,settings)\n"
        "    def install_mechanism(self,m,repair_joint=None):\n"
        "        result=super().install_mechanism(m,repair_joint)\n"
        "        try:core.Engine19(self.collision_geometry()).validate_region(m.p,dict(self.settings(),mode19=m.mode))\n"
        "        except (ValueError,KeyError,TypeError) as e:self.status.set('Geometry loaded as an unverified seed — mounting/length check: '+str(e))\n"
        "        return result\n"
        "    def load_design(self):\n"
        "        i=self.chosen()\n"
        "        if i is None:return super().load_design()\n"
        "        d=self.designs[i];p=d.get('geometry_snapshot') or {};stored=(d.get('metrics') or {}).get('settings') or {}\n"
        "        goals=goal_config({**(stored.get('v19') or {}),**(p.get('v19_requirements') or {})})\n"
        "        def load():\n"
        "            super(ViewerV38,self).load_design()\n"
        "            if self._candidate_load_ok:\n"
        "                self.c19['goal_constraints']=goals;self.save_state();self.refresh()\n"
        "        return self.history_action('load candidate',load)\n"
        "    def update_library(self):\n"
        "        # Legacy metrics may have holes; display placeholders rather than crash.\n"
        "        if not hasattr(self,'table'):return\n"
        "        try:s=self.settings_safe() or {}\n"
        "        except (AttributeError,TypeError,KeyError):s={}\n"
        "        for d in self.designs:complete_metrics(d,s)\n"
        "        self.table.delete(*self.table.get_children());sig=self.signature()\n"
        "        def fmt(v):return '—' if v is None else f'{v:.1f}' if isinstance(v,(int,float)) else str(v)\n"
        "        for i,d in enumerate(self.designs):\n"
        "            r=d['metrics'];b=r['best'];known=bool(r.get('total')) and not r.get('batch_error');same=d.get('signature')==sig and {k:v for k,v in r['settings'].items() if k!='step'}=={k:v for k,v in s.items() if k!='step'}\n"
        "            flag=('YES ' if d.get('shortlist') else '')+('ERROR' if r.get('batch_error') else 'UNSCANNED' if not known else ('PASS' if feasible(r) else 'FAIL')+(' *' if not same else ''))\n"
        "            try:ratio=self.ratio_string(core.Mechanism(d['mode'],d['points']))\n"
        "            except (ValueError,KeyError,TypeError):ratio='Invalid geometry'\n"
        "            self.table.insert('','end',iid=str(i),values=(d.get('name','Unnamed'),d.get('mode','?'),fmt(b.get('safe')) if known else '—',fmt(b.get('clear')) if known else '—',fmt(b.get('quality')) if known else '—',r.get('hits') if known else '—',flag,ratio))\n"
        "    def design_selected(self,event=None):\n"
        "        i=self.chosen()\n"
        "        if i is None:return\n"
        "        r=self.designs[i]['metrics']\n"
        "        if r.get('batch_error') or not r.get('total'):return self.guidance.set(r.get('batch_error','No complete scan. Use Scan everything.'))\n"
        "        try:return super().design_selected(event)\n"
        "        except (KeyError,TypeError,ValueError):self.guidance.set('Stored results incomplete. Use Scan everything.')\n"
        "    def scan_text(self,r):\n"
        "        text=super().scan_text(r)\n"
        "        if r and r.get('goal_checks'):\n"
        "            text+='\\nGoal constraints: '+ '; '.join(f\"{x['label']} {'PASS' if x['passed'] else 'FAIL'} ({x['value'] if x['value'] is not None else 'unavailable'} {x['unit']}; {'≥' if x['op']=='min' else '≤'} {x['limit']:g})\" for x in r['goal_checks'])\n"
        "        if r and r.get('kinematic_limit'):text+='\\n'+limit_text(r['kinematic_limit'])\n"
        "        return text\n"
        "    def show_kinematic_limit(self):\n"
        "        if self.mechanism is None:return self.status.set('Load a mechanism first.')\n"
        "        try:self.text_window('Change point / lock-out angle',limit_text(kinematic_limit(self.mechanism,self.settings())))\n"
        "        except (ValueError,KeyError,TypeError) as e:messagebox.showerror('Kinematic limit',str(e),parent=self.root)\n"
        "    def point_angle(self):\n"
        "        if self.mechanism is None:return self.status.set('Load a mechanism first.')\n"
        "        m=self.mechanism;keys=list(m.p);w=tk.Toplevel(self.root);w.title('Rotate joint about pivot');w.transient(self.root)\n"
        "        point=tk.StringVar(value=self.selected_joint.get() if self.selected_joint.get() in keys else keys[0]);anchor=tk.StringVar(value=next(k for k in keys if k!=point.get()));ang=tk.StringVar(value='5');relative=tk.BooleanVar(value=True)\n"
        "        for label,v in [('Move joint',point),('Rotate about joint',anchor)]:\n"
        "            f=self.row(w);ttk.Label(f,text=label,width=20).pack(side='left');ttk.Combobox(f,textvariable=v,values=keys,state='readonly',width=6).pack(side='left')\n"
        "        f=self.row(w);ttk.Label(f,text='Angle (degrees)',width=20).pack(side='left');ttk.Entry(f,textvariable=ang,width=10).pack(side='left');ttk.Checkbutton(w,text='Relative rotation (off = absolute bearing from +Y)',variable=relative).pack(anchor='w');ttk.Label(w,text='Positive angle rotates toward +Z; pivot spacing stays constant.').pack(anchor='w')\n"
        "        def apply():\n"
        "            try:\n"
        "                if self.mechanism is not m:raise ValueError('Mechanism changed; reopen editor.')\n"
        "                k,a=point.get(),anchor.get();p=m.serial();v=angle_point(core.vehicle(p[k],self.c19),core.vehicle(p[a],self.c19),float(ang.get()),relative.get());p[k]=core.drawing(v,self.c19).tolist();self.install_mechanism(core.Mechanism(m.mode,p),repair_joint=k);self.save_state();w.destroy()\n"
        "            except (ValueError,KeyError,TypeError) as e:messagebox.showerror('Point angle',str(e),parent=w)\n"
        "        ttk.Button(w,text='Apply angle',command=apply).pack(pady=5)\n"
        "    def goal_window(self):\n"
        "        w=tk.Toplevel(self.root);w.title('Goals and hard constraints');w.transient(self.root);cfg=goal_config(self.c19);fields={}\n"
        "        ttk.Label(w,text='Checked = hard requirement. Other goals are weighted; lock-out is constraint only.').pack(anchor='w',padx=6)\n"
        "        for key,(label,op,_,__,default,unit) in GOALS.items():\n"
        "            f=self.row(w);enabled=tk.BooleanVar(value=key in cfg);v=tk.StringVar(value=str(cfg.get(key,default)));ttk.Checkbutton(f,text=label,variable=enabled,width=35).pack(side='left');ttk.Label(f,text='≥' if op=='min' else '≤').pack(side='left');ttk.Entry(f,textvariable=v,width=10).pack(side='left');ttk.Label(f,text=unit).pack(side='left');fields[key]=(enabled,v)\n"
        "        def apply():\n"
        "            try:\n"
        "                goals=goal_config({'goal_constraints':{k:v.get() for k,(b,v) in fields.items() if b.get()}})\n"
        "                def save():self.c19['goal_constraints']=goals;self.changed19()\n"
        "                self.history_action('goal constraints',save);w.destroy()\n"
        "            except (ValueError,TypeError) as e:messagebox.showerror('Invalid goal',str(e),parent=w)\n"
        "        ttk.Button(w,text='Apply',command=apply).pack(pady=5)\n"
        "    def optimizer_help(self):\n"
        "        self.text_window('Optimizer workflow','1. Rough search: differential evolution samples joint coordinates across selected topology mounting regions; 2° screening, top leaders verified at 0.5° or finer.\\n2. Load a verified result, or manually place a rough seed. Refine: local proportional scaling, individual and combined perturbations, multiple centres; 10 mm initial step.\\n3. Fine polish: same local search with 2 mm initial step and larger budget.\\nHard constraints reject infeasible candidates. Weighted global objectives are normalized; constrained goals are removed from the weighted score. Local compact search minimizes material length, using score as a tie breaker. Near misses are advice only. Missing constraint metrics fail; scan sampling is not continuous verification. Coordinate locks apply to the active topology. No guarantee of a global optimum.')\n"
        "    def busy(self):return self._batch_cancel is not None or self._local_cancel is not None or self._opt is not None or self._refine_cancel is not None\n"
        "    def rough_search(self):\n"
        "        if self.busy():return self.status.set('Another operation is active.')\n"
        "        return self.start_opt()\n"
        "    def local_stage(self,fine):\n"
        "        if self.busy():return self.status.set('Another operation is active.')\n"
        "        if self.mechanism is None:return self.status.set('Load a mechanism or rough result first.')\n"
        "        step=2. if fine else 10.;budget=max(int(self.c19.get('compact_budget',64)),96 if fine else 48)\n"
        "        if not messagebox.askyesno('Fine polish' if fine else 'Refine',f'Use {step:g} mm initial step and {budget} trials? Other limits and locks remain unchanged.',parent=self.root):return\n"
        "        self.c19.update(compact_step=step,compact_budget=budget);return self.start_compact()\n"
        "    def refine(self):\n"
        "        if self._batch_cancel is not None:return self.status.set('Cancel batch scan first.')\n"
        "        return super().refine()\n"
        "    def start_opt(self):\n"
        "        if self._batch_cancel is not None:return self.status.set('Cancel batch scan first.')\n"
        "        return super().start_opt()\n"
        "    def start_compact(self):\n"
        "        if self._batch_cancel is not None:return self.status.set('Cancel batch scan first.')\n"
        "        return super().start_compact()\n"
        "    def scan_everything(self):\n"
        "        if self.busy():return self.status.set('Another operation is active.')\n"
        "        if not self.designs:return self.status.set('No saved designs.')\n"
        "        if not messagebox.askyesno('Scan everything','Rescan all saved mechanisms with their own saved geometry and settings, using current validation rules and ≤0.5° steps? Original library will be backed up. Active mechanism will not change.',parent=self.root):return\n"
        "        try:\n"
        "            initial=copy.deepcopy(self.designs);s=copy.deepcopy(self.settings());p=self.snapshot();curves=copy.deepcopy(self.all_curves);h=self.geometry_hash;planes={m:self.active_planes(m) for m in core.JOINTS};pairs={m:self.active_pair_clearances(m) for m in core.JOINTS}\n"
        "        except Exception as e:return messagebox.showerror('Batch scan',str(e),parent=self.root)\n"
        "        cancel=threading.Event();self._batch_cancel=cancel;q=queue.Queue();self.status.set('Batch scan started…')\n"
        "        def worker():\n"
        "            updated=[]\n"
        "            for i,d in enumerate(initial):\n"
        "                if cancel.is_set():break\n"
        "                try:out=scan_saved(d,s,p,curves,h,planes,pairs)\n"
        "                except Exception as e:\n"
        "                    out=copy.deepcopy(d);r=complete_metrics(out,s);r['batch_error']=str(e);r['full_range_feasible']=False;out['signature']='BATCH_RESCAN_FAILED'\n"
        "                updated.append(out);q.put(('progress',i+1))\n"
        "            q.put(('done',updated))\n"
        "        def poll():\n"
        "            try:\n"
        "                while True:\n"
        "                    kind,val=q.get_nowait()\n"
        "                    if kind=='progress':self.status.set(f'Scanning saved designs {val}/{len(initial)}');continue\n"
        "                    self._batch_cancel=None\n"
        "                    if cancel.is_set():return self.status.set('Batch cancelled; library unchanged.')\n"
        "                    if self.designs!=initial:return self.status.set('Library changed during batch; results discarded.')\n"
        "                    backup=self.designfile.with_name(self.designfile.stem+'_before_batch_'+datetime.now().strftime('%Y%m%d_%H%M%S_%f')+'.json');self.write_json(backup,{'designs':initial});self.write_json(self.designfile,{'designs':val});self.designs=val;self.update_library();errors=sum(bool(d['metrics'].get('batch_error')) for d in val);passed=sum(feasible(d['metrics']) for d in val);self.status.set(f'Batch complete: {passed} pass, {len(val)-passed-errors} fail, {errors} errors. Backup saved.');self.text_window('Batch scan summary','\\n'.join(f'{d.get(\"name\")}: '+(d['metrics'].get('batch_error') or ('PASS' if feasible(d['metrics']) else 'FAIL')+' | '+d['metrics'].get('batch_geometry_source','')) for d in val));return\n"
        "            except queue.Empty:self.root.after(100,poll)\n"
        "            except Exception as e:self._batch_cancel=None;messagebox.showerror('Batch scan',str(e),parent=self.root)\n"
        "        threading.Thread(target=worker,daemon=True).start();self.root.after(100,poll)\n"
        "    def cancel_batch(self):\n"
        "        if self._batch_cancel:self._batch_cancel.set();self.status.set('Cancelling batch after current scan…')\n"
        "    def close_viewer(self):\n"
        "        self.cancel_batch();super().close_viewer()\n"
        "    def import_shared_project(self):\n"
        "        # Parent launches its own module. Keep imported projects on this release.\n"
        "        archive=filedialog.askopenfilename(parent=self.root,filetypes=[('Project ZIP','*.zip')]);\n"
        "        if not archive:return\n"
        "        parent=filedialog.askdirectory(parent=self.root,title='Choose parent folder for imported project')\n"
        "        if not parent:return\n"
        "        from tkinter import simpledialog\n"
        "        name=simpledialog.askstring('New project','New folder name',initialvalue='TAB_Hinge_Imported_'+datetime.now().strftime('%Y%m%d_%H%M%S'),parent=self.root)\n"
        "        if not name:return\n"
        "        try:\n"
        "            if Path(name).name!=name or name in ('.','..') or '\\\\' in name or ':' in name:raise ValueError('Enter a simple new folder name.')\n"
        "            dest=prev.prev.previous.import_project(archive,Path(parent)/name);subprocess.Popen([sys.executable,str(Path(__file__).resolve()),'--project',str(dest)]);self.status.set('Imported project opened separately: '+str(dest))\n"
        "        except Exception as e:messagebox.showerror('Import failed',str(e),parent=self.root)\n"
        "\n"
        "def resolve_project(root, requested):\n"
        "    \"\"\"Never move or copy data implicitly. The selected folder owns all saves.\"\"\"\n"
        "    folder=Path(requested).expanduser().resolve()\n"
        "    if (folder/'TAB_Hinge_Section.csv').is_file():return folder\n"
        "    if (folder.parent/'TAB_Hinge_Section.csv').is_file():\n"
        "        answer=messagebox.askyesnocancel('Project geometry missing',f'No TAB_Hinge_Section.csv in:\\n{folder}\\n\\nOpen the existing project in the parent folder instead?\\n{folder.parent}',parent=root)\n"
        "        if answer is None:return None\n"
        "        if answer:return folder.parent\n"
        "    while True:\n"
        "        chosen=filedialog.askdirectory(parent=root,title='Select existing TAB Hinge project folder containing TAB_Hinge_Section.csv',initialdir=str(folder if folder.is_dir() else folder.parent),mustexist=True)\n"
        "        if not chosen:return None\n"
        "        folder=Path(chosen).resolve()\n"
        "        if (folder/'TAB_Hinge_Section.csv').is_file():return folder\n"
        "        messagebox.showerror('Geometry CSV missing','Select the folder containing TAB_Hinge_Section.csv and your saved JSON files.',parent=root)\n"
        "\n"
        "\n"
        "if __name__=='__main__':\n"
        "    parser=argparse.ArgumentParser();parser.add_argument('--project',type=Path,default=Path(__file__).resolve().parent);args=parser.parse_args();root=tk.Tk();root.withdraw()\n"
        "    folder=resolve_project(root,args.project)\n"
        "    if folder is None:root.destroy();raise SystemExit(0)\n"
        "    root.deiconify()\n"
        "    try:app=ViewerV38(root,folder)\n"
        "    except Exception as e:messagebox.showerror('Viewer startup failed',str(e),parent=root);root.destroy();raise\n"
        "    root.mainloop()\n"
    ),
}

_loaded_stage = None
_loaded_module = None


def load_release(stage=8):
    """Load the embedded engine layers once, in order, into isolated namespaces.

    Stage selection exists for isolated historical regression tests. Normal
    application execution always loads stage 8; stage 7 is a sibling of 8.
    """
    global _loaded_stage, _loaded_module
    if stage not in _SOURCES:
        raise ValueError('Unknown embedded stage')
    if _loaded_stage is not None:
        if stage != _loaded_stage:
            raise RuntimeError('Run different regression stages in separate processes.')
        return _loaded_module
    stages = list(range(3, min(stage, 6) + 1))
    if stage > 6:
        stages.append(stage)
    modules = {}
    old = {}
    try:
        for version in stages:
            name = f'TAB_Hinge_Viewer_V32_{version}'
            source = _SOURCES[version]
            module = types.ModuleType(name)
            module.__file__ = str(Path(__file__).resolve())
            module.__package__ = ''
            virtual = f'{module.__file__}::<V32.{version}>'
            linecache.cache[virtual] = (len(source), None, source.splitlines(True), virtual)
            old[name] = sys.modules.get(name)
            sys.modules[name] = module
            modules[version] = module
            exec(compile(source, virtual, 'exec'), module.__dict__)
    except BaseException:
        for name, previous in old.items():
            if previous is None:
                sys.modules.pop(name, None)
            else:
                sys.modules[name] = previous
        raise
    _loaded_stage, _loaded_module = stage, modules[stage]
    return _loaded_module


GRAPH_CSV = 'TAB_Hinge_Force_Transmission.csv'


def graph_data(core, m, c, com, tip, end, weight_n, step=.5):
    """Lift force and transmission angle along the closed-connected TAB branch.

    com, tip: closed-pose drawing coordinates (TAB centre of mass and hand point).
    weight_n: TAB weight carried by this hinge [N].
    Force is quasi-static virtual work, F = W * dZ_com / ds_tip, applied at the
    hand point along its direction of travel. Positive = push to open; negative =
    the TAB is past over-centre and must be held back. Friction, springs, inertia
    and link mass are ignored.
    """
    end = float(end)
    sign = 1. if end >= 0 else -1.
    n = max(2, int(math.ceil(abs(end) / float(step))))
    poses = []
    for i in range(n + 1):
        a = sign * abs(end) * i / n
        solved = m.solve_tab(a)
        if solved is None:
            break
        poses.append((a, float(solved[0]), solved[1]))
    com = core.np.asarray(com, float)
    tip = core.np.asarray(tip, float)
    z = [float(core.vehicle(p[0] @ com + p[1], c)[1]) for _, _, p in poses]
    hand = [core.vehicle(p[0] @ tip + p[1], c) for _, _, p in poses]
    rows = []
    for i, (a, crank, pose) in enumerate(poses):
        lo, hi = max(0, i - 1), min(len(poses) - 1, i + 1)
        force = None
        if hi > lo:
            ds = float(core.np.linalg.norm(hand[hi] - hand[lo]))
            if ds > 1e-9:
                force = weight_n * (z[hi] - z[lo]) / ds
        R, T, rot, j, q = pose
        loops = []
        if all(k in j for k in 'BCD'):
            loops.append(float(core.Mechanism.quality(j['B'], j['C'], j['D'])))
        if m.mode == 'Watt I' and all(k in j for k in 'EFG'):
            loops.append(float(core.Mechanism.quality(j['E'], j['G'], j['F'])))
        elif m.mode != '4-bar' and all(k in j for k in 'EFG'):
            loops.append(float(core.Mechanism.quality(j['E'], j['F'], j['G'])))
        worst = float(q) if q is not None else (min(loops) if loops else None)
        rows.append(dict(angle=abs(a), tab=a, input=crank, force=force, transmission=worst,
                         loops=loops, com_z=z[i], hand=[float(v) for v in hand[i]]))
    return rows


def graph_summary(rows, hinges):
    if not rows:
        return 'No reachable poses on the closed-connected branch.'
    forces = [(r['angle'], r['force']) for r in rows if r['force'] is not None]
    trans = [(r['angle'], r['transmission']) for r in rows if r['transmission'] is not None]
    parts = [f"Reaches {rows[-1]['angle']:.1f}°"]
    if forces:
        a, f = max(forces, key=lambda x: abs(x[1]))
        parts.append(f'max lift force {abs(f):.0f} N per hinge at {a:.0f}° ({abs(f) * hinges:.0f} N total)')
        over = next((a for a, f in forces if f < 0), None)
        parts.append(f'over-centre at {over:.0f}°' if over is not None else 'no over-centre before the end')
    if trans:
        a, t = min(trans, key=lambda x: x[1])
        parts.append(f'worst transmission {t:.0f}° at {a:.0f}°' + (' (below 30°)' if t < 30 else ''))
    return ' | '.join(parts)


def add_graph_tools(app, Viewer):
    """Mix the force / transmission graph window into the standalone viewer."""
    tk, ttk, messagebox, core, np = app.tk, app.ttk, app.messagebox, app.core, app.np

    def graph_inputs(self):
        g = self._graph
        mass = float(g['mass'].get())
        hinges = int(float(g['hinges'].get()))
        if not math.isfinite(mass) or mass <= 0:
            raise ValueError('TAB mass must be a positive number of kg.')
        if hinges < 1:
            raise ValueError('Hinges must be 1 or more.')
        m = self.mechanism
        tab = [p for k, p in self.curves.items() if self.assignment.get(k) == 'TAB' and len(p) > 1]
        if not tab:
            raise ValueError('Assign the TAB curves first.')
        cy, cz = g['comy'].get().strip(), g['comz'].get().strip()
        if cy and cz:
            com = core.drawing([float(cy), float(cz)], self.c19)
            com_note = 'entered'
        else:
            mids, lens = [], []
            for p in tab:
                seg = np.linalg.norm(np.diff(p, axis=0), axis=1)
                mids.append((p[1:] + p[:-1]) / 2)
                lens.append(seg)
            mids, lens = np.vstack(mids), np.concatenate(lens)
            com = (mids * lens[:, None]).sum(axis=0) / max(lens.sum(), 1e-9)
            com_note = 'auto: centre of TAB skin'
        pts = self.tracking()
        ground = np.mean([m.p[k] for k in core.ground_joint_keys(m.mode)], axis=0)
        tip = max(pts, key=lambda p: abs(p[0] - ground[0])) if pts is not None else com
        s = self.settings_safe()
        end = (s['hi'] if s and s['hi'] else s['lo'] if s else 0.) or float(self.c19['direction']) * float(self.c19['target'])
        return mass, hinges, com, com_note, tip, end

    def motion_graphs(self):
        g = getattr(self, '_graph', None)
        if g is not None and g['win'].winfo_exists():
            g['win'].lift()
            return self.update_graphs(force=True)
        if self.mechanism is None:
            return self.status.set('Load or create a mechanism first.')
        from matplotlib.figure import Figure
        from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg, NavigationToolbar2Tk
        w = tk.Toplevel(self.root)
        w.title('Lift force and transmission angle vs TAB angle')
        w.geometry('860x760')
        try:
            default_mass = self.effort_vars[0].get().strip() or '25'
        except (AttributeError, IndexError):
            default_mass = '25'
        g = dict(win=w, key=None, rows=[], spans=[], mass=self.load_vars['mass'],
                 hinges=self.load_vars['hinges'], comy=self.load_vars['cy'], comz=self.load_vars['cz'],
                 summary=tk.StringVar(value=''), readout=tk.StringVar(value='Hover over a graph to read values; click to move the TAB there.'))
        self._graph = g
        f = ttk.Frame(w, padding=(8, 6))
        f.pack(fill='x')
        for label, var, width in [('TAB mass [kg]', g['mass'], 7), ('Hinges sharing the load', g['hinges'], 4),
                                  ('COM Y [mm]', g['comy'], 8), ('COM Z [mm]', g['comz'], 8)]:
            ttk.Label(f, text=label).pack(side='left')
            entry = ttk.Entry(f, textvariable=var, width=width, state='readonly')
            entry.pack(side='left', padx=(2, 10))
            entry.bind('<Return>', lambda e: self.update_graphs(force=True))
        f = ttk.Frame(w, padding=(8, 0))
        f.pack(fill='x')
        ttk.Button(f, text='Recalculate', command=lambda: self.update_graphs(force=True)).pack(side='left')
        ttk.Button(f, text='Edit mass / CG in Setup', command=self.open_load_setup).pack(side='left', padx=4)
        ttk.Button(f, text='Export CSV', command=self.export_graph_csv).pack(side='left', padx=4)
        ttk.Label(f, text='COM blank = centre of the TAB skin. Coordinates are vehicle Y, Z.').pack(side='left', padx=8)
        ttk.Label(w, textvariable=g['summary'], font=('Segoe UI', 10, 'bold'), wraplength=830, justify='left').pack(anchor='w', padx=8, pady=(6, 0))
        ttk.Label(w, textvariable=g['readout'], wraplength=830, justify='left').pack(anchor='w', padx=8)
        ttk.Label(w, text='Quasi-static estimate: TAB lifted by hand at its far wing tip, along the tip\'s path. '
                          'Ignores friction, springs, inertia and link mass. Red bands = sampled collision failures from the last fresh scan.',
                  wraplength=830, justify='left', foreground='#555555').pack(side='bottom', anchor='w', padx=8, pady=4)
        fig = Figure(figsize=(8.2, 6), dpi=100)
        ax1 = fig.add_subplot(211)
        ax2 = fig.add_subplot(212, sharex=ax1)
        fig.subplots_adjust(left=.09, right=.97, top=.95, bottom=.09, hspace=.42)
        canvas = FigureCanvasTkAgg(fig, master=w)
        toolbar = NavigationToolbar2Tk(canvas, w, pack_toolbar=False)
        toolbar.pack(side='bottom', fill='x')
        canvas.get_tk_widget().pack(fill='both', expand=True)
        g.update(fig=fig, ax1=ax1, ax2=ax2, canvas=canvas, toolbar=toolbar)
        canvas.mpl_connect('button_press_event', self._graph_click)
        canvas.mpl_connect('motion_notify_event', self._graph_hover)

        def close():
            self._graph = None
            w.destroy()
        w.protocol('WM_DELETE_WINDOW', close)
        self.update_graphs(force=True)

    def update_graphs(self, force=False):
        g = getattr(self, '_graph', None)
        if g is None:
            return
        if not g['win'].winfo_exists():
            self._graph = None
            return
        m = self.mechanism
        if m is None:
            g['summary'].set('Load or create a mechanism to plot.')
            return
        try:
            mass, hinges, com, com_note, tip, end = self.graph_inputs()
        except (ValueError, TypeError, KeyError) as e:
            g['summary'].set(str(e))
            return
        scan = self.scan_result if self.scan_result and self.scan_result.get('settings') == self.settings_safe() else None
        key = (m.mode, json.dumps(m.serial()), round(end, 6), mass, hinges, tuple(np.round(com, 6)), tuple(np.round(tip, 6)),
               json.dumps([self.c19.get('offset'), self.c19.get('signs')]), id(scan))
        if force or key != g['key']:
            g['key'] = key
            g['rows'] = graph_data(core, m, self.c19, com, tip, end, mass * 9.80665 / hinges)
            g['com_note'] = com_note
            self._draw_graphs(scan, hinges)
        self._graph_marker()

    def _draw_graphs(self, scan, hinges):
        g = self._graph
        rows = g['rows']
        ax1, ax2 = g['ax1'], g['ax2']
        ax1.clear()
        ax2.clear()
        g['summary'].set(graph_summary(rows, hinges) + f" | COM {g.get('com_note', '')}")
        if not rows:
            g['canvas'].draw_idle()
            return
        x = [r['angle'] for r in rows]
        f = [np.nan if r['force'] is None else r['force'] for r in rows]
        t = [np.nan if r['transmission'] is None else r['transmission'] for r in rows]
        top = max(x[-1], 1.)
        if scan is not None:
            bad = sorted({abs(a) for a, _, _ in scan.get('marks', [])})
            step = float(scan['settings'].get('step', 1.))
            spans = []
            for a in bad:
                if spans and a - spans[-1][1] <= step * 1.01:
                    spans[-1][1] = a
                else:
                    spans.append([a, a])
            for lo, hi in spans:
                for ax in (ax1, ax2):
                    ax.axvspan(max(0, lo - step / 2), hi + step / 2, color='#e4002b', alpha=.12, lw=0)
        ax1.plot(x, f, color='#1f4e79', lw=2)
        ax1.axhline(0, color='#888888', lw=1)
        ax1.set_ylabel('Lift force per hinge [N]')
        ax1.set_title('Lift force at the far wing tip (+ push, − hold back)', fontsize=10, loc='left')
        ax1.grid(alpha=.25)
        lo_f = np.nanmin(f) if np.isfinite(f).any() else 0
        if lo_f < 0:
            ax1.text(.01, .04, 'below 0: past over-centre, hold back', transform=ax1.transAxes, fontsize=8, color='#555555')
        ax2.plot(x, t, color='#111111', lw=2, label='worst joint')
        if rows[0]['loops'] and len(rows[0]['loops']) > 1:
            ax2.plot(x, [r['loops'][0] if len(r['loops']) > 0 else np.nan for r in rows], color='#2f6fd0', lw=1, ls='--', label='first loop (C)')
            ax2.plot(x, [r['loops'][1] if len(r['loops']) > 1 else np.nan for r in rows], color='#9b3fc4', lw=1, ls=':', label='second loop')
            ax2.legend(loc='upper right', fontsize=8, frameon=False)
        ax2.axhline(30, color='#e4002b', lw=1.2, ls='--')
        ax2.text(.01, 30 / 90 - .07, '30° minimum', transform=ax2.transAxes, fontsize=8, color='#555555')
        ax2.set_ylim(0, 90)
        ax2.set_yticks(range(0, 91, 15))
        ax2.set_ylabel('Transmission angle [°]')
        ax2.set_xlabel('TAB opening angle [°]')
        ax2.set_title('Transmission angle (90° best, near 0° jams)', fontsize=10, loc='left')
        ax2.grid(alpha=.25)
        ax1.set_xlim(0, top)
        g['vlines'] = [ax.axvline(0, color='#d98a00', lw=1.5) for ax in (ax1, ax2)]
        g['dots'] = [ax1.plot([], [], 'o', color='#d98a00', ms=7, mec='white')[0],
                     ax2.plot([], [], 'o', color='#d98a00', ms=7, mec='white')[0]]
        g['canvas'].draw_idle()

    def _graph_row(self, angle):
        rows = self._graph['rows']
        return min(rows, key=lambda r: abs(r['angle'] - angle)) if rows else None

    def _graph_marker(self):
        g = self._graph
        if not g.get('rows') or 'vlines' not in g:
            return
        a = abs(float(self.angle.get())) if self.drive.get() == 'Mechanism' else 0.
        r = self._graph_row(a)
        for line in g['vlines']:
            line.set_xdata([a, a])
        g['dots'][0].set_data([r['angle']], [np.nan if r['force'] is None else r['force']])
        g['dots'][1].set_data([r['angle']], [np.nan if r['transmission'] is None else r['transmission']])
        g['canvas'].draw_idle()

    def _graph_hover(self, e):
        g = getattr(self, '_graph', None)
        if g is None or e.inaxes not in (g['ax1'], g['ax2']) or e.xdata is None or not g['rows']:
            return
        r = self._graph_row(float(e.xdata))
        f = r['force']
        ftxt = 'n/a' if f is None else (f'{f:.0f} N push' if f >= 0 else f'{-f:.0f} N hold back')
        loops = ', '.join(f'{v:.0f}°' for v in r['loops'])
        g['readout'].set(f"TAB {r['angle']:.1f}° (input AB {r['input']:.1f}°): lift force {ftxt} per hinge | "
                         f"transmission {r['transmission']:.0f}°" + (f' (loops {loops})' if len(r['loops']) > 1 else '') +
                         ' — click to move the TAB here')

    def _graph_click(self, e):
        g = getattr(self, '_graph', None)
        if g is None or g['toolbar'].mode or e.inaxes not in (g['ax1'], g['ax2']) or e.xdata is None or not g['rows']:
            return
        sign = 1. if g['rows'][-1]['tab'] >= 0 else -1.
        a = sign * min(max(float(e.xdata), 0.), g['rows'][-1]['angle'])
        a = float(np.clip(a, *self.manual_limits))
        self.stop_play()
        self.edit.set(False)
        self.drive.set('Mechanism')
        self.angle.set(a)
        self.refresh()

    def export_graph_csv(self):
        g = getattr(self, '_graph', None)
        if g is None or not g['rows']:
            return self.status.set('Plot the graphs first.')
        path = self.folder / GRAPH_CSV
        try:
            with path.open('w', newline='', encoding='utf-8') as fh:
                out = csv.writer(fh)
                out.writerow(['TAB_angle_deg', 'Input_AB_deg', 'Lift_force_per_hinge_N', 'Worst_transmission_deg',
                              'Loop1_transmission_deg', 'Loop2_transmission_deg', 'COM_Z_mm', 'Hand_point_Y_mm', 'Hand_point_Z_mm'])
                for r in g['rows']:
                    loops = list(r['loops']) + [None, None]
                    out.writerow([round(r['tab'], 3), round(r['input'], 3), '' if r['force'] is None else round(r['force'], 2),
                                  '' if r['transmission'] is None else round(r['transmission'], 2),
                                  '' if loops[0] is None else round(loops[0], 2), '' if loops[1] is None else round(loops[1], 2),
                                  round(r['com_z'], 2), round(r['hand'][0], 2), round(r['hand'][1], 2)])
            self.status.set('Graph data exported: ' + str(path))
            if hasattr(self, 'refresh_files'):
                self.refresh_files()
        except OSError as exc:
            messagebox.showerror('Export failed', str(exc), parent=g['win'])

    def refresh(self, *a):
        super(Viewer, self).refresh(*a)
        if getattr(self, '_graph', None) is not None:
            try:
                self.update_graphs()
            except Exception as exc:  # never let the graph window break the main viewer
                try:
                    self._graph['summary'].set('Graph update failed: ' + str(exc))
                except Exception:
                    self._graph = None

    for fn in (graph_inputs, motion_graphs, update_graphs, _draw_graphs, _graph_row, _graph_marker,
               _graph_hover, _graph_click, export_graph_csv, refresh):
        setattr(Viewer, fn.__name__, fn)
    return Viewer


SHARE_FORMAT = 'tab-hinge-share'
SHARE_MAX_BYTES = 16 * 1024 * 1024
SCAN_UI_KEYS = ('lo', 'hi', 'step', 'target', 'threshold', 'link_half_width', 'obstacle_half_width',
                'joint_relief_radius', 'unassigned', 'seam')
KEEP_CALIBRATION = ('offset', 'signs', 'calibrated')


def _finite_pair(v):
    try:
        y, z = float(v[0]), float(v[1])
    except (TypeError, ValueError, IndexError, KeyError):
        raise ValueError('Point coordinates must be two numbers.')
    if len(v) != 2 or not (math.isfinite(y) and math.isfinite(z)):
        raise ValueError('Point coordinates must be two finite numbers.')
    return [y, z]


def parse_share(core, obj):
    """Normalise a share file, a candidate-library file or one shared candidate record.

    Returns (designs, setup, info). Each design has name, mode, points (+ space
    'vehicle' or 'drawing'), optional calibration, planes and pair_clearances.
    """
    if not isinstance(obj, dict):
        raise ValueError('Expected a JSON object.')
    designs, setup, info = [], None, {}
    if obj.get('format') == SHARE_FORMAT:
        if obj.get('schema') != 1:
            raise ValueError('Unsupported share-file version.')
        raw = obj.get('designs') or []
        setup = obj.get('setup') if isinstance(obj.get('setup'), dict) else None
        info = dict(source=str(obj.get('source', ''))[:120], geometry_hash=obj.get('geometry_hash'),
                    calibration=obj.get('calibration'))
        for d in raw:
            if not isinstance(d, dict):
                raise ValueError('Each design must be an object.')
            if isinstance(d.get('points_vehicle'), dict):
                pts, space = d['points_vehicle'], 'vehicle'
            elif isinstance(d.get('points_drawing'), dict):
                pts, space = d['points_drawing'], 'drawing'
            else:
                raise ValueError(f"Design {d.get('name', '?')!r} has no points.")
            designs.append(dict(name=d.get('name'), mode=d.get('mode'), points=pts, space=space,
                                drawing=d.get('points_drawing'), planes=d.get('planes'),
                                pair_clearances=d.get('pair_clearances'), note=str(d.get('note', ''))[:300]))
    elif isinstance(obj.get('designs'), list):  # TAB_Hinge_Designs_V32.json candidate library
        info = dict(source='candidate library file')
        for d in obj['designs']:
            if not isinstance(d, dict):
                continue
            snap = d.get('geometry_snapshot') or {}
            st = ((d.get('metrics') or {}).get('settings')) or {}
            designs.append(dict(name=d.get('name'), mode=d.get('mode'), points=d.get('points'), space='drawing',
                                drawing=d.get('points'), geometry_hash=snap.get('geometry_hash'),
                                calibration=(snap.get('v19_requirements') or st.get('v19') or None),
                                planes=st.get('planes'), pair_clearances=st.get('pair_clearances'), note='saved candidate'))
    elif obj.get('format') == 'tab-hinge-candidate' and isinstance(obj.get('candidate'), dict):
        d = obj['candidate']
        st = ((d.get('metrics') or {}).get('settings')) or {}
        info = dict(source='shared candidate record', geometry_hash=obj.get('geometry_hash'))
        designs.append(dict(name=d.get('name'), mode=d.get('mode'), points=d.get('points'), space='drawing',
                            drawing=d.get('points'), geometry_hash=obj.get('geometry_hash'), planes=st.get('planes'),
                            pair_clearances=st.get('pair_clearances'), note='shared candidate'))
    else:
        raise ValueError('Not a TAB hinge design/setup file.')
    if len(designs) > 500:
        raise ValueError('Too many designs in one file (max 500).')
    for d in designs:
        if d['mode'] == '6-bar':
            d['mode'] = 'Stephenson III'
        if not isinstance(d['name'], str) or not d['name'].strip() or len(d['name']) > 80:
            raise ValueError('Each design needs a name of 1–80 characters.')
        d['name'] = d['name'].strip()
        if d['mode'] not in core.JOINTS:
            raise ValueError(f"{d['name']}: unknown mechanism type {d['mode']!r}.")
        if not isinstance(d['points'], dict) or set(d['points']) != set(core.JOINTS[d['mode']]):
            raise ValueError(f"{d['name']}: needs exactly joints {', '.join(core.JOINTS[d['mode']])}.")
        d['points'] = {k: _finite_pair(v) for k, v in d['points'].items()}
    return designs, setup, info


def design_points(core, d, c19, geometry_hash, info=None):
    """Closed-pose drawing coordinates for this viewer's geometry and calibration."""
    info = info or {}
    same_geometry = (d.get('geometry_hash') or info.get('geometry_hash')) == geometry_hash
    if d.get('drawing') and same_geometry:
        return {k: _finite_pair(v) for k, v in d['drawing'].items()}
    if d['space'] == 'vehicle':
        return {k: [float(x) for x in core.drawing(v, c19)] for k, v in d['points'].items()}
    cal = d.get('calibration') or info.get('calibration')
    if isinstance(cal, dict) and 'offset' in cal and 'signs' in cal:
        return {k: [float(x) for x in core.drawing(core.vehicle(v, cal), c19)] for k, v in d['points'].items()}
    return dict(d['points'])


def add_share_tools(app, Viewer):
    """Share menu: export/import designs and setup between projects and people."""
    tk, ttk, messagebox, filedialog, core, np = app.tk, app.ttk, app.messagebox, app.filedialog, app.core, app.np
    from datetime import datetime

    def _design_entry(self, name, mode, points, planes=None, clearances=None, note=''):
        return dict(name=name, mode=mode,
                    points_vehicle={k: [round(float(x), 4) for x in core.vehicle(v, self.c19)] for k, v in points.items()},
                    points_drawing={k: [round(float(x), 6) for x in v] for k, v in points.items()},
                    planes=planes, pair_clearances=clearances, note=note)

    def current_setup(self):
        s = {k: getattr(self, k).get() for k in SCAN_UI_KEYS if hasattr(self, k)}
        return dict(requirements=copy.deepcopy(self.c19), scan_ui=s,
                    plane_assignments=copy.deepcopy(self.plane_assignments),
                    pair_clearances=copy.deepcopy(self.pair_clearances),
                    geometry_snapshot=self.snapshot())

    def share_export(self):
        items = []
        if self.mechanism is not None:
            m = self.mechanism
            items.append(('Current mechanism' + (f' ({self.active_design})' if self.active_design else ''),
                          lambda m=m: self._design_entry(self.name.get().strip() or 'Current mechanism', m.mode, m.serial(),
                                                         self.active_planes(m.mode), self.active_pair_clearances(m.mode),
                                                         'exported from the active mechanism')))
        for d in self.designs:
            st = ((d.get('metrics') or {}).get('settings')) or {}
            items.append((f"Candidate: {d['name']} ({d['mode']})",
                          lambda d=d, st=st: self._design_entry(d['name'], d['mode'], d['points'], st.get('planes'),
                                                                st.get('pair_clearances'), 'saved candidate')))
        w = tk.Toplevel(self.root)
        w.title('Export designs and setup')
        w.transient(self.root)
        ttk.Label(w, text='Tick what to put in the file. Anyone with the viewer can import it with Share ▸ Import.',
                  wraplength=460).pack(anchor='w', padx=8, pady=(8, 4))
        box = ttk.Frame(w)
        box.pack(fill='both', expand=True, padx=8)
        canvas = tk.Canvas(box, height=min(320, 26 * max(len(items), 1) + 8), highlightthickness=0)
        inner = ttk.Frame(canvas)
        sb = ttk.Scrollbar(box, orient='vertical', command=canvas.yview)
        canvas.configure(yscrollcommand=sb.set)
        canvas.create_window((0, 0), window=inner, anchor='nw')
        inner.bind('<Configure>', lambda e: canvas.configure(scrollregion=canvas.bbox('all')))
        canvas.pack(side='left', fill='both', expand=True)
        sb.pack(side='right', fill='y')
        picks = []
        for label, make in items:
            v = tk.BooleanVar(value=True)
            ttk.Checkbutton(inner, text=label, variable=v).pack(anchor='w')
            picks.append((v, make))
        if not items:
            ttk.Label(inner, text='No mechanism or saved candidates yet — you can still export the setup.').pack(anchor='w')
        inc = tk.BooleanVar(value=True)
        ttk.Checkbutton(w, text='Include setup: requirements, motion range, clearances, planes, curve groups',
                        variable=inc).pack(anchor='w', padx=8, pady=6)

        def go():
            try:
                designs = [make() for v, make in picks if v.get()]
                if not designs and not inc.get():
                    raise ValueError('Tick at least one design or the setup.')
                out = filedialog.asksaveasfilename(parent=w, defaultextension='.json', filetypes=[('TAB hinge share file', '*.json')],
                                                   initialfile='TAB_Hinge_Share_' + datetime.now().strftime('%Y%m%d_%H%M') + '.json')
                if not out:
                    return
                payload = dict(format=SHARE_FORMAT, schema=1, source='TAB hinge viewer V32.8', created=datetime.now().isoformat(timespec='seconds'),
                               units='mm', geometry_hash=self.geometry_hash,
                               calibration={k: copy.deepcopy(self.c19.get(k)) for k in KEEP_CALIBRATION},
                               designs=designs, setup=self.current_setup() if inc.get() else None)
                text = json.dumps(payload, indent=2, allow_nan=False)
                tmp = Path(out).with_suffix('.tmp')
                tmp.write_text(text, encoding='utf-8')
                os.replace(tmp, out)
                w.destroy()
                self.status.set(f'Exported {len(designs)} design(s)' + (' + setup' if inc.get() else '') + ': ' + out)
            except Exception as e:
                messagebox.showerror('Export failed', str(e), parent=w)
        f = ttk.Frame(w)
        f.pack(fill='x', padx=8, pady=8)
        ttk.Button(f, text='Export…', command=go).pack(side='right')
        ttk.Button(f, text='Cancel', command=w.destroy).pack(side='right', padx=4)

    def share_import(self):
        path = filedialog.askopenfilename(parent=self.root, filetypes=[('TAB hinge share / design file', '*.json'), ('All files', '*.*')])
        if not path:
            return
        try:
            p = Path(path)
            if p.stat().st_size > SHARE_MAX_BYTES:
                raise ValueError('File is larger than 16 MB.')

            def bad(value):
                raise ValueError('Nonfinite number in file: ' + value)
            obj = json.loads(p.read_text(encoding='utf-8-sig'), parse_constant=bad)
            designs, setup, info = parse_share(core, obj)
        except Exception as e:
            return messagebox.showerror('Import failed', str(e), parent=self.root)
        self._share_dialog(p.name, designs, setup, info)

    def _share_dialog(self, filename, designs, setup, info):
        w = tk.Toplevel(self.root)
        w.title('Import designs — ' + filename)
        w.geometry('720x460')
        same = info.get('geometry_hash') == self.geometry_hash
        msg = f"{len(designs)} design(s) in {filename}" + (f" from {info['source']}" if info.get('source') else '') + '. '
        msg += ('Same geometry as this project.' if same else
                'Made on different geometry: points are placed by vehicle Y,Z, so check they sit where you expect.')
        ttk.Label(w, text=msg, wraplength=690, justify='left').pack(anchor='w', padx=8, pady=(8, 2))
        ttk.Label(w, text='Click a row to preview it on the drawing. Tick "Candidate" for the ones to keep, then Save. '
                          'Each saved one gets a fresh collision scan with this project’s settings.',
                  wraplength=690, justify='left', foreground='#555555').pack(anchor='w', padx=8)
        cols = ('cand', 'name', 'mode', 'note')
        tree = ttk.Treeview(w, columns=cols, show='headings', height=12, selectmode='browse')
        for c, t, width in zip(cols, ('Candidate', 'Name', 'Type', 'Note'), (80, 200, 120, 290)):
            tree.heading(c, text=t)
            tree.column(c, width=width, anchor='center' if c == 'cand' else 'w')
        tree.pack(fill='both', expand=True, padx=8, pady=6)
        ticked = [False] * len(designs)

        def row(i):
            d = designs[i]
            return ('☑' if ticked[i] else '☐', d['name'], d['mode'], d.get('note', ''))
        for i in range(len(designs)):
            tree.insert('', 'end', iid=str(i), values=row(i))
        state = tk.StringVar(value='')
        ttk.Label(w, textvariable=state, wraplength=690, justify='left').pack(anchor='w', padx=8)

        def preview(i):
            d = designs[i]
            try:
                pts = design_points(core, d, self.c19, self.geometry_hash, info)
                m = core.Mechanism(d['mode'], pts)
                if d.get('planes'):
                    self.plane_assignments[d['mode']] = core.normalized_planes(d['mode'], d['planes'])
                if d.get('pair_clearances'):
                    self.pair_clearances[d['mode']] = core.normalize_clearances(d['mode'], d['pair_clearances'])
                self.install_mechanism(m)
                self.active_design = None
                self.name.set(unique_name(d['name']))
                self.invalidate()
                self.refresh()
                state.set(f"Previewing {d['name']} — " + self.status.get())
                return True
            except (ValueError, TypeError, KeyError) as e:
                state.set(f"{d['name']}: could not load — {e}")
                return False

        def unique_name(name):
            names = {d['name'] for d in self.designs}
            out, n = name, 2
            while out in names:
                out = f'{name} ({n})'
                n += 1
            return out

        def click(e):
            iid = tree.identify_row(e.y)
            if not iid:
                return
            i = int(iid)
            if tree.identify_column(e.x) == '#1':
                ticked[i] = not ticked[i]
                tree.item(iid, values=row(i))
            else:
                tree.selection_set(iid)
                preview(i)
        tree.bind('<ButtonRelease-1>', click)

        def tick_all(v):
            for i in range(len(designs)):
                ticked[i] = v
                tree.item(str(i), values=row(i))

        def save():
            chosen = [i for i, t in enumerate(ticked) if t]
            if not chosen:
                return state.set('Tick the Candidate box of at least one design first.')
            saved, failed = [], []
            for i in chosen:
                if not preview(i):
                    failed.append(designs[i]['name'])
                    continue
                state.set(f"Scanning {designs[i]['name']} ({len(saved) + len(failed) + 1}/{len(chosen)})…")
                w.update_idletasks()
                before = len(self.designs)
                self.add_design()
                (saved if len(self.designs) > before else failed).append(designs[i]['name'])
                if len(self.designs) > before:
                    self.designs[-1]['parent'] = 'imported: ' + filename
                    self.save_designs()
            self.update_library()
            state.set(f"Saved {len(saved)} candidate(s)" + (f"; not saved: {', '.join(failed)} — {self.status.get()}" if failed else '.'))

        def apply_setup():
            if not setup:
                return
            try:
                snap = setup.get('geometry_snapshot') or {}
                exact = snap.get('geometry_hash') == self.geometry_hash
                text = ('Replace this project’s requirements, motion range, clearances and planes' +
                        (' and curve groups/boundaries' if exact else '') +
                        ' with the ones in the file? Your current setup is backed up first.' +
                        ('' if exact else '\n\nThe file was made on different geometry, so curve groups and boundaries are '
                                          'not applied and this project keeps its own vehicle calibration.'))
                if not messagebox.askyesno('Apply setup', text, parent=w):
                    return
                backup = self.folder / ('TAB_Hinge_Setup_Backup_' + datetime.now().strftime('%Y%m%d_%H%M%S') + '.json')
                self.write_json(backup, dict(format=SHARE_FORMAT, schema=1, source='automatic backup before applying setup',
                                             geometry_hash=self.geometry_hash, designs=[], setup=self.current_setup()))
                if exact:
                    self.validate_snapshot(snap)
                    self.apply_snapshot(snap)
                req = setup.get('requirements')
                if isinstance(req, dict):
                    keep = {k: copy.deepcopy(self.c19.get(k)) for k in KEEP_CALIBRATION}
                    merged = core.upgrade32(copy.deepcopy(req), base=self.c19)
                    merged.update(keep)
                    self.c19.update(merged)
                for k, v in (setup.get('scan_ui') or {}).items():
                    if k in SCAN_UI_KEYS and hasattr(self, k):
                        getattr(self, k).set(v)
                for mode, v in (setup.get('plane_assignments') or {}).items():
                    if mode in core.JOINTS:
                        self.plane_assignments[mode] = core.normalized_planes(mode, v)
                for mode, v in (setup.get('pair_clearances') or {}).items():
                    if mode in core.JOINTS:
                        self.pair_clearances[mode] = core.normalize_clearances(mode, v)
                if hasattr(self, 'sync_fields'):
                    self.sync_fields()
                self.apply_axes()
                self.changed19()
                state.set('Setup applied. Backup of your previous setup: ' + backup.name)
            except Exception as e:
                messagebox.showerror('Apply setup failed', str(e), parent=w)

        f = ttk.Frame(w)
        f.pack(fill='x', padx=8, pady=8)
        ttk.Button(f, text='Tick all', command=lambda: tick_all(True)).pack(side='left')
        ttk.Button(f, text='Untick all', command=lambda: tick_all(False)).pack(side='left', padx=4)
        b = ttk.Button(f, text='Apply setup from file', command=apply_setup)
        b.pack(side='left', padx=12)
        if not setup:
            b.state(['disabled'])
        ttk.Button(f, text='Close', command=w.destroy).pack(side='right')
        ttk.Button(f, text='Save ticked as candidates', command=save).pack(side='right', padx=4)
        if designs:
            tree.selection_set('0')

    def share_menu(self, root):
        try:
            menu = root.nametowidget(root.cget('menu'))
        except (tk.TclError, KeyError):
            return
        share = tk.Menu(menu, tearoff=False)
        menu.add_cascade(label='Share', menu=share)
        share.add_command(label='Export designs / setup…', command=self.share_export)
        share.add_command(label='Import designs / setup…', command=self.share_import)
        share.add_separator()
        if hasattr(self, 'export_shared_project'):
            share.add_command(label='Export whole project ZIP (includes geometry)…', command=self.export_shared_project)
        if hasattr(self, 'import_shared_project'):
            share.add_command(label='Open a project ZIP as a new project…', command=self.import_shared_project)

    for fn in (_design_entry, current_setup, share_export, share_import, _share_dialog, share_menu):
        setattr(Viewer, fn.__name__, fn)
    return Viewer



# V32.10 engineering review; independent of optimizer and technical verdict.
REVIEW_CRITERIA=[
 ('opening','Safe opening',90,15,'min','deg'),
 ('clearance','Clearance margin',0,15,'min','mm'),
 ('access','UCA access margin',0,12,'min','mm'),
 ('seam','Initial seam gap',10,10,'min','mm'),
 ('force','Peak absolute lift force per hinge',100,10,'max','N'),
 ('transmission','Minimum safe transmission',30,8,'min','deg'),
 ('elevation','TAB elevation margin',0,8,'min','mm'),
 ('reach','Kinematic reach',100,7,'min','deg'),
 ('sweep','Swept area',200000,5,'max','mm2'),
 ('gap','Service gap',25.4,5,'min','mm'),
 ('length','Moving link length',1200,5,'max','mm')]
def review_number(x):
    try:
        x=float(x)
        return x if math.isfinite(x) else None
    except (ValueError,TypeError,OverflowError):return None

def review_points(x,target,op):
    x=review_number(x)
    if x is None:return None
    if op=='min':
        return max(0.,min(1.,x/target)) if target>0 else max(0.,min(1.,1+(x-target)/25.4))
    return 1. if x<=target else max(0.,target/x) if target>0 else 0.

def review_score(values,config,excluded=()):
    earned=den=enabled=0.; parts={}
    for key,label,target,weight,op,unit in REVIEW_CRITERIA:
        c=config.get(key,{});weight=float(c.get('weight',weight));target=float(c.get('target',target))
        parts[key]=None
        if key in excluded or weight<=0:continue
        enabled+=weight;q=review_points(values.get(key),target,op)
        if q is not None:den+=weight;earned+=weight*q;parts[key]=100*q
    return (100*earned/den if den else None,100*den/enabled if enabled else 0.,parts)

def review_id(d):
    import hashlib
    return hashlib.sha256(json.dumps([d.get('name'),d.get('mode'),d.get('points'),d.get('geometry_snapshot')],sort_keys=True,default=str).encode()).hexdigest()

def review_failures(r,core):
    out=[]
    def add(k,label,detail,angle=None):out.append(dict(key=k,label=label,detail=detail,angle=angle))
    if r.get('batch_error'):add('scan:error','Scan error',str(r['batch_error']));return out
    if not r.get('total'):add('scan:missing','Unscanned','Rescan required');return out
    s=r.get('settings',{});pairs={}
    if r.get('review_samples'):
        for q in r['review_samples']:
            for k in q['hits']:pairs.setdefault(k,set()).add(float(q['tab']))
    else:
        for a,_,hits in r.get('marks',[]):
            for k in hits:pairs.setdefault(k,set()).add(float(a))
    for k,angles in sorted(pairs.items()):
        gap=review_number(r.get('pair_minima',{}).get(k))
        try:req=core.required_clearance(k,s)
        except (KeyError,ValueError,TypeError):req=None
        kind='Contact / overlap' if gap is not None and gap<=1e-7 else 'Low clearance / spacing'
        contact=[q for q in r.get('review_samples',[]) if k in q['contact']]
        first_contact=min(contact,key=lambda q:q['angle']) if contact else None
        if r.get('review_samples') and req is not None:
            margins=[q['margins'][k] for q in r['review_samples'] if k in q['margins']]
            if margins:gap=min(margins)+req
            kind='Contact / overlap' if first_contact else 'Low clearance / spacing'
        detail=f'{kind}; gap {gap} mm; required {req} mm; {len(angles)} failing angles'
        if first_contact:detail+=f"; first physical contact {first_contact['tab']:.3f} deg"
        add('pair:'+k,k,detail,first_contact['tab'] if first_contact else min(angles,key=lambda a:(abs(a),a)))
    if r.get('hits') and not pairs and not r.get('review_samples'):add('scan:collision','Missing collision detail','Rescan required')
    v=r.get('v19_metrics',{});b=r.get('best',{})
    for flag,key,label,detail in [('target_failed','opening','Opening target',f"{b.get('safe')} / {s.get('target')} deg (strict scan)"),('access_failed','access','UCA access',str(v.get('access'))+' mm')]:
        if r.get(flag):add(key,label,detail)
    path=r.get('review_lift_path') or r.get('opening_path') or {}
    if r.get('review_direction_failed',r.get('direction_failed',False)):add('direction','Initial opening direction',str(r.get('review_direction_dz',v.get('initial_opening_dz')))+' mm initial centroid movement')
    if path.get('first_angle') is not None:add('path','Initial lift dips',str(path),path['first_angle'])
    elif not r.get('review_samples') and r.get('path_failed'):add('path','Stored opening path issue',str(path))
    for b in r.get('branches',[]):
        direction=b.get('direction');end=s.get('lo' if direction=='CW' else 'hi',0)
        if end and b.get('stopped'):add('reach:'+str(direction),'Incomplete '+str(direction)+' branch',f"Reached {b.get('reach')} / {end} deg")
    prefixes=[]
    for g in r.get('goal_checks',[]):
        if not g.get('passed'):
            label=g.get('label','Goal');prefixes.append(label+':')
            add('goal:'+str(g.get('goal')),label,f"{g.get('value')} {g.get('unit','')}; required {g.get('op')} {g.get('limit')}")
    for detail in r.get('extra_constraints',[]):
        if not any(str(detail).startswith(p) for p in prefixes):add('constraint:'+str(detail),'Additional constraint',str(detail))
    if not core.full_range_feasible(r) and not out and not r.get('review_samples'):add('scan:other','Other technical failure','Review scan data')
    return out

def review_values(r,core,ignored=()):
    operating=review_operating_metrics(r,core,ignored)
    if operating is not None:return operating
    ignored=set(ignored);v=r.get('v19_metrics',{});b=r.get('best',{});s=r.get('settings',{});seam=v.get('seam') or {};margins=[]
    for k,gap in r.get('pair_minima',{}).items():
        if 'pair:'+k in ignored:continue
        try:margins.append(float(gap)-core.required_clearance(k,s))
        except (KeyError,ValueError,TypeError):pass
    clear=min(margins) if margins else None
    if not any(k.startswith('pair:') for k in ignored):clear=r.get('clearance_margin',clear)
    opening=b.get('safe')
    if any(k.startswith('pair:') for k in ignored):
        # Estimate comparison-only contiguous opening from each sampled branch.
        candidates=[]
        for branch in r.get('branches',[]):
            sign=-1 if branch.get('direction')=='CW' else 1
            if not s.get('lo' if sign<0 else 'hi'):continue
            reach=abs(float(branch.get('reach',0)))
            bad=[abs(float(a)) for a,_,hits in r.get('marks',[]) if a*sign>=0 and any('pair:'+k not in ignored for k in hits)]
            candidates.append(min(reach,max(0.,min(bad)-float(s.get('step',.5)))) if bad else reach)
        if candidates:opening=max(float(opening or 0),max(candidates))
    return dict(opening=opening,clearance=clear,access=v.get('access'),seam=min(seam.values()) if all(k in seam for k in ('1','5','10')) else None,force=r.get('review_peak_force'),transmission=b.get('quality'),elevation=v.get('elevation_margin'),reach=r.get('kinematic_limit',{}).get('reach'),sweep=v.get('sweep'),gap=v.get('gap'),length=v.get('length'))

def review_scan(app,d,current,snapshot,curves,h,planes,pairs,common,mass,hinges,cy,cz):
    source=copy.deepcopy(d)
    if common:
        source['geometry_snapshot']=copy.deepcopy(snapshot)
        source['metrics']={'settings':dict(copy.deepcopy(current),planes=planes[d['mode']],pair_clearances=pairs[d['mode']])}
    out=app.scan_saved(source,current,snapshot,curves,h,planes,pairs)
    r=out['metrics'];p=source.get('geometry_snapshot') or snapshot;out['review_preview_snapshot']=copy.deepcopy(p);core=app.core;np=core.np
    from types import SimpleNamespace
    geometry=core.App.collision_geometry(SimpleNamespace(curves={k:q for k,q in curves.items() if k not in p.get('deleted',[])},assignment=p['assignments'],collision_cache=None))
    m_review=core.Mechanism(d['mode'],d['points']);r['review_samples']=review_operating_samples(core,m_review,geometry,r['settings'])
    intended=review_intended_end(r['settings']);lip_settings=dict(r['settings'],lo=min(0.,intended),hi=max(0.,intended))
    r['review_lift_path']=app.prev.prev.OpeningPath(geometry,lip_settings['v19']).check(m_review,lip_settings)
    deltas=r.get('v19_metrics',{}).get('initial_opening_deltas') or {}
    delta=deltas.get(str(1 if intended>=0 else -1));r['review_direction_dz']=delta
    r['review_direction_failed']=delta is not None and delta < -1e-6
    try:
        tab=[q for k,q in curves.items() if k not in p.get('deleted',[]) and p['assignments'].get(k)=='TAB' and len(q)>1]
        if not tab:raise ValueError('TAB curves unavailable')
        c=r['settings']['v19'];m=core.Mechanism(d['mode'],d['points'])
        if cy is not None:com=core.drawing([cy,cz],c)
        else:
            mids=np.vstack([(q[1:]+q[:-1])/2 for q in tab]);lengths=np.concatenate([np.linalg.norm(np.diff(q,axis=0),axis=1) for q in tab])
            if lengths.sum()<=0:raise ValueError('Zero TAB skin length')
            com=(mids*lengths[:,None]).sum(axis=0)/lengths.sum()
        pts=p.get('track_points')
        if pts is None:
            q=np.vstack(tab);pts=[q[np.argmin(q[:,0])],q[np.argmax(q[:,0])]]
        ground=np.mean([m.p[k] for k in core.ground_joint_keys(m.mode)],axis=0)
        tip=max(pts,key=lambda q:abs(q[0]-ground[0]))
        s=r['settings'];rows=graph_data(core,m,c,com,tip,review_intended_end(s),mass*9.80665/hinges)
        r['review_force_rows']=rows
        forces=[abs(x['force']) for x in rows if x['force'] is not None]
        r['review_peak_force']=max(forces) if forces else None
        r['review_force_range']=rows[-1]['angle'] if rows else None
    except Exception as e:r['review_force_error']=str(e);r['review_peak_force']=None
    r['review_force_assumptions']={'mass':mass,'hinges':hinges,'com_y':cy,'com_z':cz}
    return out

def add_review_tools(app,Base):
    import threading,queue
    from tkinter import messagebox,simpledialog
    tk,ttk,core=app.tk,app.ttk,app.core
    class Viewer(Base):
        def __init__(self,root,folder=None):
            super().__init__(root,folder)
            root.title('Blue Sky Solar | TAB hinge V32.10 — candidate evaluation')
            self.review_file=self.folder/'TAB_Hinge_Comparison_Settings_V32_10.json'
            try:self.rc=json.loads(self.review_file.read_text(encoding='utf-8'))
            except (OSError,ValueError):self.rc={}
            if not isinstance(self.rc,dict):self.rc={}
            for k in ('criteria','exceptions','global','presets'):self.rc.setdefault(k,{})
            self.review_results={};self.review_window=None;self.review_busy=False
            row=self.row(self.library);ttk.Button(row,text='Evaluate candidates…',command=self.review_open).pack(side='left')
            p=ttk.Frame(self.setup_pages,padding=6);self.setup_pages.add(p,text='Clearance / grace')
            row=self.row(p);ttk.Label(row,text='Global clearance [mm]').pack(side='left');ttk.Entry(row,textvariable=self.threshold,width=8).pack(side='left')
            ttk.Button(p,text='Specific pair clearances…',command=self.edit_pair_clearances).pack(anchor='w')
            ttk.Checkbutton(p,text='Allow closed TAB/BAB seam',variable=self.seam,command=self.settings_changed).pack(anchor='w')
            row=self.row(p);ttk.Label(row,text='Closed-state grace [deg; 0–20]').pack(side='left')
            self.grace_review=tk.StringVar(value=str(self.c19.get('closed_grace_deg',5.)));ttk.Entry(row,textvariable=self.grace_review,width=8).pack(side='left')
            row=self.row(p);ttk.Label(row,text='Initial upward lip check [deg; 0.5–20]').pack(side='left')
            self.lip_review=tk.StringVar(value=str(self.c19.get('initial_lift_deg',5.)));ttk.Entry(row,textvariable=self.lip_review,width=8).pack(side='left')
            ttk.Label(p,text='Dip check only during this initial angular interval; physical contact checks remain active at all angles.',wraplength=395).pack(anchor='w')
            ttk.Label(p,text='Separated TAB/BAB surfaces only. Actual nonzero-angle contact still fails. Applies in opening and closing.',wraplength=395).pack(anchor='w')
            ttk.Button(p,text='Apply clearance / grace',command=self.review_apply_grace).pack(anchor='w')
        def sync_fields(self):
            super().sync_fields()
            if hasattr(self,'grace_review'):self.grace_review.set(str(self.c19.get('closed_grace_deg',5.)))
            if hasattr(self,'lip_review'):self.lip_review.set(str(self.c19.get('initial_lift_deg',5.)))
        def review_apply_grace(self):
            try:
                val=float(self.grace_review.get());clear=float(self.threshold.get());lip=float(self.lip_review.get())
                if not math.isfinite(lip) or not .5<=lip<=20:raise ValueError('Initial lip check must be 0.5–20 degrees.')
                if not math.isfinite(val) or not 0<=val<=20 or not math.isfinite(clear) or clear<0:raise ValueError('Grace 0–20 degrees and nonnegative finite clearance required.')
                def save():self.c19['closed_grace_deg']=val;self.c19['initial_lift_deg']=lip;self.changed19()
                self.history_action('setup clearance and grace',save);self.status.set('Clearance / grace saved; rescan to update results.')
            except (ValueError,TypeError) as e:messagebox.showerror('Clearance',str(e),parent=self.root)
        def review_save(self):
            try:self.write_json(self.review_file,self.rc)
            except OSError as e:messagebox.showerror('Save review settings',str(e),parent=self.root)
        def review_open(self):
            if self.review_window is not None and self.review_window.winfo_exists():self.review_window.lift();return
            w=tk.Toplevel(self.root);self.review_window=w;w.title('Candidate engineering evaluation V32.15');w.geometry('1250x680')
            row=ttk.Frame(w);row.pack(fill='x',pady=5);self.review_mode=tk.StringVar(value='Common current setup')
            ttk.Combobox(row,textvariable=self.review_mode,values=['Common current setup','Individual saved setups'],state='readonly',width=25).pack(side='left')
            self.review_inputs={}
            for label,k,default in [('Mass kg','mass','25'),('Hinges','hinges','2'),('COM Y','cy',''),('COM Z','cz','')]:
                ttk.Label(row,text=label).pack(side='left',padx=3);v=self.load_vars[k];self.review_inputs[k]=v;ttk.Entry(row,textvariable=v,width=7,state='readonly').pack(side='left')
            ttk.Button(row,text='Rescan all',command=self.review_rescan).pack(side='left',padx=4)
            ttk.Button(row,text='Edit mass / CG',command=self.open_load_setup).pack(side='left')
            row=ttk.Frame(w);row.pack(fill='x')
            for label,fn in [('Weights / targets / presets',self.review_weights),('Inspect failures',self.review_inspect),('Load original',self.review_load),('Export CSV',self.review_export),('Compare force graphs',self.review_force_window),('Criteria explained',self.review_help),('Export best candidates',self.review_export_bundle)]:ttk.Button(row,text=label,command=fn).pack(side='left',padx=3)
            self.review_status=tk.StringVar();ttk.Label(w,textvariable=self.review_status,wraplength=1180).pack(anchor='w')
            ttk.Label(w,text='Opening target and low clearance are graded, not blocking review failures. Physical contact caps raw usable travel. Rescan for new metrics; incomplete scores are provisional.',wraplength=1180).pack(anchor='w')
            frame=ttk.Frame(w);frame.pack(fill='both',expand=True)
            self.review_cols=['name','mode','assessment','reviewed_assessment','raw','adjusted','coverage','opening','adjusted_opening','force','failures','unresolved','notices','ignored','service_angle','contact_stop']+[x[0] for x in REVIEW_CRITERIA if x[0] not in ('opening','force')]+['technical','source','first','link_mass','step']
            t=ttk.Treeview(frame,columns=self.review_cols,show='headings',selectmode='extended');self.rt=t
            h=ttk.Scrollbar(frame,orient='horizontal',command=t.xview);v=ttk.Scrollbar(frame,orient='vertical',command=t.yview);t.configure(xscrollcommand=h.set,yscrollcommand=v.set);h.pack(side='bottom',fill='x');v.pack(side='right',fill='y');t.pack(fill='both',expand=True)
            labels={'raw':'Raw /100','adjusted':'Adjusted /100','coverage':'Coverage %','first':'Strict first fail deg','link_mass':'Link mass kg','step':'Scan step deg','assessment':'Operating assessment','reviewed_assessment':'After exceptions','technical':'Strict scan (diagnostic)','failures':'Initial / scan issues','notices':'Score / limit notices','unresolved':'Unresolved issues','service_angle':'Service pose deg','contact_stop':'First physical contact deg','adjusted_opening':'Adjusted opening deg'}
            labels.update({k:l+' ['+u+']' for k,l,_,_,_,u in REVIEW_CRITERIA})
            for k in self.review_cols:t.heading(k,text=labels.get(k,k.title()),command=lambda k=k:self.review_render(k));t.column(k,width=185 if k in ('name','source') else 120,stretch=False)
            t.bind('<Double-1>',lambda e:self.review_inspect());self.review_sort=('adjusted',True);self.review_render()
        def review_rescan(self):
            if self.review_busy or self.busy():return
            try:
                cfg={k:v.get().strip() for k,v in self.review_inputs.items()};mass=float(cfg['mass']);hinges=int(cfg['hinges'])
                if not math.isfinite(mass) or mass<=0 or hinges<1:raise ValueError('Positive mass and hinge count required.')
                if bool(cfg['cy'])!=bool(cfg['cz']):raise ValueError('Enter both COM coordinates or neither.')
                cy=float(cfg['cy']) if cfg['cy'] else None;cz=float(cfg['cz']) if cfg['cz'] else None
                if cy is not None and not all(map(math.isfinite,(cy,cz))):raise ValueError('Finite COM required.')
                s=copy.deepcopy(self.settings());p=copy.deepcopy(self.snapshot());curves=copy.deepcopy(self.all_curves);h=self.geometry_hash
                planes={m:self.active_planes(m) for m in core.JOINTS};pairs={m:self.active_pair_clearances(m) for m in core.JOINTS};designs=copy.deepcopy(self.designs)
                if not designs:raise ValueError('No saved candidates')
                common=self.review_mode.get()=='Common current setup';self.rc.update(cfg);self.review_save()
            except Exception as e:return messagebox.showerror('Review scan',str(e),parent=self.root)
            self.review_busy=True;q=queue.Queue();self.review_status.set('Scanning candidates…')
            def work():
                results={}
                for i,d in enumerate(designs):
                    try:out=review_scan(app,d,s,p,curves,h,planes,pairs,common,mass,hinges,cy,cz)
                    except Exception as e:out={'metrics':{'batch_error':str(e),'total':0}}
                    results[review_id(d)]=out;q.put(('progress',i+1))
                q.put(('done',results))
            def poll():
                try:
                    while True:
                        kind,data=q.get_nowait()
                        if kind=='progress':
                            if self.review_window.winfo_exists():self.review_status.set(f'Scanning {data}/{len(designs)}')
                        else:
                            self.review_busy=False;self.review_results=data;self.review_source='Common setup' if common else 'Saved setup'
                            if self.review_window.winfo_exists():self.review_render()
                            return
                except queue.Empty:self.root.after(100,poll)
            threading.Thread(target=work,daemon=True).start();self.root.after(100,poll)
        def review_records(self):
            out=[]
            for i,d in enumerate(self.designs):
                ident=review_id(d);fresh=self.review_results.get(ident);r=(fresh or d).get('metrics') or {};fail=review_failures(r,core)
                local=self.rc['exceptions'].get(ident,{});glob=self.rc['global'];ignored={f['key'] for f in fail if not f['key'].startswith('scan:') and (f['key'] in local or f['key'] in glob)}
                raw=review_values(r,core);adj=review_values(r,core,ignored)
                excluded={k[5:] if k.startswith('goal:') else k for k in ignored}
                if 'change_point' in excluded or any(k.startswith('reach:') for k in excluded):excluded.add('reach')
                if 'direction' in excluded or 'path' in excluded:excluded.add('seam')
                a,ac,ap=review_score(raw,self.rc['criteria']);b,bc,bp=review_score(adj,self.rc['criteria'],excluded)
                known=bool(r.get('total')) and not r.get('batch_error');status='ERROR' if r.get('batch_error') else 'UNSCANNED' if not known else 'PASS' if core.full_range_feasible(r) else 'FAIL'
                if not known:a=b=None;bc=0.
                if not fresh and known:status+=' (stored)'
                rec=dict(index=i,ident=ident,name=d.get('name','Unnamed'),mode=d.get('mode'),technical=status,raw=a,adjusted=b,coverage=bc,raw_coverage=ac,failures=len(fail),ignored=len(ignored),source=self.review_source if fresh else 'Stored; rescan advised',first=(r.get('best',{}).get('first') or {}).get('angle'),link_mass=r.get('v19_metrics',{}).get('estimated_link_mass_kg'),step=r.get('settings',{}).get('step'),details=fail,ignored_keys=sorted(ignored),reasons={k:glob.get(k,local.get(k)) for k in ignored},raw_points=ap,adjusted_points=bp,adjusted_metrics=adj,all_metrics=r)
                rec.update(raw);rec['assessment']=review_assessment(r);rec['reviewed_assessment']=review_assessment(r,ignored)
                rec['adjusted_opening']=adj.get('opening');rec['service_angle']=raw.get('service_angle');rec['contact_stop']=(raw.get('stop') or {}).get('angle')
                rec['failures']=sum(review_issue_kind(f,r) in ('Initial contact','Initial lift issue','Scan issue') for f in fail)
                rec['notices']=len(fail)-rec['failures'];rec['unresolved']=sum(review_issue_kind(f,r) in ('Initial contact','Initial lift issue','Scan issue') and f['key'] not in ignored for f in fail)
                out.append(rec)
            return out
        def review_render(self,k=None):
            if self.review_window is None or not self.review_window.winfo_exists():return
            t=self.rt;sel=t.selection()
            if k is not None:
                last,rev=self.review_sort;self.review_sort=(k,not rev if last==k else k in ('raw','adjusted','coverage'))
            key,rev=self.review_sort;rows=self.review_records();valid=[r for r in rows if r.get(key) is not None];missing=[r for r in rows if r.get(key) is None]
            valid.sort(key=lambda r:r[key],reverse=rev)
            if key in ('raw','adjusted'):valid.sort(key=lambda r:r['coverage']>=99.999,reverse=True)
            t.delete(*t.get_children())
            for r in valid+missing:t.insert('','end',iid=str(r['index']),values=['—' if r.get(k) is None else f'{r[k]:.2f}' if isinstance(r[k],float) else str(r[k]) for k in self.review_cols])
            keep=[i for i in sel if t.exists(i)]
            if keep:t.selection_set(keep)
            self.review_status.set(f'{len(rows)} candidates | {sum(r["assessment"] in ("INITIAL LIFT ISSUE","INITIAL CONTACT") for r in rows)} initial-motion issues | shorter travel and clearance shortfalls are graded; strict verdict retained separately')
        def review_selected(self):
            sel=self.rt.selection()
            return next((r for r in self.review_records() if sel and r['index']==int(sel[0])),None)
        def review_load(self):
            r=self.review_selected()
            if r:self.table.selection_set(str(r['index']));self.load_design()
        def review_inspect(self):
            r=self.review_selected()
            if not r:return
            d=copy.deepcopy(self.designs[r['index']])
            fresh=self.review_results.get(r['ident'])
            snap=copy.deepcopy((fresh or {}).get('review_preview_snapshot') or d.get('geometry_snapshot'))
            # Legacy stored results without a snapshot must be rescanned, not guessed.
            curves=copy.deepcopy(self.all_curves);geom_hash=self.geometry_hash
            w=tk.Toplevel(self.review_window);w.title('Failure inspector | '+r['name']);w.geometry('1350x760')
            ttk.Label(w,text='Select any failure to preview its recorded pose. Exceptions are comparison-only; scan errors cannot be ignored.',wraplength=1250).pack(anchor='w',padx=8,pady=4)
            from matplotlib.figure import Figure
            from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg,NavigationToolbar2Tk
            pane=ttk.Panedwindow(w,orient='horizontal');pane.pack(fill='both',expand=True)
            left=ttk.Frame(pane);right=ttk.Frame(pane);pane.add(left,weight=1);pane.add(right,weight=2)
            frame=ttk.Frame(left);frame.pack(fill='both',expand=True);t=ttk.Treeview(frame,columns=('label','detail','angle','exception'),show='headings',selectmode='extended')
            h=ttk.Scrollbar(frame,orient='horizontal',command=t.xview);v=ttk.Scrollbar(frame,orient='vertical',command=t.yview);t.configure(xscrollcommand=h.set,yscrollcommand=v.set);h.pack(side='bottom',fill='x');v.pack(side='right',fill='y');t.pack(fill='both',expand=True)
            for k,width in [('label',180),('detail',350),('angle',75),('exception',240)]:t.heading(k,text=k.title());t.column(k,width=width,stretch=False)
            t.tag_configure('ignored',foreground='#808080')
            local=self.rc['exceptions'].setdefault(r['ident'],{});glob=self.rc['global']
            status=tk.StringVar();detail=tk.StringVar();zoom=tk.BooleanVar(value=False)
            ttk.Label(left,textvariable=status,wraplength=430).pack(anchor='w',padx=5)
            ttk.Label(left,textvariable=detail,wraplength=430,justify='left').pack(anchor='w',padx=5,pady=5)
            fig=Figure(figsize=(7,5),dpi=100);ax=fig.add_subplot(111);fig.subplots_adjust(left=.11,right=.97,bottom=.12,top=.86)
            canvas=FigureCanvasTkAgg(fig,master=right);toolbar=NavigationToolbar2Tk(canvas,right,pack_toolbar=False);toolbar.pack(side='bottom',fill='x')
            canvas.get_tk_widget().pack(fill='both',expand=True)
            info=tk.StringVar();ttk.Label(right,textvariable=info,wraplength=650,justify='left').pack(anchor='w',padx=5)
            def selected_rows():return [r['details'][int(i)] for i in t.selection()]
            def preview(*_):
                chosen=selected_rows()
                if not chosen:
                    ax.clear();ax.text(.5,.5,'Select a failure to inspect',ha='center',va='center',transform=ax.transAxes);canvas.draw_idle();return
                f=chosen[0];k=f['key'];reason=glob.get(k,local.get(k))
                detail.set(f['label']+'\n'+f['detail']+('\nException: '+reason if reason else ''))
                try:info.set(review_draw_preview(core,ax,d,snap,curves,geom_hash,r['all_metrics'],f,reason is not None,zoom.get()))
                except Exception as exc:
                    ax.clear();ax.text(.5,.5,str(exc),ha='center',va='center',wrap=True,transform=ax.transAxes);info.set(str(exc))
                canvas.draw_idle()
            ttk.Checkbutton(right,text='Zoom to selected contact',variable=zoom,command=preview).pack(anchor='w')
            def render():
                old=t.selection();t.delete(*t.get_children())
                for i,f in enumerate(r['details']):
                    k=f['key'];note='Global: '+glob[k] if k in glob else 'Candidate: '+local[k] if k in local else ''
                    t.insert('','end',iid=str(i),values=(review_issue_kind(f,r['all_metrics'])+' | '+f['label'],f['detail'],review_preview_angle(f,r['all_metrics']),note),tags=('ignored',) if note else ())
                keep=[i for i in old if t.exists(i)]
                if keep:t.selection_set(keep)
                elif t.get_children():t.selection_set(t.get_children()[0])
                total=len(r['details']);ignored=sum(f['key'] in local or f['key'] in glob for f in r['details'])
                status.set(f'{total} issues / score notices | {ignored} ignored | raw operating assessment: {r.get("assessment")}')
                new=next((x for x in self.review_records() if x['ident']==r['ident']),None)
                if new:score.set(f"Raw: {new['raw']} | Adjusted: {new['adjusted']} | Coverage: {new['coverage']:.1f}%")
                preview()
            def change(scope,all_rows=False,restore=False):
                rows=r['details'] if all_rows else selected_rows()
                keys=review_exception_keys(rows)
                if not keys:return messagebox.showinfo('Comparison exceptions','No eligible failures selected. Scan errors cannot be waived.',parent=w)
                store=glob if scope=='global' else local
                reason=None
                if not restore:
                    desc='all eligible failures in this candidate' if all_rows else f'{len(keys)} selected failure(s)'
                    reason=simpledialog.askstring('Engineering exception',f'Reason for ignoring {desc}'+(' across all candidates' if scope=='global' else '')+':',parent=w)
                    if not reason or not reason.strip():return
                review_change_exceptions(store,keys,reason,restore)
                self.review_save();self.review_render();render()
            row=ttk.Frame(left);row.pack(fill='x',pady=3)
            ttk.Button(row,text='Ignore selected',command=lambda:change('local')).pack(side='left',padx=2)
            ttk.Button(row,text='Ignore all failures',command=lambda:change('local',True)).pack(side='left',padx=2)
            row=ttk.Frame(left);row.pack(fill='x',pady=3)
            ttk.Button(row,text='Restore selected',command=lambda:change('local',False,True)).pack(side='left',padx=2)
            ttk.Button(row,text='Restore all local',command=lambda:change('local',True,True)).pack(side='left',padx=2)
            row=ttk.Frame(left);row.pack(fill='x',pady=3)
            ttk.Button(row,text='Ignore selected across candidates',command=lambda:change('global')).pack(side='left',padx=2)
            ttk.Button(row,text='Restore selected global',command=lambda:change('global',False,True)).pack(side='left',padx=2)
            score=tk.StringVar();ttk.Label(left,textvariable=score,wraplength=430).pack(anchor='w',padx=5)
            t.bind('<<TreeviewSelect>>',preview)
            render()
        def review_weights(self):
            w=tk.Toplevel(self.review_window);w.title('Weights / targets / presets');fields={};name=tk.StringVar()
            row=ttk.Frame(w);row.pack(fill='x');ttk.Label(row,text='Criterion',width=38).pack(side='left');ttk.Label(row,text='Weight',width=9).pack(side='left');ttk.Label(row,text='Target',width=12).pack(side='left')
            for k,label,target,weight,op,unit in REVIEW_CRITERIA:
                row=ttk.Frame(w);row.pack(fill='x');ttk.Label(row,text=label,width=38).pack(side='left')
                a=tk.StringVar();b=tk.StringVar();fields[k]=(a,b);ttk.Entry(row,textvariable=a,width=9).pack(side='left');ttk.Entry(row,textvariable=b,width=12).pack(side='left');ttk.Label(row,text=('>= ' if op=='min' else '<= ')+unit).pack(side='left');ttk.Button(row,text='?',width=3,command=lambda key=k:messagebox.showinfo('Criterion',REVIEW_EXPLANATIONS[key],parent=w)).pack(side='left')
            def fill(cfg):
                for k,_,target,weight,_,_ in REVIEW_CRITERIA:
                    a,b=fields[k];a.set(str(cfg.get(k,{}).get('weight',weight)));b.set(str(cfg.get(k,{}).get('target',target)))
            fill(self.rc['criteria'])
            def apply(preset=False):
                try:
                    cfg={}
                    for k,(a,b) in fields.items():
                        weight=float(a.get());target=float(b.get())
                        if not all(map(math.isfinite,(weight,target))) or weight<0:raise ValueError('Finite targets and nonnegative weights required.')
                        cfg[k]={'weight':weight,'target':target}
                    if not any(c['weight'] for c in cfg.values()):raise ValueError('Enable at least one criterion.')
                    if preset:
                        n=simpledialog.askstring('Preset','Name:',parent=w)
                        if not n:return
                        self.rc['presets'][n]=copy.deepcopy(cfg);combo.configure(values=sorted(self.rc['presets']))
                    self.rc['criteria']=cfg;self.review_save();self.review_render()
                except ValueError as e:messagebox.showerror('Scoring',str(e),parent=w)
            row=ttk.Frame(w);row.pack(fill='x');combo=ttk.Combobox(row,textvariable=name,values=sorted(self.rc['presets']),state='readonly',width=18);combo.pack(side='left')
            for label,fn in [('Load preset',lambda:fill(self.rc['presets'].get(name.get(),{}))),('Save preset',lambda:apply(True)),('Defaults',lambda:fill({})),('Apply',apply)]:ttk.Button(row,text=label,command=fn).pack(side='left')
        def review_help(self):
            w=tk.Toplevel(self.review_window);w.title('Comparison criteria and targets');w.geometry('780x650')
            body=tk.Text(w,wrap='word',padx=10,pady=10);scroll=ttk.Scrollbar(w,command=body.yview);body.configure(yscrollcommand=scroll.set);scroll.pack(side='right',fill='y');body.pack(fill='both',expand=True)
            body.insert('end','SCORING\nTargets are graded. Full points when met, partial points otherwise; weights normalized over available values. Missing metrics reduce coverage. Ignoring a failure is a comparison-only exception. Initial contact and lift-off issues remain visible. Strict scan verdict is a separate diagnostic.\n\n')
            for key,label,target,weight,op,unit in REVIEW_CRITERIA:
                cfg=self.rc['criteria'].get(key,{})
                body.insert('end',f"{label} — {cfg.get('weight',weight)} weight; target {'at least' if op=='min' else 'at most'} {cfg.get('target',target)} {unit}\n{REVIEW_EXPLANATIONS[key]}\n\n")
            body.configure(state='disabled')

        def review_force_window(self):
            from matplotlib.figure import Figure
            from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg,NavigationToolbar2Tk
            rows=self.review_records();ids={int(x) for x in self.rt.selection()}
            selected=[r for r in rows if r['index'] in ids] if ids else review_rank(rows)[:5]
            w=tk.Toplevel(self.review_window);w.title('Candidate forces and transmission');w.geometry('950x730')
            fig=Figure(figsize=(9,6),dpi=100);review_force_plot(fig,selected)
            canvas=FigureCanvasTkAgg(fig,master=w);toolbar=NavigationToolbar2Tk(canvas,w,pack_toolbar=False);toolbar.pack(side='bottom',fill='x');canvas.get_tk_widget().pack(fill='both',expand=True);canvas.draw()
            ttk.Label(w,text='Force per hinge; shared mass / CG. Dashed curve beyond raw usable opening is not a permitted motion. Use Ctrl/Shift to compare several candidates.',wraplength=900).pack(anchor='w')

        def review_export_bundle(self):
            from tkinter import filedialog,simpledialog,messagebox
            from datetime import datetime
            from matplotlib.figure import Figure
            from matplotlib.backends.backend_agg import FigureCanvasAgg
            import shutil
            if self.review_busy:return messagebox.showinfo('Export','Finish comparison scan first.',parent=self.review_window)
            records=self.review_records();ranked=review_rank(records)
            if not ranked:return messagebox.showinfo('Export','Rescan candidates first.',parent=self.review_window)
            n=simpledialog.askinteger('Best candidates','How many top-ranked candidates should receive graphs and both GIF types?',initialvalue=min(3,len(ranked)),minvalue=1,maxvalue=len(ranked),parent=self.review_window)
            if n is None:return
            include_app=messagebox.askyesnocancel('Interactive handoff','Include the standalone viewer, original vehicle geometry CSV, all saved candidates and current project setup? Only share these files with authorized team members.',parent=self.review_window)
            if include_app is None:return
            folder=filedialog.askdirectory(parent=self.review_window,initialdir=str(self.folder),title='Select parent folder for comparison export')
            if not folder:return
            dest=Path(folder)/('TAB_Hinge_Handoff_'+datetime.now().strftime('%Y%m%d_%H%M%S_%f'))
            try:
                dest.mkdir();tables=dest/'Tables';graphs=dest/'Graphs';animations=dest/'Animations';data=dest/'Data'
                for p in (tables,graphs,animations,data):p.mkdir()
                cfg=copy.deepcopy(self.rc);rows=handoff_rows(records,ranked);byid={r['ident']:r for r in rows};chosen=[byid[r['ident']] for r in ranked[:n]]
                errors=[];manifest=[];curves=copy.deepcopy(self.all_curves)
                if include_app:
                    try:handoff_app(self,dest/'App',core)
                    except Exception as exc:
                        errors.append('Interactive app package: '+str(exc));shutil.rmtree(dest/'App',ignore_errors=True)
                for i,r in enumerate(chosen,1):
                    d=copy.deepcopy(self.designs[r['index']]);fresh=self.review_results.get(r['ident']) or {};snap=fresh.get('review_preview_snapshot') or d.get('geometry_snapshot')
                    name=''.join(c if c.isalnum() or c in '-_' else '_' for c in r['name'])[:55] or 'candidate'
                    candidate_dir=animations/f'{i:02d}_{name}';candidate_dir.mkdir()
                    try:ranges=dict(review_gif_ranges(r))
                    except Exception as exc:
                        errors.append(r['name']+': '+str(exc));manifest.append(dict(rank=i,name=r['name'],mode='both',status='ERROR',notes=str(exc)));continue
                    # Recheck physical contact across the full kinematic branch. Never use adjusted opening.
                    try:
                        self.review_status.set(f'Checking first physical contact {i}/{n}');self.root.update_idletasks()
                        limit=handoff_first_contact(core,d,snap,curves,self.geometry_hash,r['all_metrics'],ranges['full_kinematic'])
                        ranges['first_collision']=limit['opening'];r['export_clear_opening']=limit['opening'];r['export_contact_angle']=limit['contact']
                        r['export_contact_pairs']=limit['pairs'];r['export_contact_reason']=limit['reason']
                    except Exception as exc:
                        errors.append(r['name']+' / first-contact check: '+str(exc))
                        manifest.append(dict(rank=i,name=r['name'],mode='first_collision',status='ERROR',notes=str(exc)));ranges.pop('first_collision',None)
                    for mode,extent in ranges.items():
                        self.review_status.set(f'Exporting {mode} animation {i}/{n}');self.root.update_idletasks()
                        filename=candidate_dir/(mode+'.gif')
                        item=dict(rank=i,name=r['name'],mode=mode,requested=extent,filename=str(filename.relative_to(dest)))
                        try:
                            actual=review_make_gif(core,d,snap,curves,self.geometry_hash,r['all_metrics'],extent,filename,mode,r.get('ignored_keys',[]))
                            item.update(rendered=actual,status='CLOSED ONLY' if actual<=0 else 'EXPORTED',notes=r.get('export_contact_reason','') if mode=='first_collision' else '')
                            if mode=='first_collision' and actual<extent-1e-6:item['notes']+='; further clipped by rendered-pose check'
                        except Exception as exc:
                            errors.append(r['name']+' / '+mode+': '+str(exc));item.update(status='ERROR',notes=str(exc))
                        manifest.append(item)
                handoff_csv(tables/'Engineering_Comparison.csv',HANDOFF_COLUMNS,rows)
                cols=tuple((k,k) for k in self.review_cols+['rank','raw_coverage','details','ignored_keys','reasons','raw_points','adjusted_points','adjusted_metrics','export_contact_pairs','export_contact_reason'])
                handoff_csv(tables/'Scoring_Details.csv',cols,rows)
                failrows=[dict(name=r['name'],rank=r['rank'],category=review_issue_kind(f,r['all_metrics']),failure=f['label'],angle=review_preview_angle(f,r['all_metrics']),detail=f['detail'],ignored=f['key'] in r['ignored_keys'],reason=r['reasons'].get(f['key'])) for r in rows for f in r['details']]
                handoff_csv(tables/'Failure_Details.csv',tuple((k,k.replace('_',' ').title()) for k in ('rank','name','category','failure','angle','detail','ignored','reason')),failrows)
                handoff_csv(tables/'GIF_Manifest.csv',tuple((k,k.title()) for k in ('rank','name','mode','requested','rendered','filename','status','notes')),manifest)
                handoff_csv(tables/'Force_Curves.csv',(('name','Candidate'),('angle','Opening [deg]'),('force','Force per hinge [N]'),('transmission','Transmission [deg]'),('raw_usable','Within raw scan usable travel')), [dict(name=r['name'],angle=q['angle'],force=q['force'],transmission=q['transmission'],raw_usable=q['angle']<=r['opening']+1e-8) for r in rows if r.get('opening') is not None for q in r['all_metrics'].get('review_force_rows',[])])
                handoff_csv(tables/'Motion_Clearance_Curves.csv',(('name','Candidate'),('angle','Opening [deg]'),('margin','Minimum checked clearance margin [mm]'),('seam','TAB/BAB gap [mm]'),('access','UCA margin [mm]'),('elevation','Elevation margin [mm]'),('gap','Service gap [mm]'),('contact','Physical contact pairs'),('raw_usable','Within raw scan usable travel')),[dict(name=r['name'],angle=q['angle'],margin=min(q['margins'].values()) if q['margins'] else None,seam=q['seam'],access=q['access'],elevation=q['elevation'],gap=q['gap'],contact=q['contact'],raw_usable=q['angle']<=r['opening']+1e-8) for r in rows if r.get('opening') is not None for q in r['all_metrics'].get('review_samples',[])])
                (data/'Scoring_Settings.json').write_text(json.dumps(cfg,indent=2,default=str),encoding='utf-8')
                (data/'Comparison_Measurements.json').write_text(json.dumps(rows,indent=2,default=str),encoding='utf-8')
                for filename,title,metrics in (
                    ('01_Scores.png','Weighted scoring',[('raw','Raw /100'),('adjusted','Adjusted /100')]),
                    ('02_Opening_and_Reach.png','Opening and kinematic reach',[('opening','Raw scan [deg]'),('export_clear_opening','First-contact [deg]'),('reach','Reach [deg]')]),
                    ('03_Forces_and_Transmission.png','Effort and transmission',[('force','Peak |F| [N]'),('peak_hold_force','Hold-back [N]'),('transmission','Min angle [deg]')]),
                    ('04_Clearance_and_Access.png','Clearance and service access',[('clearance','Margin [mm]'),('access','UCA [mm]'),('elevation','Elevation [mm]'),('gap','Service gap [mm]')]),
                    ('05_Packaging_and_Material.png','Packaging and material',[('sweep','Swept [mm2]'),('length','Link length [mm]'),('link_mass','Link mass [kg]')])):
                    fig=Figure(figsize=(max(9,min(20,n*1.3)),max(5,len(metrics)*2.2)),dpi=120);FigureCanvasAgg(fig);handoff_metric_graph(fig,chosen,metrics,title);fig.savefig(graphs/filename)
                fig=Figure(figsize=(10,7),dpi=130);FigureCanvasAgg(fig);review_force_plot(fig,chosen);fig.savefig(graphs/'06_Force_and_Transmission_Curves.png')
                fig=Figure(figsize=(10,8),dpi=120);FigureCanvasAgg(fig);axes=fig.subplots(3,1,sharex=True)
                for r in chosen:
                    samples=r['all_metrics'].get('review_samples',[])
                    usable=[p for p in samples if p['angle']<=r['opening']+1e-8]
                    for ax,key,label in zip(axes,('seam','access','elevation'),('TAB/BAB gap [mm]','UCA margin [mm]','Elevation margin [mm]')):
                        ax.plot([p['angle'] for p in usable],[p[key] if p[key] is not None else float('nan') for p in usable],label=r['name']);ax.set_ylabel(label);ax.grid(alpha=.2)
                axes[0].legend(fontsize=8);axes[-1].set_xlabel('TAB opening [deg]');fig.suptitle('Geometry versus opening — raw scan usable range');fig.tight_layout();fig.savefig(graphs/'07_Geometry_Curves.png')
                handoff_html(dest/'OPEN_COMPARISON.html',rows,cfg,(dest/'App'/'START_HERE.txt').is_file())
                (dest/'START_HERE.txt').write_text('TAB Hinge V32.15 | Engineering handoff\n\n1. Open OPEN_COMPARISON.html in any browser for readable engineering tables.\n2. Tables: all candidates, scoring, issues, motion and force curves, GIF manifest (Excel-compatible CSV).\n3. Graphs: engineering measurements and curves for the selected top-ranked candidates.\n4. Animations: one folder per top candidate. first_collision.gif stops before the first sampled physical contact over the entire intended kinematic branch; no comparison waivers or markers. full_kinematic.gif shows full reach with red contact, orange clearance, grey ignored markers. Zero-opening is a static closed pose. Near-closed and finite sampling do not guarantee continuous clearance.\n5. App: '+('included, see App/START_HERE.txt. Contains private geometry and all saved designs; share only with authorized teammates.' if (dest/'App'/'START_HERE.txt').is_file() else 'not requested or incomplete; see export issues.')+'\n6. Data: exact exported comparison measurements and settings.\n\nRaw scan metrics and GIF full-branch extents can differ. Full kinematic reach is limited by the existing 180-degree solver horizon. Force is quasi-static per hinge. Rankings use adjusted score with complete coverage first, not an engineering approval.\n\nExport errors / skips:\n'+('\n'.join(errors) if errors else 'None'),encoding='utf-8')
                archive=shutil.make_archive(str(dest),'zip',root_dir=dest.parent,base_dir=dest.name)
                self.review_status.set('Handoff exported: '+archive)
                messagebox.showinfo('Export complete',archive+'\n\nFolder: '+str(dest)+('\n\nPartial export issues:\n'+'\n'.join(errors) if errors else ''),parent=self.review_window)
            except Exception as exc:messagebox.showerror('Export comparison',str(exc),parent=self.review_window)
        def review_export(self):
            path=self.folder/'TAB_Hinge_Candidate_Evaluation_V32_10.csv'
            try:
                cols=self.review_cols+['raw_coverage','details','ignored_keys','reasons','raw_points','adjusted_points','adjusted_metrics','all_metrics']
                with path.open('w',newline='',encoding='utf-8-sig') as f:
                    writer=csv.DictWriter(f,fieldnames=cols,extrasaction='ignore');writer.writeheader()
                    for r in self.review_records():writer.writerow({k:json.dumps(v,default=str) if isinstance(v,(dict,list)) else v for k,v in r.items()})
                self.review_status.set('Exported '+str(path))
            except OSError as e:messagebox.showerror('Export',str(e),parent=self.review_window)
    return Viewer



# V32.11: review-only visual exceptions and shared project load inputs.
REVIEW_GREY = '#808080'

def validated_load_inputs(mass,hinges,cy='',cz=''):
    mass=float(mass);n=float(hinges)
    if not math.isfinite(mass) or mass<=0:raise ValueError('TAB mass must be positive and finite.')
    if not math.isfinite(n) or n<1 or not n.is_integer():raise ValueError('Hinge count must be a positive integer.')
    cy=str(cy if cy is not None else '').strip();cz=str(cz if cz is not None else '').strip()
    if bool(cy)!=bool(cz):raise ValueError('Enter both vehicle CG coordinates or leave both blank.')
    if cy and not all(math.isfinite(float(v)) for v in (cy,cz)):raise ValueError('CG coordinates must be finite.')
    return dict(mass=str(mass),hinges=str(int(n)),cy=str(float(cy)) if cy else '',cz=str(float(cz)) if cz else '')

def review_pair_ignored(pair,global_exceptions,local_exceptions):
    key='pair:'+pair
    return key in global_exceptions or key in local_exceptions

def review_marker_groups(rows,ignored):
    result={'contact':[],'clearance':[],'ignored':[]}
    for row in rows:
        kind='ignored' if row['pair'] in ignored else 'contact' if row['kind']=='Contact / overlap' else 'clearance'
        result[kind].extend(row.get('points',[]))
    return result

def review_scan_marker_groups(marks,ignored):
    normal=[];grey=[]
    for angle,point,hits in marks:
        if not hits:continue
        (grey if all(k in ignored for k in hits) else normal).append(point)
    return normal,grey

def add_visual_load_tools(app,Base):
    tk,ttk,core=app.tk,app.ttk,app.core
    from tkinter import messagebox
    class Viewer(Base):
        def __init__(self,root,folder=None):
            super().__init__(root,folder)
            root.title('Blue Sky Solar | TAB hinge V32.15 — engineering handoff')
            try:
                values=validated_load_inputs(self.rc.get('mass',25),self.rc.get('hinges',2),self.rc.get('cy',''),self.rc.get('cz',''))
            except (TypeError,ValueError):values=validated_load_inputs(25,2)
            self.load_values=values
            self.load_vars={k:tk.StringVar(master=root,value=v) for k,v in values.items()}
            self.load_edit={k:tk.StringVar(master=root,value=v) for k,v in values.items()}
            p=ttk.Frame(self.setup_pages,padding=6);self.setup_pages.add(p,text='Mass / CG');self.load_page=p
            ttk.Label(p,text='TAB mass and centre of gravity',font=('Segoe UI',11,'bold')).pack(anchor='w')
            for label,key in [('Total TAB mass [kg]','mass'),('Hinges sharing load','hinges'),('CG vehicle Y [mm]','cy'),('CG vehicle Z [mm]','cz')]:
                row=self.row(p);ttk.Label(row,text=label,width=26).pack(side='left');ttk.Entry(row,textvariable=self.load_edit[key],width=13).pack(side='left')
            ttk.Label(p,text='Enter the closed-position CG in calibrated vehicle Y/Z coordinates. Leave both blank to use the length-weighted TAB skin centre. The same project-wide inputs are used for all comparison force calculations and the graph window.',wraplength=395,justify='left').pack(anchor='w',pady=5)
            ttk.Button(p,text='Apply mass / CG',command=self.apply_load_inputs).pack(anchor='w')
            ttk.Button(p,text='Show / hide CG on plot',command=self.toggle_setup_cg).pack(anchor='w',pady=4)
            self.show_setup_cg=False
            self.setup_cg_artist,=self.ax.plot([],[],marker='+',ls='none',color='#475569',ms=13,mew=2,zorder=88,label='Setup CG')
            self.setup_cg_artist.set_visible(False)
            self.review_grey_artist,=self.ax.plot([],[],marker='x',ls='none',color=REVIEW_GREY,ms=12,mew=2.5,zorder=82)
            self.review_grey_scan,=self.ax.plot([],[],marker='x',ls='none',color=REVIEW_GREY,ms=4,mew=1,zorder=9)
            self.review_grey_artist.set_visible(False);self.review_grey_scan.set_visible(False)
            ttk.Label(self.global_plot_panel,text='Red: contact | Orange: low clearance | Grey: ignored for comparison (still fails)',wraplength=410,foreground='#666666').pack(anchor='w')
            self.refresh()

        def open_load_setup(self):
            for tab in self.tabs.tabs():
                if 'Setup' in self.tabs.tab(tab,'text') or 'Requirements' in self.tabs.tab(tab,'text'):
                    self.tabs.select(tab);break
            self.setup_pages.select(self.load_page)
            self.root.lift()

        def apply_load_inputs(self):
            if self.review_busy:return messagebox.showinfo('Mass / CG','Finish the active comparison scan before changing load assumptions.',parent=self.root)
            try:values=validated_load_inputs(*(self.load_edit[k].get() for k in ('mass','hinges','cy','cz')))
            except (ValueError,TypeError) as e:return messagebox.showerror('Mass / CG',str(e),parent=self.root)
            changed=values!=self.load_values
            self.load_values=values;self.rc.update(values);self.review_save()
            for k,v in values.items():self.load_vars[k].set(v);self.load_edit[k].set(v)
            if changed:
                # Previously computed force scores no longer correspond to these assumptions.
                for item in self.review_results.values():
                    r=item.get('metrics',{});r['review_peak_force']=None;r['review_force_rows']=[];r['review_force_error']='Mass / CG changed; rescan comparison.'
                if self.review_window is not None and self.review_window.winfo_exists():
                    self.review_render();self.review_status.set('Mass / CG updated. Rescan all to recompute force scores.')
            self.refresh()
            if getattr(self,'_graph',None) is not None:self.update_graphs(force=True)
            self.status.set('Project mass / CG saved. Rescan comparison if the inputs changed.')

        def toggle_setup_cg(self):
            self.show_setup_cg=not self.show_setup_cg;self.refresh()

        def setup_cg(self):
            vals=self.load_values
            if vals['cy']:return core.drawing([float(vals['cy']),float(vals['cz'])],self.c19)
            np=core.np
            tab=[q for k,q in self.curves.items() if self.assignment.get(k)=='TAB' and len(q)>1]
            if not tab:return None
            mids=np.vstack([(q[1:]+q[:-1])/2 for q in tab]);lengths=np.concatenate([np.linalg.norm(np.diff(q,axis=0),axis=1) for q in tab])
            return (mids*lengths[:,None]).sum(axis=0)/lengths.sum() if lengths.sum()>0 else None

        def review_active_exceptions(self):
            cfg=getattr(self,'rc',{});glob=cfg.get('global',{});local={}
            m=getattr(self,'mechanism',None);name=getattr(self,'active_design',None)
            # Never use library selection as identity. Match the actual active geometry.
            if m is not None and name:
                matches=[d for d in self.designs if d.get('name')==name and d.get('mode')==m.mode and d.get('points')==m.serial() and (d.get('signature')==self.signature() or (d.get('geometry_snapshot') or {}).get('geometry_hash')==self.geometry_hash and (d.get('geometry_snapshot') or {}).get('assignments')==self.assignment and sorted((d.get('geometry_snapshot') or {}).get('deleted',[]))==sorted(self.deleted))]
                if len(matches)==1:local=cfg.get('exceptions',{}).get(review_id(matches[0]),{})
            return glob,local

        def review_ignored_pairs(self):
            glob,local=self.review_active_exceptions()
            return {k[5:] for k in set(glob)|set(local) if k.startswith('pair:')}

        def draw_collision_labels(self):
            super().draw_collision_labels()
            ignored=self.review_ignored_pairs()
            grey=False
            for art in self._collision_labels:
                gid=art.get_gid() or ''
                if gid.startswith('collision-'):
                    grey=gid[10:] in ignored
                    if grey:
                        art.set_color(REVIEW_GREY);art.set_text(art.get_text()+'\nIGNORED FOR COMPARISON')
                        if art.get_bbox_patch() is not None:art.get_bbox_patch().set_edgecolor(REVIEW_GREY)
                        if art.arrow_patch is not None:art.arrow_patch.set_color(REVIEW_GREY)
                elif grey and hasattr(art,'set_color'):art.set_color(REVIEW_GREY)

        def live_check(self,r):
            super().live_check(r)
            if not hasattr(self,'review_grey_artist'):return
            rows=getattr(self,'_live_rows',[]);ignored=self.review_ignored_pairs();groups=review_marker_groups(rows,ignored)
            np=core.np
            for art,key in [(self.contact_artist,'contact'),(self.near_artist,'clearance'),(self.review_grey_artist,'ignored')]:
                pts=groups[key];art.set_data(*np.asarray(pts).T if pts else ([],[]));art.set_visible(bool(pts))
            count=sum(row['pair'] in ignored for row in rows)
            if count:
                self.quick_collision.set(f'FAIL: {len(rows)} pairs ({count} ignored for comparison)')
                self._live_message=f'{len(rows)} failing pairs; {count} ignored for comparison, {len(rows)-count} unresolved'
                self.update_collision_tables()

        def update_collision_tables(self):
            super().update_collision_tables()
            if not hasattr(self,'rc'):return
            ignored=self.review_ignored_pairs()
            for tree in getattr(self,'_collision_tables',[]):
                if not tree.winfo_exists():continue
                tree.tag_configure('review_ignored',foreground=REVIEW_GREY)
                for key in ignored:
                    if tree.exists(key):
                        vals=list(tree.item(key,'values'))
                        if len(vals)>4 and 'ignored for comparison' not in vals[4]:vals[4]+=' (ignored for comparison)'
                        tree.item(key,values=vals,tags=('review_ignored',))

        def review_save(self):
            super().review_save()
            if hasattr(self,'review_grey_artist'):self.refresh()

        def refresh(self,*args):
            super().refresh(*args)
            if not hasattr(self,'review_grey_scan'):return
            ignored=self.review_ignored_pairs();np=core.np
            r=getattr(self,'scan_result',None)
            normal,grey=review_scan_marker_groups(r.get('marks',[]) if r else [],ignored)
            self.hit_artist.set_data(*np.asarray(normal).T if normal else ([],[]))
            self.review_grey_scan.set_data(*np.asarray(grey).T if grey else ([],[]))
            self.review_grey_scan.set_visible(bool(grey) and self.hit_artist.get_visible())
            self.setup_cg_artist.set_visible(False)
            if self.show_setup_cg and self.vis['TAB'].get():
                try:
                    com=self.setup_cg();pose=self.current()
                    if com is not None and pose is not None:
                        R,T=pose[:2];point=R@com+T;self.setup_cg_artist.set_data([point[0]],[point[1]]);self.setup_cg_artist.set_visible(True)
                except (ValueError,TypeError,AttributeError,IndexError):pass
            self.canvas.draw_idle()
    return Viewer



# V32.12: bulk exception semantics and non-destructive failure preview.
def review_exception_keys(failures):
    return list(dict.fromkeys(f['key'] for f in failures if not f['key'].startswith('scan:')))

def review_change_exceptions(store,keys,reason=None,restore=False):
    keys=[k for k in dict.fromkeys(keys) if not k.startswith('scan:')]
    if not restore and (not isinstance(reason,str) or not reason.strip()):
        raise ValueError('An engineering reason is required.')
    for k in keys:
        if restore:store.pop(k,None)
        else:store[k]=reason.strip()
    return len(keys)

def review_preview_angle(f,r):
    if f.get('angle') is not None:return float(f['angle'])
    s=r.get('settings',{});sign=1 if review_intended_end(s)>=0 else -1
    k=f['key'];path=r.get('review_lift_path') or r.get('opening_path') or {};b=r.get('best') or {}
    if k=='path':
        a=path.get('first_angle')
        if a is None:a=path.get('worst_angle')
        return None if a is None else float(a)
    if k=='direction':return sign*.5
    if k=='opening':
        samples=r.get('review_samples') or [];usable=[]
        for row in samples:
            if row['contact']:break
            usable.append(row)
        return sign*float(usable[-1]['angle'] if usable else 0) if samples else sign*float(b.get('safe',0))
    if k.startswith('reach:'):
        branch=next((x for x in r.get('branches',[]) if x.get('direction')==k[6:]),None)
        return None if branch is None else float(branch.get('reach',0))
    if k in ('access','goal:access','goal:elevation'):
        usable=[]
        for row in r.get('review_samples') or []:
            if row['contact']:break
            if row['angle']<=90.+1e-8:usable.append(row)
        return sign*float(usable[-1]['angle']) if usable else sign*90.
    if k=='goal:change_point':return sign*float((r.get('kinematic_limit') or {}).get('reach',0))
    return None

def review_preview_shape(ax,shape,color,width=1.3,alpha=1.,label=None):
    if shape is None or shape.is_empty:return
    kind=shape.geom_type
    if kind=='Polygon':
        x,y=shape.exterior.xy;ax.plot(x,y,color=color,lw=width,alpha=alpha,label=label)
        for ring in shape.interiors:
            x,y=ring.xy;ax.plot(x,y,color=color,lw=width,alpha=alpha)
    elif kind in ('LineString','LinearRing'):
        x,y=shape.xy;ax.plot(x,y,color=color,lw=width,alpha=alpha,label=label)
    elif kind=='Point':ax.plot([shape.x],[shape.y],marker='o',color=color,ls='none',alpha=alpha,label=label)
    elif hasattr(shape,'geoms'):
        for i,g in enumerate(shape.geoms):review_preview_shape(ax,g,color,width,alpha,label if i==0 else None)

def review_draw_preview(core,ax,design,snapshot,curves,geometry_hash,r,f,ignored=False,zoom=False):
    from types import SimpleNamespace
    ax.clear()
    if snapshot is None or snapshot.get('geometry_hash')!=geometry_hash or snapshot.get('scale')!=core.SCALE:
        raise ValueError('Matching saved geometry is unavailable. Rescan with common current setup.')
    assignments=snapshot['assignments'];deleted=set(snapshot.get('deleted',[]))
    if set(assignments)!=set(curves) or not deleted<=set(curves):
        raise ValueError('Saved curve classifications no longer match. Rescan.')
    s=r.get('settings') or {}
    if not s or not r.get('total') or r.get('batch_error'):raise ValueError('No usable scan. Rescan first.')
    a=review_preview_angle(f,r)
    if a is None:raise ValueError('This is a design-wide constraint, not a recorded failure at a particular angle.')
    m=core.Mechanism(design['mode'],design['points']);solved=m.solve_tab(a)
    if solved is None:raise ValueError(f'TAB angle {a:.3f} deg is kinematically unreachable.')
    pose=solved[1];R,T=pose[:2];np=core.np
    source=SimpleNamespace(curves={k:v for k,v in curves.items() if k not in deleted},assignment=assignments,collision_cache=None)
    geo=core.App.collision_geometry(source);engine=core.Engine19(geo);engine.mechanism=m
    for k,q in source.curves.items():
        group=assignments[k]
        if group=='Unassigned' and not s.get('unassigned'):continue
        q=np.asarray(q);q=q@R.T+T if group=='TAB' else q
        ax.plot(q[:,0],q[:,1],color=core.COLORS.get(group,'#aaaaaa'),lw=1.3,alpha=.65)
    for key,(_,shape) in engine.moving_link_geometries(pose,m,s).items():
        review_preview_shape(ax,shape,'#334155',2.,.8)
    for k,p in pose[3].items():
        ax.plot([p[0]],[p[1]],'o',color='#334155',ms=4)
        ax.annotate(k,p,xytext=(3,3),textcoords='offset points',fontsize=8)
    status=f'TAB {a:.3f} deg — {f["label"]}'
    if f['key'].startswith('pair:'):
        pair=f['key'][5:];_,hits,values,pairs=engine.collision_measure(pose,a,s,m)
        if pair not in pairs:raise ValueError('This pair is not checked at the recorded pose. Rescan to refresh.')
        x,y=pairs[pair];gap=float(values[pair]);required=core.required_clearance(pair,s)
        contact=x.intersects(y) or gap<=1e-7
        color=REVIEW_GREY if ignored else '#dc2626' if contact else '#d97706'
        review_preview_shape(ax,x,color,2.8,.9,'Selected component 1')
        review_preview_shape(ax,y,'#7c3aed',2.4,.9,'Selected component 2')
        from shapely.ops import nearest_points
        if contact:
            points,_=core.contact_locations(x,y)
        else:points=[]
        if not points:points=[tuple(p.coords[0]) for p in nearest_points(x,y)]
        pts=np.asarray(points,float)
        ax.plot(pts[:,0],pts[:,1],marker='x',ls='none',color=color,ms=12,mew=2.7,zorder=20)
        ax.plot(pts[:,0],pts[:,1],marker='o',ls='none',mfc='none',mec='#7c3aed',ms=19,mew=1.5,zorder=21)
        if not contact and len(pts)==2:ax.plot(pts[:,0],pts[:,1],ls='--',color='#7c3aed',lw=1.4)
        if zoom:
            center=pts.mean(axis=0);span=max(45.,float(np.ptp(pts,axis=0).max())*1.6)
            ax.set_xlim(center[0]-span,center[0]+span);ax.set_ylim(center[1]-span,center[1]+span)
        status+=f'\nGap {gap:.3f} mm / required {required:g} mm | '+('FAIL' if pair in hits else 'Not failing on reproduced pose; rescan')
        if ignored:status+=' | ignored for comparison only'
    else:status+='\nReference pose for design constraint; no specific contact pair.'
    ax.set_title(status,fontsize=9,wrap=True);ax.set_aspect('equal',adjustable='box');ax.grid(True,alpha=.2)
    ax.set_xlabel('Drawing coordinates (mm)');ax.set_ylabel('Drawing coordinates (mm)')
    return status



# V32.13: operational comparison metrics, distinct from the strict optimizer.
REVIEW_EXPLANATIONS={
 'opening':'Last sampled, contact-free pose on the intended opening branch. Later physical contact caps travel. Below target loses points; low clearance alone does not cap it.',
 'clearance':'Worst checked gap minus its required clearance, within usable travel. Zero meets the requirement; negative values lose points smoothly. Initial grace and configured exemptions still apply.',
 'access':'Vehicle Y margin of the hinge-side TAB edge relative to the UCA target, at min(90 deg, usable opening). Positive is farther inboard. Requires calibrated clevis coordinates.',
 'seam':'Minimum of the measured TAB/BAB separations at 1, 5 and 10 degrees that are inside usable travel. Larger is better; a short opening cannot earn extra opening points.',
 'force':'Maximum absolute quasi-static hand-path force per hinge during usable travel; smaller is better. Includes hold-back force; mass/CG from Setup, no friction or springs.',
 'transmission':'Smallest sampled transmission angle within usable travel. Larger is generally better; low values indicate poor transmission or proximity to a toggle.',
 'elevation':'Lowest TAB height minus the BAB rim and requested elevation margin at min(90 deg, usable opening). Positive meets the target.',
 'reach':'Sampled kinematic TAB reach on the intended branch, independent of physical collision; reserve beyond the target reduces lock-out risk.',
 'sweep':'Convex-hull swept area of TAB over usable sampled poses, not actual occupied volume. Smaller favours compactness.',
 'gap':'Local TAB/BAB service gap at min(90 deg, usable opening), measured in the configured service window. Larger is better.',
 'length':'Total moving rigid-link material length, including routed members where applicable; a proxy for material and mass. Smaller is better.'}

def review_intended_end(s):
    sign=1 if float(s.get('v19',{}).get('direction',1))>=0 else -1
    preferred=float(s.get('hi' if sign>0 else 'lo',0))
    if preferred:return preferred
    return float(s.get('lo' if sign>0 else 'hi',0))

def review_operating_samples(core,m,geo,s):
    np=core.np;engine=core.Engine19(geo);engine.mechanism=m
    end=review_intended_end(s);sign=1 if end>=0 else -1
    n=max(1,math.ceil(abs(end)/min(.5,float(s.get('step',.5)))))
    angles=set(float(a) for a in np.linspace(0,abs(end),n+1))
    angles.update(a for a in (.1,.5,1.,5.,10.,90.) if a<=abs(end))
    lift=float(s.get('v19',{}).get('initial_lift_deg',5.))
    if 0<lift<=abs(end):angles.add(lift)
    samples=[];c=s['v19'];tab0=geo['TAB'];bab=geo.get('BAB')
    for mag in sorted(angles):
        a=sign*mag;solved=m.solve_tab(a)
        if solved is None:break
        pose=solved[1];_,hits,values,pairs=engine.collision_measure(pose,a,s,m)
        contact=[k for k in hits if values.get(k,float('inf'))<=1e-7 or pairs[k][0].intersects(pairs[k][1])]
        margins={k:float(v)-core.required_clearance(k,s) for k,v in values.items()}
        tab=engine.tab_shape(pose)
        access=core.edge_access(tab0,pose,c) if c.get('calibrated') else None
        _,gap=core.access_metrics(tab,bab,c)
        elevation=core.elevation_metrics(tab,bab,c)
        # Store vertices of each pose's convex hull; union of hull vertices gives the swept hull.
        hull=tab.convex_hull
        if hull.geom_type=='Polygon':vertices=list(hull.exterior.coords)
        elif hasattr(hull,'coords'):vertices=list(hull.coords)
        else:vertices=[]
        samples.append(dict(angle=mag,tab=a,contact=contact,hits=list(hits),margins=margins,
            q=review_number(pose[4]),access=(access or {}).get('access'),gap=gap,
            elevation=elevation.get('elevation_margin'),seam=float(tab.distance(bab)) if bab is not None else None,hull=[list(p) for p in vertices]))
    return samples

def review_operating_metrics(r,core,ignored=()):
    samples=r.get('review_samples')
    if not samples:return None
    ignored=set(ignored);usable=[];stop=None
    for row in samples:
        contacts=[k for k in row['contact'] if 'pair:'+k not in ignored]
        if contacts:
            stop=dict(angle=row['angle'],tab=row['tab'],pairs=contacts);break
        usable.append(row)
    opening=float(usable[-1]['angle']) if usable else 0.
    service=next((p for p in reversed(usable) if p['angle']<=90.+1e-8),None)
    margins=[v for p in usable for k,v in p['margins'].items() if 'pair:'+k not in ignored]
    q=[p['q'] for p in usable if p['q'] is not None]
    seam=[p['seam'] for p in usable if any(abs(p['angle']-a)<1e-7 for a in (1,5,10)) and p['seam'] is not None]
    rows=r.get('review_force_rows') or []
    force=[abs(p['force']) for p in rows if p['angle']<=opening+1e-8 and p['force'] is not None] if opening>0 else []
    from shapely.geometry import MultiPoint
    vertices=[v for p in usable for v in p.get('hull',[])]
    sweep=float(MultiPoint(vertices).convex_hull.area) if vertices else None
    return dict(opening=opening,clearance=min(margins) if margins else None,
        access=service['access'] if service else None,seam=min(seam) if seam else None,
        force=max(force) if force else None,transmission=min(q) if q else None,
        elevation=service['elevation'] if service else None,
        reach=(samples[-1]['angle'] if not r.get('kinematic_limit') else
            (r['kinematic_limit'].get('branches',{}).get('CCW' if samples[-1]['tab']>=0 else 'CW',{}).get('reach',r['kinematic_limit'].get('reach')))),
        sweep=sweep,gap=service['gap'] if service else None,length=r.get('v19_metrics',{}).get('length'),
        service_angle=service['angle'] if service else None,stop=stop)

def review_assessment(r,ignored=()):
    if r.get('batch_error'):return 'SCAN ERROR'
    if not r.get('review_samples'):return 'RESCAN'
    ignored=set(ignored);lip=float(r.get('settings',{}).get('v19',{}).get('initial_lift_deg',5.))
    path=r.get('review_lift_path') or r.get('opening_path') or {}
    if (path.get('first_angle') is not None and 'path' not in ignored) or (r.get('review_direction_failed',r.get('direction_failed',False)) and 'direction' not in ignored):
        return 'INITIAL LIFT ISSUE'
    for row in r['review_samples']:
        if any('pair:'+k not in ignored for k in row['contact']):
            return 'INITIAL CONTACT' if row['angle']<=lip+1e-8 else 'CONTACT-LIMITED'
    return 'RATED'

def review_issue_kind(f,r):
    k=f['key'];samples=r.get('review_samples') or []
    if k.startswith('scan:'):return 'Scan issue'
    if k in ('path','direction'):return 'Initial lift issue'
    if k.startswith('pair:'):
        contact=[p['angle'] for p in samples if k[5:] in p['contact']]
        if contact:
            return 'Initial contact' if min(contact)<=float(r.get('settings',{}).get('v19',{}).get('initial_lift_deg',5.))+1e-8 else 'Opening limit'
        return 'Clearance score' if samples else 'Stored violation'
    if k=='opening' or k.startswith('reach:'):return 'Opening score'
    return 'Criterion / constraint'

def review_rank(records):
    return sorted([r for r in records if r.get('adjusted') is not None and r.get('all_metrics',{}).get('review_samples')],
        key=lambda r:(r.get('coverage',0)>=99.999,r['adjusted']),reverse=True)

def review_force_plot(fig,records):
    fig.clear();a=fig.add_subplot(211);b=fig.add_subplot(212,sharex=a)
    plotted=0
    for r in records:
        rows=r.get('all_metrics',{}).get('review_force_rows') or []
        if not rows:continue
        end=float(r.get('opening') or 0);x=[p['angle'] for p in rows]
        force=[p['force'] if p['force'] is not None else float('nan') for p in rows]
        trans=[p['transmission'] if p['transmission'] is not None else float('nan') for p in rows]
        line,=a.plot(x,[v if q<=end+1e-8 else float('nan') for q,v in zip(x,force)],label=r['name'])
        color=line.get_color()
        a.plot(x,[v if q>=end-1e-8 else float('nan') for q,v in zip(x,force)],ls='--',color=color,alpha=.65)
        b.plot(x,[v if q<=end+1e-8 else float('nan') for q,v in zip(x,trans)],color=color)
        b.plot(x,[v if q>=end-1e-8 else float('nan') for q,v in zip(x,trans)],ls='--',color=color,alpha=.65)
        plotted+=1
    a.axhline(0,color='#888888',lw=.8);a.set_ylabel('Hand force / hinge [N]')
    b.axhline(30,color='#888888',lw=.8,ls=':');b.set_ylabel('Transmission [deg]');b.set_xlabel('TAB opening [deg]')
    for ax in (a,b):ax.grid(True,alpha=.25)
    if plotted:a.legend(fontsize=8,loc='best')
    else:a.text(.5,.5,'Rescan candidates to compute force curves',ha='center',transform=a.transAxes)
    a.set_title('Solid: raw usable travel | dashed: beyond physical contact limit',fontsize=10)
    fig.tight_layout()
    return plotted

def review_gif_ranges(record):
    """Raw scanned opening and independent, same-direction kinematic reach."""
    r=record['all_metrics'];s=r['settings'];sign=1 if review_intended_end(s)>=0 else -1
    branch=(r.get('kinematic_limit') or {}).get('branches',{}).get('CCW' if sign>0 else 'CW')
    raw=review_number(record.get('opening'))
    if raw is None:raise ValueError('Raw opening missing; rescan candidates.')
    full=review_number((branch or {}).get('reach'))
    if full is None:raise ValueError('Intended-direction kinematic reach missing; rescan candidates.')
    return [('first_collision',max(0.,min(180.,raw))),('full_kinematic',max(0.,min(180.,full)))]

def review_gif_angles(opening,metrics,full=False):
    """Include near-closed samples, endpoints, and known changes in violation status."""
    opening=float(opening)
    if opening<=0:return [0.]
    n=max(32,min(90,math.ceil(opening/2.)))
    angles={opening*i/n for i in range(n+1)}
    if full:
        s=metrics.get('settings',{});c=s.get('v19',{})
        for a in (.1,.5,1.,2.,3.,5.,10.,float(c.get('closed_grace_deg',5.)),float(c.get('initial_lift_deg',5.))):
            if 0<a<opening:angles.add(a)
        prev=None
        for row in metrics.get('review_samples',[]):
            a=float(row['angle'])
            if a>opening:break
            current=(tuple(sorted(row.get('contact',[]))),tuple(sorted(row.get('hits',[]))))
            if current!=prev:
                angles.add(a);prev=current
    return sorted(angles)

def review_gif_marker_data(core,engine,m,pose,angle,s,ignored):
    """Recompute checks at this rendered pose; do not reuse stale scan points."""
    from shapely.ops import nearest_points
    _,hits,values,pairs=engine.collision_measure(pose,angle,s,m)
    groups={'contact':[],'clearance':[],'ignored':[]};counts={k:0 for k in groups}
    for key in hits:
        if key not in pairs:continue
        x,y=pairs[key];gap=float(values[key]);contact=x.intersects(y) or gap<=1e-7
        kind='ignored' if 'pair:'+key in ignored else 'contact' if contact else 'clearance'
        if contact:points,_=core.contact_locations(x,y)
        else:points=[tuple(p.coords[0]) for p in nearest_points(x,y)]
        if not points:points=[tuple(p.coords[0]) for p in nearest_points(x,y)]
        groups[kind].extend(points);counts[kind]+=1
    return groups,counts

def review_make_gif(core,design,snapshot,curves,geom_hash,metrics,opening,path,mode='first_collision',ignored=()):
    from matplotlib.figure import Figure
    from matplotlib.backends.backend_agg import FigureCanvasAgg
    from matplotlib.lines import Line2D
    from PIL import Image
    from types import SimpleNamespace
    if mode not in ('first_collision','full_kinematic'):raise ValueError('Unknown GIF mode.')
    full=mode=='full_kinematic';opening=float(opening);ignored=set(ignored)
    if not math.isfinite(opening) or not 0<=opening<=180.:raise ValueError('Invalid GIF opening range.')
    if not snapshot or snapshot.get('geometry_hash')!=geom_hash or snapshot.get('scale')!=core.SCALE:raise ValueError('Matching geometry snapshot unavailable.')
    np=core.np;m=core.Mechanism(design['mode'],design['points']);s=metrics['settings']
    assignments=snapshot['assignments'];deleted=set(snapshot.get('deleted',[]))
    if set(assignments)!=set(curves) or not deleted<=set(curves):raise ValueError('Geometry classification changed.')
    sign=1 if review_intended_end(s)>=0 else -1
    # The full GIF uses the actual closed-connected inverse branch, not the configured scan limit.
    # Some sampled endpoints can be numerically marginal; back off to the last solved pose.
    angles=review_gif_angles(opening,metrics,full);poses=[];solved_angles=[]
    for a in angles:
        q=m.solve_tab(sign*float(a))
        if q is None:
            if not full or not poses:raise ValueError(f'Animation pose {a:.4f} deg unreachable; rescan.')
            lo,hi=solved_angles[-1],float(a);best=poses[-1]
            for _ in range(20):
                mid=(lo+hi)/2.;test=m.solve_tab(sign*mid)
                if test is None:hi=mid
                else:lo=mid;best=test[1]
            if lo>solved_angles[-1]+1e-6:solved_angles.append(lo);poses.append(best)
            break
        solved_angles.append(float(a));poses.append(q[1])
    if not poses:raise ValueError('Closed pose unavailable.')
    source=SimpleNamespace(curves={k:q for k,q in curves.items() if k not in deleted},assignment=assignments,collision_cache=None)
    engine=core.Engine19(core.App.collision_geometry(source));engine.mechanism=m
    if not full:
        for i,(a,pose) in enumerate(zip(solved_angles,poses)):
            _,hits,values,pairs=engine.collision_measure(pose,sign*a,s,m)
            contacts=[k for k in hits if values[k]<=1e-7 or pairs[k][0].intersects(pairs[k][1])]
            if contacts:
                # A closed-position contact still gets a clearly labelled static image.
                keep=max(1,i);solved_angles=solved_angles[:keep];poses=poses[:keep];break
    actual=solved_angles[-1]
    parts=[np.asarray(q) for k,q in source.curves.items() if assignments[k]!='Unassigned' or s.get('unassigned')]
    tab=[np.asarray(q) for k,q in source.curves.items() if assignments[k]=='TAB']
    bounds=np.vstack(parts+[q@p[0].T+p[1] for p in poses for q in tab]+[np.asarray(list(p[3].values())) for p in poses])
    lo=bounds.min(axis=0);hi=bounds.max(axis=0);pad=max(10.,float(max(hi-lo))*.08)
    fig=Figure(figsize=(7.2,5.2),dpi=100);canvas=FigureCanvasAgg(fig);ax=fig.add_subplot(111);images=[]
    fig.subplots_adjust(left=.11,right=.96,bottom=.18 if full else .13,top=.83)
    colors={'contact':'#dc2626','clearance':'#d97706','ignored':'#808080'}
    if full:
        fig.legend(handles=[Line2D([0],[0],marker='x',color=colors[k],ls='none',ms=8,mew=2,label=label) for k,label in [('contact','Contact / overlap'),('clearance','Low clearance'),('ignored','Ignored in comparison')]],loc='lower center',bbox_to_anchor=(.5,.015),ncol=3,fontsize=8)
    for angle,pose in zip(solved_angles,poses):
        ax.clear();R,T=pose[:2]
        for k,q in source.curves.items():
            if assignments[k]=='Unassigned' and not s.get('unassigned'):continue
            q=np.asarray(q);q=q@R.T+T if assignments[k]=='TAB' else q
            ax.plot(q[:,0],q[:,1],color=core.COLORS.get(assignments[k],'#999999'),lw=1.4)
        for _,shape in engine.moving_link_geometries(pose,m,s).values():review_preview_shape(ax,shape,'#334155',2.4)
        for pt in pose[3].values():ax.plot([pt[0]],[pt[1]],'o',color='#334155',ms=3)
        if full:
            groups,counts=review_gif_marker_data(core,engine,m,pose,sign*angle,s,ignored)
            for kind,points in groups.items():
                if points:
                    pts=np.asarray(points,float);ax.plot(pts[:,0],pts[:,1],marker='x',ls='none',color=colors[kind],ms=10,mew=2.3,zorder=30)
            note=f"Contact: {counts['contact']} | Clearance: {counts['clearance']} | Ignored: {counts['ignored']}"
            title='FULL KINEMATIC — diagnostic, may collide'
        else:
            note='Closed-only pose; no demonstrated opening' if actual<=0 else 'Stops before first sampled physical contact; comparison exceptions not applied'
            title='FIRST-COLLISION LIMIT — presentation'
        ax.set_xlim(lo[0]-pad,hi[0]+pad);ax.set_ylim(lo[1]-pad,hi[1]+pad);ax.set_aspect('equal',adjustable='box')
        ax.grid(True,alpha=.2);ax.set_title(f"{design.get('name','Candidate')} | TAB {angle:.1f} / {actual:.1f} deg\n{title}\n{note}",fontsize=9)
        canvas.draw();images.append(Image.fromarray(np.asarray(canvas.buffer_rgba()).copy()).convert('RGB'))
    # Closed-only candidates still receive a clearly labelled, static 0-degree GIF.
    frames=images+images[-2:0:-1] if len(images)>1 else images
    frames[0].save(path,save_all=True,append_images=frames[1:],duration=75 if len(frames)>1 else 1000,loop=0)
    return actual



# V32.15: first-contact animations and portable engineering handoff.
HANDOFF_COLUMNS=(
 ('rank','Rank'),('name','Candidate'),('mode','Topology'),('assessment','Operating assessment'),
 ('opening','Raw sampled opening [deg]'),('contact_stop','First contact within scan [deg]'),
 ('export_clear_opening','First-contact GIF extent [deg]'),('export_contact_angle','First contact across full branch [deg]'),
 ('reach','Kinematic reach [deg]'),('adjusted_opening','Adjusted comparison opening [deg]'),
 ('force','Peak absolute hand force / hinge [N]'),('peak_open_force','Peak opening force / hinge [N]'),
 ('peak_hold_force','Peak hold-back force / hinge [N]'),('transmission','Minimum transmission [deg]'),
 ('clearance','Worst clearance margin [mm]'),('initial_lift','Initial centroid lift [mm / 0.5 deg]'),
 ('seam','Initial seam gap [mm]'),('access','UCA access margin [mm]'),('elevation','TAB elevation margin [mm]'),
 ('gap','Service gap [mm]'),('service_angle','Service measurement angle [deg]'),
 ('sweep','Swept hull [mm2]'),('length','Moving link length [mm]'),('link_mass','Estimated link mass [kg]'),
 ('raw','Raw score /100'),('adjusted','Adjusted score /100'),('coverage','Adjusted data coverage [%]'),
 ('failures','Initial / scan issues'),('unresolved','Unresolved issues'),('notices','Score / limit notices'),
 ('ignored','Ignored issues'),('technical','Strict scan verdict'),('source','Scan source'),('step','Scan step [deg]'))

def handoff_csv(path,columns,rows):
    # Prefix formula-like user text, not numeric values, for spreadsheet safety.
    def cell(v):
        if isinstance(v,(dict,list,tuple)):v=json.dumps(v,default=str)
        if isinstance(v,str) and v.startswith(('=','+','-','@','\t','\r')):return "'"+v
        return v
    with path.open('w',newline='',encoding='utf-8-sig') as f:
        w=csv.writer(f);w.writerow([label for _,label in columns])
        for row in rows:w.writerow([cell(row.get(k)) for k,_ in columns])

def handoff_rows(records,ranked):
    ranks={r['ident']:i for i,r in enumerate(ranked,1)};out=[]
    for record in records:
        r=dict(record);r['rank']=ranks.get(r['ident']);m=r.get('all_metrics',{})
        rows=[q for q in m.get('review_force_rows',[]) if q['angle']<=float(r.get('opening') or 0)+1e-8 and q.get('force') is not None] if (r.get('opening') or 0)>0 else []
        r['peak_open_force']=max([0.]+[q['force'] for q in rows]) if rows else None
        r['peak_hold_force']=max([0.]+[-q['force'] for q in rows]) if rows else None
        r['initial_lift']=m.get('review_direction_dz')
        out.append(r)
    return sorted(out,key=lambda r:(r['rank'] is None,r['rank'] or 0,r['name']))

def handoff_html(path,rows,cfg,include_app=False):
    import html
    esc=lambda x:html.escape(str(x),quote=True)
    def display(x):
        if x is None:return '—'
        if isinstance(x,float):return f'{x:,.2f}' if math.isfinite(x) else '—'
        return esc(x)
    # Main table prioritizes engineering values, not merely scoring.
    groups=[
        ('Opening and motion',('rank','name','mode','assessment','opening','contact_stop','export_clear_opening','export_contact_angle','reach','adjusted_opening','initial_lift','transmission')),
        ('Forces and service access',('rank','name','force','peak_open_force','peak_hold_force','clearance','seam','access','elevation','gap','service_angle')),
        ('Packaging and material',('rank','name','sweep','length','link_mass')),
        ('Scores and diagnostics',('rank','name','raw','adjusted','coverage','failures','unresolved','notices','ignored','technical','source','step'))]
    labels=dict(HANDOFF_COLUMNS);tables=[]
    for title,keys in groups:
        head=''.join('<th>'+esc(labels[k])+'</th>' for k in keys)
        body=''.join('<tr>'+''.join('<td>'+display(r.get(k))+'</td>' for k in keys)+'</tr>' for r in rows)
        tables.append('<h2>'+esc(title)+'</h2><div class="scroll"><table><thead><tr>'+head+'</tr></thead><tbody>'+body+'</tbody></table></div>')
    criteria=''.join('<tr><td>'+esc(label)+'</td><td>'+esc(cfg.get('criteria',{}).get(k,{}).get('weight',w))+'</td><td>'+esc(cfg.get('criteria',{}).get(k,{}).get('target',t))+' '+esc(unit)+'</td><td>'+esc(REVIEW_EXPLANATIONS[k])+'</td></tr>' for k,label,t,w,op,unit in REVIEW_CRITERIA)
    mass=esc(cfg.get('mass','not set'));hinges=esc(cfg.get('hinges','not set'));cg=esc((cfg.get('cy',''),cfg.get('cz','')))
    page='''<!doctype html><html lang="en"><meta charset="utf-8"><title>TAB hinge engineering comparison</title><style>
    body{font:15px system-ui,sans-serif;color:#182333;background:#f6f8fb;margin:0 auto;padding:28px;max-width:1500px}h1{margin-bottom:4px}h2{margin-top:32px;font-size:20px}.scroll{overflow-x:auto;background:white;border:1px solid #d4dce6;border-radius:8px}table{border-collapse:collapse;width:100%;font-size:13px}th,td{padding:10px 12px;border-bottom:1px solid #e2e8f0;text-align:left;vertical-align:top}th{background:#25364d;color:white}td{font-variant-numeric:tabular-nums}tr:nth-child(even){background:#f1f5f9}a{color:#164e88}p{max-width:1000px} @media print{body{padding:0;background:white}table{font-size:9px}th,td{padding:4px}.scroll{overflow:visible}}
    </style><h1>TAB hinge engineering comparison</h1><p>Blue Sky Solar | V32.15 handoff</p>'''
    page+=f'<p>Project force assumptions: mass {mass} kg, {hinges} hinges, vehicle CG Y/Z {cg} mm (blank = estimated skin centre). See the raw measurements and actual service measurement angles; missing data is shown as —.</p>'
    page+='<p><a href="Tables/Engineering_Comparison.csv">Engineering comparison CSV</a> · <a href="Tables/Scoring_Details.csv">Scoring details CSV</a> · <a href="Graphs/">Graphs folder</a> · <a href="Animations/">Animations folder</a>'+(' · <a href="App/START_HERE.txt">Viewer instructions</a>' if include_app else '')+'</p>'
    page+='<p>Raw operating metrics are measured within the configured comparison scan. First-contact GIF extents are checked separately over the full kinematic branch for exported candidates. Adjusted scores can use exceptions; neither scoring nor animation certifies physical feasibility. Force is quasi-static per hinge. Service values at different angles are not directly equivalent.</p>'
    page+=''.join(tables)+'<h2>Scoring criteria</h2><div class="scroll"><table><thead><tr><th>Criterion</th><th>Weight</th><th>Target</th><th>Meaning</th></tr></thead><tbody>'+criteria+'</tbody></table></div></html>'
    path.write_text(page,encoding='utf-8')

def handoff_first_contact(core,design,snapshot,curves,geom_hash,metrics,extent):
    """Scan full intended branch, independent of comparison exceptions and target angle."""
    from types import SimpleNamespace
    if not snapshot or snapshot.get('geometry_hash')!=geom_hash or snapshot.get('scale')!=core.SCALE:raise ValueError('Matching geometry snapshot unavailable.')
    assignments=snapshot['assignments'];deleted=set(snapshot.get('deleted',[]))
    if set(assignments)!=set(curves) or not deleted<=set(curves):raise ValueError('Geometry classification changed.')
    source=SimpleNamespace(curves={k:q for k,q in curves.items() if k not in deleted},assignment=assignments,collision_cache=None)
    m=core.Mechanism(design['mode'],design['points']);engine=core.Engine19(core.App.collision_geometry(source));engine.mechanism=m
    s=metrics['settings'];sign=1 if review_intended_end(s)>=0 else -1
    extent=float(extent);n=max(1,math.ceil(extent/.5))
    angles=sorted({extent*i/n for i in range(n+1)}|{a for a in (.1,.25,.5,1.,2.,3.,5.) if a<=extent})
    last=0.
    def check(a):
        solved=m.solve_tab(sign*a)
        if solved is None:return None
        _,hits,values,pairs=engine.collision_measure(solved[1],sign*a,s,m)
        return [k for k in hits if values[k]<=1e-7 or pairs[k][0].intersects(pairs[k][1])]
    for a in angles:
        contacts=check(a)
        if contacts is None:return dict(opening=last,contact=None,pairs=[],reason='Solver stopped before advertised reach')
        if contacts:
            if a==0:return dict(opening=0.,contact=0.,pairs=contacts,reason='Contact at closed pose')
            low,high=last,a
            # Refine bracket of first sampled contact, without implying continuous proof.
            for _ in range(10):
                mid=(low+high)/2;result=check(mid)
                if result is None or result:high=mid
                else:low=mid
            return dict(opening=low,contact=high,pairs=contacts,reason='First sampled physical contact')
        last=a
    return dict(opening=last,contact=None,pairs=[],reason='No sampled physical contact before kinematic limit')

def handoff_app(viewer,folder,core):
    """Write a portable independent project snapshot without saving over the original."""
    import shutil,hashlib
    folder.mkdir(parents=True,exist_ok=True);src=viewer.folder/'TAB_Hinge_Section.csv'
    if hashlib.sha256(src.read_bytes()).hexdigest()!=viewer.geometry_hash:raise ValueError('Input CSV changed on disk; reopen project before exporting.')
    shutil.copy2(src,folder/src.name)
    shutil.copy2(Path(__file__).resolve(),folder/'TAB_Hinge_Viewer_V32_15_Standalone.py')
    snap=copy.deepcopy(viewer.snapshot());m=viewer.mechanism
    state=dict(snap,origin_csv_mm=viewer.origin.tolist(),pivot=viewer.pivot.tolist(),
        mechanism=None if m is None else {'mode':m.mode,'points':m.serial()},
        fourbar=None if m is None or m.mode!='4-bar' else [m.p[k].tolist() for k in core.JOINTS['4-bar']],
        effort_inputs=[v.get() for v in viewer.effort_vars],tab_drive_limits=list(viewer.manual_limits),drive_coordinate='TAB',
        trace_visibility={k:v.get() for k,v in viewer.trace.items()},
        scan_ui={k:getattr(viewer,k).get() for k in ('lo','hi','step','target','threshold','link_half_width','obstacle_half_width','joint_relief_radius','unassigned','seam','live','show_fail_samples','snap_refine')},
        plane_assignments=copy.deepcopy(viewer.plane_assignments),pair_clearances=copy.deepcopy(viewer.pair_clearances),
        show_boundary=viewer.show_boundary.get(),show_labels=viewer.show_labels.get(),show_link_labels=viewer.show_labels.get())
    def write(name,obj):
        (folder/name).write_text(json.dumps(obj,indent=2,ensure_ascii=False,allow_nan=False),encoding='utf-8')
    write('TAB_Hinge_Groups_V32.json',state)
    write('TAB_Hinge_Designs_V32.json',{'designs':copy.deepcopy(viewer.designs)})
    write('TAB_Hinge_V32_Settings.json',copy.deepcopy(viewer.c19))
    write('TAB_Hinge_Comparison_Settings_V32_10.json',copy.deepcopy(viewer.rc))
    for name in ('TAB_Hinge_Geometry_Presets_V32.json','TAB_Hinge_Boundary_Presets_V32.json','TAB_Hinge_Label_Layout_V32.json'):
        source=viewer.folder/name
        if source.is_file():shutil.copy2(source,folder/name)
    (folder/'requirements.txt').write_text('numpy\npandas\nmatplotlib\nshapely\nscipy\npillow\n',encoding='utf-8')
    (folder/'Install_dependencies.bat').write_text('@echo off\ncd /d "%~dp0"\npy -3.13 -m pip install -r requirements.txt\npause\n',encoding='utf-8')
    (folder/'Run_TAB_Hinge.bat').write_text('@echo off\ncd /d "%~dp0"\npy -3.13 TAB_Hinge_Viewer_V32_15_Standalone.py --project "%~dp0."\nif errorlevel 1 pause\n',encoding='utf-8')
    (folder/'START_HERE.txt').write_text('Extract the entire handoff ZIP before use.\nThis folder is an independent copy of the project, including its geometry, all saved candidates, current applied setup, mass/CG and comparison exceptions. Changes made here do not change the sender project.\nInstall Python 3.13 with Tkinter. On Windows run Install_dependencies.bat once, then Run_TAB_Hinge.bat. Or run python -m pip install -r requirements.txt and python TAB_Hinge_Viewer_V32_15_Standalone.py --project . from this folder.\nOpen Library > Evaluate candidates > Rescan all to regenerate the comparison in the viewer. The exported tables are snapshots; comparison scans are not restored into the app cache.\nContains vehicle geometry and design data; share only with authorized recipients. This is Python source plus dependencies, not a compiled executable.\n',encoding='utf-8')

def handoff_metric_graph(fig,rows,metrics,title):
    """Separate measured-unit axes; do not normalize unlike quantities into a score."""
    count=len(metrics);axes=fig.subplots(count,1,squeeze=False)[:,0]
    labels=[r['name'] for r in rows];x=list(range(len(rows)))
    for ax,(key,label) in zip(axes,metrics):
        valid=[(i,r[key]) for i,r in enumerate(rows) if review_number(r.get(key)) is not None]
        if valid:ax.bar([i for i,v in valid],[v for i,v in valid])
        else:ax.text(.5,.5,'No measured data',ha='center',transform=ax.transAxes)
        ax.set_ylabel(label,fontsize=8);ax.axhline(0,color='#888888',lw=.7);ax.grid(axis='y',alpha=.2)
        ax.set_xticks(x,labels if ax is axes[-1] else ['']*len(x),rotation=25,ha='right',fontsize=8)
        ax.set_xlim(-.6,max(.6,len(x)-.4))
    fig.suptitle(title,fontsize=12);fig.tight_layout(rect=(0,0,1,.96))


def standalone_viewer(app):
    class Viewer(app.ViewerV38):
        def __init__(self, root, folder=None):
            super().__init__(root, folder)
            root.title('Blue Sky Solar | TAB hinge V32.8 — standalone + graphs + share')
            row = self.row(self.global_plot_panel)
            app.ttk.Button(row, text='Force / transmission graphs…', command=self.motion_graphs).pack(side='left')
            app.ttk.Button(self.analysis, text='Force / transmission graphs…', command=self.motion_graphs).pack(anchor='w', pady=3)
            try:
                menu = root.nametowidget(root.cget('menu'))
                view = next((root.nametowidget(menu.entrycget(i, 'menu')) for i in range(menu.index('end') + 1)
                             if menu.type(i) == 'cascade' and menu.entrycget(i, 'label') == 'View'), None)
                if view is not None:
                    view.add_separator()
                    view.add_command(label='Force / transmission graphs…', command=self.motion_graphs)
            except (app.tk.TclError, ValueError, TypeError):
                pass
            self.share_menu(root)
            app.ttk.Button(self.library, text='Import designs / setup…', command=self.share_import).pack(fill='x', pady=2)
            app.ttk.Button(self.library, text='Export designs / setup…', command=self.share_export).pack(fill='x', pady=2)

        def export_diagnostics(self):
            base = self.folder / 'TAB_Hinge_Diagnostics'
            before = set(base.glob('*.zip'))
            opener = self.open_folder
            self.open_folder = lambda path: None
            try:
                super().export_diagnostics()
            finally:
                self.open_folder = opener
            new = set(base.glob('*.zip')) - before
            if len(new) != 1:
                return
            path = new.pop()
            temp = path.with_suffix('.standalone.tmp')
            try:
                with zipfile.ZipFile(path) as old, zipfile.ZipFile(temp, 'w', zipfile.ZIP_DEFLATED) as new_zip:
                    for item in old.infolist():
                        if item.filename.startswith('TAB_Hinge_Viewer_V32_') and item.filename.endswith('.py'):
                            continue
                        data = old.read(item.filename)
                        if item.filename == 'diagnostic.json':
                            report = json.loads(data)
                            report['version'] = 'V32.15'
                            report['distribution'] = 'standalone'
                            data = json.dumps(report, indent=2).encode('utf-8')
                        new_zip.writestr(item, data)
                    new_zip.write(Path(__file__).resolve(), 'TAB_Hinge_Viewer_V32_15_Standalone.py')
                os.replace(temp, path)
                self.status.set('Standalone diagnostic saved: ' + str(path))
                opener(base)
            except Exception as exc:
                self.status.set('Diagnostic saved; standalone packaging failed: ' + str(exc))
            finally:
                temp.unlink(missing_ok=True)
    return add_visual_load_tools(app, add_review_tools(app, add_share_tools(app, add_graph_tools(app, Viewer))))


def main():
    parser = argparse.ArgumentParser(description='TAB Hinge V32.15 standalone')
    parser.add_argument('--project', type=Path, default=Path(__file__).resolve().parent)
    args = parser.parse_args()
    try:
        app = load_release()
    except ImportError as exc:
        message = f'Missing Python dependency: {exc}. Install requirements.txt with python -m pip install -r requirements.txt. Tkinter must be installed with Python.'
        try:
            import tkinter as tk
            from tkinter import messagebox
            root = tk.Tk()
            root.withdraw()
            messagebox.showerror('Python dependency missing', message, parent=root)
            root.destroy()
        except Exception:
            pass
        raise SystemExit(message) from exc
    root = app.tk.Tk()
    root.withdraw()
    folder = app.resolve_project(root, args.project)
    if folder is None:
        root.destroy()
        return
    root.deiconify()
    try:
        viewer = standalone_viewer(app)(root, folder)
    except Exception as exc:
        app.messagebox.showerror('Viewer startup failed', str(exc), parent=root)
        root.destroy()
        raise
    root.mainloop()


if __name__ == '__main__':
    main()