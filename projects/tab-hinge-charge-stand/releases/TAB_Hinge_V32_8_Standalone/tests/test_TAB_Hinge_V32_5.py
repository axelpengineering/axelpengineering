import copy, unittest, threading
from unittest.mock import patch
import numpy as np
from shapely.geometry import LineString, box
import TAB_Hinge_Viewer_V32_5 as app

class LinearPose:
    def __init__(self,fn):self.fn=fn
    def solve_tab(self,a):
        t=self.fn(a)
        if t is None:return None
        return a,(np.eye(2),np.asarray(t,float),a,{},90.)

class PathTests(unittest.TestCase):
    def setUp(self):
        self.geo={'TAB':LineString([(-5,0),(0,2),(5,0)]),'BAB':box(-5,-5,5,0)}
        self.cfg={'signs':[1,1],'offset':[0,0]};self.s={'lo':0.,'hi':10.,'step':5.}
    def test_upward_pass(self):
        p=app.OpeningPath(self.geo,self.cfg).check(LinearPose(lambda a:[0,a]),self.s)
        self.assertTrue(p['passed']);self.assertGreater(p['samples'],20)
    def test_initial_up_later_dip(self):
        p=app.OpeningPath(self.geo,self.cfg).check(LinearPose(lambda a:[0,min(a,6-a)]),self.s)
        self.assertFalse(p['passed']);self.assertAlmostEqual(p['first_angle'],6.5);self.assertAlmostEqual(p['worst_margin'],-4)
    def test_initial_small_dip(self):
        p=app.OpeningPath(self.geo,self.cfg).check(LinearPose(lambda a:[0,-.5 if a<.3 else a]),self.s)
        self.assertEqual(p['first_angle'],.1)
    def test_dip_outside_bab(self):
        p=app.OpeningPath(self.geo,self.cfg).check(LinearPose(lambda a:[100,-1]),self.s)
        self.assertFalse(p['passed'])
    def test_descent_above_bab_allowed(self):
        p=app.OpeningPath(self.geo,self.cfg).check(LinearPose(lambda a:[0,min(a,12-a)]),self.s)
        self.assertTrue(p['passed'])
    def test_inverted_axes(self):
        c={'signs':[-1,-1],'offset':[5,100]};geo={'TAB':LineString([(-5,0),(0,-2),(5,0)]),'BAB':box(-5,0,5,5)}
        self.assertTrue(app.OpeningPath(geo,c).check(LinearPose(lambda a:[0,-a]),self.s)['passed'])
    def test_envelope_knot_between_tab_vertices(self):
        geo={'TAB':LineString([(-4,0),(4,0)]),'BAB':LineString([(-5,-3),(0,2),(5,-3)])}
        p=app.OpeningPath(geo,self.cfg);self.assertAlmostEqual(p.closed_margin,-2)
        self.assertEqual(p.check(LinearPose(lambda a:[0,a]),self.s)['first_angle'],0)
    def test_incomplete_reach_fails(self):
        p=app.OpeningPath(self.geo,self.cfg).check(LinearPose(lambda a:[0,a] if a<5 else None),self.s);self.assertFalse(p['passed']);self.assertFalse(p['complete'])
    def test_missing_bab(self):
        with self.assertRaises(ValueError):app.OpeningPath({'TAB':self.geo['TAB']},self.cfg)
    def test_negative_angle_branch(self):
        s=dict(self.s,lo=-10.,hi=0.);self.assertTrue(app.OpeningPath(self.geo,self.cfg).check(LinearPose(lambda a:[0,-a]),s)['passed'])
    def test_feasibility_flag(self):
        r={'total':2,'pair_minima':{'TAB vs BAB':2.},'hits':0,'branches':[{'stopped':False,'first':None}]*2,'settings':{'opening_path_rule':app.PATH_RULE}}
        self.assertFalse(app.full_range_feasible(r));r['opening_path']={'passed':True};self.assertTrue(app.full_range_feasible(r));r['path_failed']=True;self.assertFalse(app.full_range_feasible(r))
    def test_engine_applies_rule(self):
        mode,p=app.core.EXAMPLES['Crank-rocker'];m=app.core.Mechanism(mode,p)
        cfg=dict(app.core.DEFAULT19,offset=[0.,0.],signs=[1,1],target=1.)
        geo={'TAB':box(9,9,11,11),'BAB':box(30,30,35,35)}
        s={'lo':0.,'hi':1.,'step':.5,'target':1.,'threshold':0.,'link_half_width':0.,'obstacle_half_width':0.,'joint_relief_radius':0.,'planes':app.core.default_planes(mode),'pair_clearances':{},'unassigned':False,'seam':True,'closed_groups':[],'boundary':None,'exclusion':None,'v19':cfg,'mode19':mode,'auto_upward_direction':True,'opening_path_rule':app.PATH_RULE}
        r=app.core.Engine19(geo).evaluate(m,s);self.assertIn('opening_path',r);self.assertEqual(r['path_failed'],not r['opening_path']['passed'])

class HistoryTests(unittest.TestCase):
    def test_undo_redo_branch(self):
        h=app.History();h.record('move',{'B':[0,0]},{'B':[1,0]});self.assertEqual(h.take(False,{'B':[1,0]})[1],{'B':[0,0]});self.assertEqual(h.take(True,{'B':[0,0]})[1],{'B':[1,0]});h.take(False,{'B':[1,0]});h.record('new',0,2);self.assertFalse(h.redo)
    def test_noop_and_limit(self):
        h=app.History(2);h.record('same',0,0);self.assertFalse(h.undo)
        for i in range(5):h.record('move',i,i+1)
        self.assertEqual(len(h.undo),2)
    def test_copy(self):
        h=app.History();a={'A':[0]};h.record('move',a,{'A':[1]});a['A'][0]=9;self.assertEqual(h.undo[0][1]['A'],[0])

class SearchTests(unittest.TestCase):
    def setUp(self):
        mode,p=app.core.EXAMPLES['Crank-rocker'];self.m=app.core.Mechanism(mode,p);self.s={'step':2.,'lo':0.,'hi':1.,'target':1.,'v19':dict(app.core.DEFAULT19)}
    def test_fine_verification_and_locks(self):
        visited=[]
        def eval_(e,m,s):visited.append((m.serial(),s['step']));return {'score19':1,'settings':s,'opening_path':{'passed':True}}
        with patch.object(app.core.Engine19,'evaluate',eval_),patch.object(app.core,'full_range_feasible',return_value=True):
            b,r,_,count=app.adaptive_search(self.m,self.s,{},12,1,locks={'A':[True,True]})
        self.assertGreater(count,1);self.assertLessEqual(r['settings']['step'],.5);self.assertTrue(all(p['A']==self.m.serial()['A'] for p,_ in visited));self.assertIn(2.,[s for _,s in visited])
    def test_path_failure_reject(self):
        r={'score19':0.,'best':{'safe':1.},'hits':0,'opening_path':{'passed':False,'worst_margin':-3.},'path_failed':True}
        with patch.object(app.core.Engine19,'evaluate',return_value=r):
            b,_,rejected,n=app.adaptive_search(self.m,self.s,{},4,1)
        self.assertIsNone(b);self.assertEqual(rejected['Opening path dips'],n)
    def test_cancel_before_baseline(self):
        c=threading.Event();c.set()
        with patch.object(app.core.Engine19,'evaluate') as e:
            b,r,_,n=app.adaptive_search(self.m,self.s,{},4,1,cancel=c)
        self.assertEqual(n,0);e.assert_not_called()
    def test_all_locked(self):
        with patch.object(app.core.Engine19,'evaluate',return_value={'score19':1}),patch.object(app.core,'full_range_feasible',return_value=True):
            b,r,_,n=app.adaptive_search(self.m,self.s,{},20,1,locks={k:[True,True] for k in self.m.p})
        self.assertEqual(n,1)

if __name__=='__main__':unittest.main(verbosity=2)
