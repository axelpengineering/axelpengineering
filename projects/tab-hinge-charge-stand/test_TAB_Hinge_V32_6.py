import copy, unittest, threading
from unittest.mock import patch
import numpy as np
from shapely.geometry import box, LineString
import TAB_Hinge_Viewer_V32_6 as app
c=app.core

def settings(mode='4-bar'):
    return dict(lo=0.,hi=3.,step=.5,target=3.,threshold=2.,link_half_width=0.,obstacle_half_width=0.,joint_relief_radius=0.,planes=c.default_planes(mode),pair_clearances={},unassigned=False,seam=True,closed_groups=[],boundary=None,exclusion=None,v19=dict(c.DEFAULT19,**app.config6({}),mount=False,target=3.,access_hard=False,spacing=0.,min_link=0.,max_link=0.),mode19=mode,release_rule=app.RULE,opening_path_rule=app.prev.PATH_RULE,auto_upward_direction=True)

class RouteTests(unittest.TestCase):
    def test_rigid_transform(self):
        a,b=np.array([1.,2.]),np.array([4.,2.]);route=app.encode_route(a,b,[[2,4],[3,4]])
        np.testing.assert_allclose(app.route_points(a,b,route),[a,[2,4],[3,4],b]);np.testing.assert_allclose(app.route_points([3,1],[3,4],route),[[3,1],[1,2],[1,3],[3,4]])
    def test_scale_lengths(self):
        route=app.encode_route([0,0],[10,0],[[5,5]])
        self.assertAlmostEqual(LineString(app.route_points([0,0],[5,0],route)).length,5*2**.5)
    def test_bad_routes(self):
        for route in ([[0,0],[.5,1],[.5,1],[1,0]],[[0,0],[1,1],[0,1],[1,0]],[[0,0],[float('nan'),0],[1,0]],[[.1,0],[1,0]],[[0,0],[101,0],[1,0]]):
            with self.subTest(route=route),self.assertRaises(ValueError):app.validate_route(route)
    def test_ternary_not_routable(self):
        with self.assertRaises(ValueError):app.config6({'link_routes':{'Watt I':{'BCE':[[0,0],[1,0]]}}})
    def test_route_replaces_straight_collision_shape(self):
        m=c.Mechanism('4-bar',dict(A=[0,0],B=[10,0],C=[11,8],D=[2,10]));s=settings();r=m.solve(0);engine=c.Engine19({})
        obstacle=box(4,-.25,6,.25);self.assertTrue(engine.moving_link_geometries(r,m,s)['Link AB'][1].intersects(obstacle))
        s['v19']['link_routes']={'4-bar':{'AB':[[0,0],[.4,.4],[.6,.4],[1,0]]}}
        link=engine.moving_link_geometries(r,m,s)['Link AB'][1];self.assertFalse(link.intersects(obstacle));self.assertTrue(link.intersects(box(4,3.8,6,4.2)))
        self.assertGreater(app.member_lengths(m,s)['AB'],10)
    def test_route_checks_tab_crossing(self):
        m=c.Mechanism('4-bar',dict(A=[0,0],B=[10,0],C=[11,8],D=[2,10]));s=settings();s['v19']['link_routes']={'4-bar':{'AB':[[0,0],[.4,.4],[.6,.4],[1,0]]}}
        r=m.solve(0);skin=LineString([(4,3),(4,5)]);shape=c.Engine19({}).moving_link_geometries(r,m,s)['Link AB'][1]
        actual,reason=app.routed_pin('Link AB',shape,skin,r,m,s,skin,None);self.assertIn('crossing',reason);self.assertTrue(actual.intersects(skin))
    def test_length_caps(self):
        m=c.Mechanism('4-bar',dict(A=[0,0],B=[10,0],C=[11,8],D=[2,10]));s=settings();s['v19'].update(max_material_link=12,max_total_material=20,link_routes={'4-bar':{'AB':[[0,0],[.5,.5],[1,0]]}})
        lengths,total,fail=app.length_limits(m,s);self.assertGreater(lengths['AB'],12);self.assertGreater(total,20);self.assertEqual(len(fail),2)

class GraceTests(unittest.TestCase):
    def setUp(self):self.s=settings();self.m=c.Mechanism('4-bar',dict(A=[-20,-10],B=[-15,-7],C=[-8,-5],D=[-2,-10]));self.r=self.m.solve(0);self.engine=c.Engine19({})
    def pairs(self,gap,angle,manual=False):
        a=box(0,gap,5,gap+2);b=box(0,-5,5,0);r=(*self.r[:3],{},None) if manual else self.r
        with patch.object(app,'_old_pairs',return_value={'TAB vs BAB':(a,b),'TAB vs Chassis':(a,b)}):return app.collision_pairs(self.engine,r,angle,self.s,self.m)
    def test_separation_within_grace(self):self.assertNotIn('TAB vs BAB',self.pairs(.5,2));self.assertIn('TAB vs Chassis',self.pairs(.5,2))
    def test_overlap_and_contact_stay(self):
        for gap in [-.1,0]:self.assertIn('TAB vs BAB',self.pairs(gap,2))
    def test_after_range(self):self.assertIn('TAB vs BAB',self.pairs(.5,5.001));self.assertNotIn('TAB vs BAB',self.pairs(.5,-5))
    def test_seam_disabled(self):self.s['seam']=False;self.assertIn('TAB vs BAB',self.pairs(.5,1))
    def test_zero_range(self):self.s['v19']['closed_grace_deg']=0;self.assertIn('TAB vs BAB',self.pairs(.5,1))
    def test_manual_excluded(self):self.assertIn('TAB vs BAB',self.pairs(.5,1,True))
    def test_full_clearance_kept(self):self.assertIn('TAB vs BAB',self.pairs(3,1))
    def test_boundary_samples(self):
        class M:
            def solve_tab(self,a):return a,None
        s=dict(self.s,lo=-8.,hi=8.,step=4.);neg,pos=app.branches(self.engine,M(),s);a=[v for v,_ in pos];self.assertIn(.1,a);self.assertIn(5.,a);self.assertIn(5.001,a);self.assertIn(-5.001,[v for v,_ in neg])

class SettingsTests(unittest.TestCase):
    def test_legacy_candidate_does_not_inherit_route(self):
        self.assertEqual(app.candidate_config({})["link_routes"],{})
    def test_saved_route_overrides_metric_route(self):
        spec={"4-bar":{"AB":[[0,0],[.5,.2],[1,0]]}}
        d={"metrics":{"settings":{"v19":{"link_routes":{}}}},"geometry_snapshot":{"v19_requirements":{"link_routes":spec}}}
        self.assertEqual(app.candidate_config(d)["link_routes"],spec)
    def test_invalid_options(self):
        for k,v in [('closed_grace_deg',21),('min_transmission',91),('compact_budget',3.2),('compact_step',0),('max_material_link',-1),('max_total_material',float('inf'))]:
            with self.subTest(k=k),self.assertRaises(ValueError):app.config6({k:v})
    def test_feasibility(self):
        with patch.object(app,'_old_feasible',return_value=True):self.assertFalse(app.feasible({'extra_constraint_failed':True}));self.assertTrue(app.feasible({}))
    def test_evaluation_reports_routed_lengths(self):
        mode,p=c.EXAMPLES['Crank-rocker'];m=c.Mechanism(mode,p);s=settings();s.update(hi=1.,target=1.);s['v19'].update(target=1.,max_material_link=.01,link_routes={'4-bar':{'AB':[[0,0],[.5,.3],[1,0]]}})
        r=c.Engine19({'TAB':box(9,9,11,11),'BAB':box(30,30,35,35)}).evaluate(m,s);self.assertTrue(r['extra_constraint_failed']);self.assertFalse(c.full_range_feasible(r));self.assertGreater(r['v19_metrics']['length'],r['v19_metrics']['pin_span_length'])
    def test_cancel(self):
        mode,p=c.EXAMPLES['Crank-rocker'];m=c.Mechanism(mode,p);event=threading.Event();event.set();r=app.search6(m,settings(),{},cancel=event);self.assertTrue(r['cancelled']);self.assertEqual(r['evaluations'],0)
    def test_search_locks_and_max_shift(self):
        mode,p=c.EXAMPLES['Crank-rocker'];m=c.Mechanism(mode,p);s=settings();s['v19']['compact_max_move']=.1;visited=[]
        def fake(engine,candidate,st):
            visited.append((candidate.serial(),st['step']));return dict(settings=st,score19=2.,hits=0,best=dict(safe=3.,quality=60.),extra_constraint_failed=False)
        with patch.object(c.Engine19,'evaluate',fake),patch.object(app,'feasible',return_value=True):r=app.search6(m,s,{},budget=8,step=2,locks={'A':[True,True]})
        self.assertGreater(r['evaluations'],1);self.assertTrue(all(p['A']==m.serial()['A'] for p,_ in visited));self.assertTrue(all(np.linalg.norm(np.array(p[k])-m.p[k])<=.10000001 for p,_ in visited for k in p));self.assertLessEqual(r['best'][1]['settings']['step'],.5)
if __name__=='__main__':unittest.main(verbosity=2)
