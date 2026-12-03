import copy, math, unittest
from unittest.mock import patch
import numpy as np
from shapely.geometry import box
import TAB_Hinge_Viewer_V32_7 as app
import test_TAB_Hinge_V32_6 as fixture

class AngularTests(unittest.TestCase):
    def test_relative(self):
        np.testing.assert_allclose(app.angle_point([4,2],[1,2],90),[1,5],atol=1e-9)
    def test_absolute(self):
        np.testing.assert_allclose(app.angle_point([1,5],[1,2],180,False),[-2,2],atol=1e-9)
    def test_invalid(self):
        for p,a,t in (([0,0],[0,0],90),([0,1],[0,0],float('nan'))):
            with self.assertRaises(ValueError):app.angle_point(p,a,t)

class GoalTests(unittest.TestCase):
    def test_limits(self):
        c={'goal_constraints':{'length':50,'transmission':30,'clearance':0}}
        r={'v19_metrics':{'length':50},'best':{'quality':30},'clearance_margin':0}
        self.assertTrue(all(x['passed'] for x in app.goal_checks(r,c)))
        r['v19_metrics']['length']=51;self.assertFalse(app.goal_checks(r,c)[0]['passed'])
    def test_missing(self):
        c={'goal_constraints':{'seam':0,'access':0,'elevation':0}}
        r={'v19_metrics':{'seam':{'1':10}}}
        self.assertFalse(any(x['passed'] for x in app.goal_checks(r,c)))
    def test_bad_configuration(self):
        for k,v in [('foo',0),('length',-1),('transmission',91),('gap',float('inf'))]:
            with self.assertRaises(ValueError):app.goal_config({'goal_constraints':{k:v}})
    def test_score_zeros_constrained_weight(self):
        cfg={'weights':[1]*8,'goal_constraints':{'length':30,'gap':20}}
        with patch.object(app,'_old_score',return_value=42) as fn:
            self.assertEqual(app.score({'settings':{'goal_rule':app.VERSION}},cfg),42)
            self.assertEqual(fn.call_args.args[1]['weights'],[1,0,1,1,1,1,0,1])
            self.assertEqual(cfg['weights'],[1]*8)
    def test_all_constrained(self):
        cfg={'weights':[1]*8,'goal_constraints':{k:v[4] for k,v in app.GOALS.items()}}
        self.assertEqual(app.score({'settings':{'goal_rule':app.VERSION}},cfg),0)
    def test_evaluation_rejects_length(self):
        c=app.core;mode,p=c.EXAMPLES['Crank-rocker'];m=c.Mechanism(mode,p);s=fixture.settings();s.update(hi=1.,target=1.,goal_rule=app.VERSION);s['v19'].update(target=1.,goal_constraints={'length':.01});r=c.Engine19({'TAB':box(9,9,11,11),'BAB':box(30,30,35,35)}).evaluate(m,s)
        self.assertTrue(r['goal_constraint_failed']);self.assertTrue(r['extra_constraint_failed']);self.assertFalse(c.full_range_feasible(r));self.assertFalse(app.prev.feasible(r))
    def test_legacy_result_unchanged(self):
        with patch.object(app,'_old_feasible',return_value=True):
            self.assertTrue(app.feasible({}));self.assertFalse(app.feasible({'goal_constraint_failed':True}))

class BatchTests(unittest.TestCase):
    def test_missing_metrics(self):
        d={'name':'legacy','metrics':None};r=app.complete_metrics(d,{'target':95})
        self.assertEqual(r['total'],0);self.assertIsNone(r['best']['quality']);self.assertEqual(d['signature'],'UNSCANNED')
    def test_preserve_existing(self):
        d={'metrics':{'best':{'safe':42},'settings':{'target':60}}};r=app.complete_metrics(d,{'target':95,'step':1})
        self.assertEqual(r['best']['safe'],42);self.assertEqual(r['settings']['target'],60)
    def test_wrong_geometry(self):
        mode,p=app.core.EXAMPLES['Crank-rocker'];d={'mode':mode,'points':p,'geometry_snapshot':{'geometry_hash':'wrong','scale':app.core.SCALE}}
        with self.assertRaisesRegex(ValueError,'Different geometry'):app.scan_saved(d,{}, {},{},'right',{}, {})
    def test_rebuild_missing_metrics_with_synthetic_geometry(self):
        c=app.core;mode,p=c.EXAMPLES['Crank-rocker'];d={'mode':mode,'points':p};s=fixture.settings();s['v19']['goal_constraints']={};s['v19']['target']=3.;snap={'geometry_hash':'abc','scale':c.SCALE,'assignments':{'1':'TAB','2':'BAB'},'deleted':[]};curves={'1':np.array([[9,9],[11,9],[11,11],[9,11],[9,9]]),'2':np.array([[30,30],[35,30],[35,35],[30,35],[30,30]])};original=copy.deepcopy(d)
        out=app.scan_saved(d,s,snap,curves,'abc',{mode:c.default_planes(mode)},{mode:{}})
        self.assertEqual(d,original);self.assertGreater(out['metrics']['total'],0);self.assertEqual(out['metrics']['batch_geometry_source'],'current geometry fallback')

if __name__=='__main__':unittest.main(verbosity=2)
