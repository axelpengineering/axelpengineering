import copy, tempfile, unittest
from pathlib import Path
from unittest.mock import patch
from shapely.geometry import box
import TAB_Hinge_Viewer_V32_8 as app
import test_TAB_Hinge_V32_6 as fixture

class ProjectTests(unittest.TestCase):
    def test_existing(self):
        with tempfile.TemporaryDirectory() as d:
            p=Path(d);(p/'TAB_Hinge_Section.csv').touch()
            self.assertEqual(app.resolve_project(None,p),p)
    def test_parent_confirmed(self):
        with tempfile.TemporaryDirectory() as d:
            p=Path(d);(p/'TAB_Hinge_Section.csv').touch();child=p/'patch';child.mkdir()
            with patch.object(app.messagebox,'askyesnocancel',return_value=True):self.assertEqual(app.resolve_project(None,child),p)
            with patch.object(app.messagebox,'askyesnocancel',return_value=None):self.assertIsNone(app.resolve_project(None,child))
    def test_picker_retry_and_cancel(self):
        with tempfile.TemporaryDirectory() as d:
            p=Path(d);project=p/'project';project.mkdir();(project/'TAB_Hinge_Section.csv').touch()
            with patch.object(app.filedialog,'askdirectory',side_effect=[str(p),str(project)]),patch.object(app.messagebox,'showerror') as error:
                self.assertEqual(app.resolve_project(None,p),project);error.assert_called_once()
            with patch.object(app.filedialog,'askdirectory',return_value=''):self.assertIsNone(app.resolve_project(None,p))

class LockoutTests(unittest.TestCase):
    def mechanism(self,name='Crank-rocker'):
        mode,p=app.core.EXAMPLES[name];return app.core.Mechanism(mode,p)
    def test_direction_and_margin(self):
        m=self.mechanism();a=app.kinematic_limit(m,{'hi':95,'target':95});b=app.kinematic_limit(m,{'lo':-95,'target':95});self.assertGreater(a['reach'],b['reach']);self.assertAlmostEqual(a['margin'],a['reach']-95);self.assertIsNotNone(m.solve_tab(a['reach']-1e-5))
    def test_no_invertible_branch(self):
        a=app.kinematic_limit(self.mechanism('Parallelogram (lift)'),{'hi':95});self.assertEqual(a['reach'],0)
    def test_horizon(self):
        a=app.kinematic_limit(self.mechanism('Double crank'),{'hi':95});self.assertEqual(a['reach'],180);self.assertIn('horizon',a['branches']['CCW']['reason'])
    def test_constraint_validation(self):
        for v in [-1,181,float('nan')]:
            with self.assertRaises(ValueError):app.goal_config({'goal_constraints':{'change_point':v}})
    def test_constraint_evaluation(self):
        m=self.mechanism();s=fixture.settings();s.update(hi=1.,target=1.,goal_rule=app.VERSION);s['v19'].update(target=1.,goal_constraints={'change_point':100.});r=app.core.Engine19({'TAB':box(9,9,11,11),'BAB':box(30,30,35,35)}).evaluate(m,s)
        self.assertIn('kinematic_limit',r);self.assertTrue(r['goal_constraint_failed']);self.assertFalse(app.core.full_range_feasible(r))
    def test_score_no_ninth_weight(self):
        with patch.object(app,'_old_score',return_value=42) as fn:
            self.assertEqual(app.score({'settings':{'goal_rule':app.VERSION}},{'weights':[1]*8,'goal_constraints':{'change_point':100}}),42);self.assertEqual(fn.call_args.args[1]['weights'],[1]*8)
    def test_missing_metric(self):
        self.assertFalse(app.goal_checks({}, {'goal_constraints':{'change_point':100}})[0]['passed'])

if __name__=='__main__':unittest.main(verbosity=2)
