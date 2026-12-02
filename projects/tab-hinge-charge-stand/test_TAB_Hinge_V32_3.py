"""Regression tests for V32 clearance, upward opening, proportional scaling and migration.

Run from the application folder:
    python -m unittest -v test_TAB_Hinge_V32_3
"""
import json
import shutil
import tempfile
import unittest
import numpy as np
from pathlib import Path

from shapely.geometry import box

import TAB_Hinge_Viewer_V32_3 as app


class DummyCollisionEngine:
    mechanism = None

    def __init__(self, first, second):
        self.first = first
        self.second = second

    def collision_pairs(self, *args):
        return {"TAB vs Chassis": (self.first, self.second)}

    collision_measure = app.App.collision_measure


class ClearanceRulesTests(unittest.TestCase):
    def setUp(self):
        self.settings = {"threshold": 25.4, "pair_clearances": {}, "v19": {"spacing": 0.0}}

    def test_global_default_is_one_inch(self):
        self.assertEqual(app.required_clearance("Link AB vs TAB", self.settings), 25.4)

    def test_pair_override_can_reduce_global(self):
        self.settings["pair_clearances"]["Link AB / TAB"] = 5.0
        self.assertEqual(app.required_clearance("Link AB vs TAB", self.settings), 5.0)

    def test_pair_override_can_increase_global(self):
        self.settings["pair_clearances"]["Link AB / TAB"] = 40.0
        self.assertEqual(app.required_clearance("Link AB vs TAB", self.settings), 40.0)

    def test_zero_override_is_valid(self):
        self.settings["pair_clearances"]["Link AB / TAB"] = 0.0
        self.assertEqual(app.required_clearance("Link AB vs TAB", self.settings), 0.0)

    def test_roll_cage_grace_is_separate_from_global_default(self):
        self.assertEqual(app.required_clearance("TAB vs Roll cage", self.settings), 0.0)

    def test_roll_cage_override_is_additional_to_grace_envelope(self):
        self.settings["pair_clearances"]["Roll cage / TAB"] = 8.0
        self.assertEqual(app.required_clearance("TAB vs Roll cage", self.settings), 8.0)

    def test_joint_spacing_remains_separate(self):
        self.settings["v19"]["spacing"] = 18.0
        self.assertEqual(app.required_clearance("Joint A vs Joint B", self.settings), 18.0)

    def test_named_ribs_share_one_override(self):
        self.settings["pair_clearances"]["Rib / TAB"] = 12.5
        self.assertEqual(app.required_clearance("TAB vs Rib 2: Bridge", self.settings), 12.5)

    def test_rib_pair_is_available_for_configuration(self):
        self.assertIn("Rib / TAB", app.clearance_pairs_for_mode("4-bar"))

    def test_clearance_gap_is_surface_to_surface_between_supplied_shapes(self):
        engine = DummyCollisionEngine(box(0, 0, 10, 10), box(35, 0, 45, 10))
        _, hits, values, _ = engine.collision_measure(None, 0, self.settings, None)
        self.assertAlmostEqual(values["TAB vs Chassis"], 25.0)
        self.assertIn("TAB vs Chassis", hits)  # 25.0 < 25.4

    def test_lower_pair_override_allows_gap_above_override(self):
        self.settings["pair_clearances"]["Chassis / TAB"] = 24.0
        engine = DummyCollisionEngine(box(0, 0, 10, 10), box(35, 0, 45, 10))
        _, hits, _, _ = engine.collision_measure(None, 0, self.settings, None)
        self.assertNotIn("TAB vs Chassis", hits)

    def test_zero_override_does_not_allow_physical_overlap(self):
        self.settings["pair_clearances"]["Chassis / TAB"] = 0.0
        engine = DummyCollisionEngine(box(0, 0, 10, 10), box(9, 0, 19, 10))
        _, hits, _, _ = engine.collision_measure(None, 0, self.settings, None)
        self.assertIn("TAB vs Chassis", hits)


class MigrationTests(unittest.TestCase):
    def test_v30_project_migrates_to_v31_without_losing_pair_intent(self):
        with tempfile.TemporaryDirectory() as tmp:
            folder = Path(tmp)
            (folder / "TAB_Hinge_Section.csv").write_text("CurveID,X,Y\n1,0,0\n1,10,10\n", encoding="utf-8")
            (folder / "TAB_Hinge_Groups_V30.json").write_text(json.dumps({
                "scan_ui": {"threshold": 0.0},
                "pair_clearances": {"4-bar": {"Link AB / TAB": 0.0, "Link CD / TAB": 5.0}},
            }), encoding="utf-8")
            (folder / "TAB_Hinge_Designs_V30.json").write_text(json.dumps({
                "designs": [{"signature": "old", "metrics": {"score19": 5, "settings": {
                    "threshold": 25.4, "pair_clearances": {"Link AB / TAB": 5.0}
                }}}]
            }), encoding="utf-8")
            (folder / "TAB_Hinge_V30_Settings.json").write_text(json.dumps(app.DEFAULT19), encoding="utf-8")

            app.prepare_v31(folder)
            state = json.loads((folder / "TAB_Hinge_Groups_V31.json").read_text(encoding="utf-8"))
            self.assertEqual(state["scan_ui"]["threshold"], 25.4)
            self.assertEqual(state["pair_clearances"]["4-bar"]["Link AB / TAB"], 0.0)
            self.assertEqual(state["pair_clearances"]["4-bar"]["Link CD / TAB"], 5.0)
            designs = json.loads((folder / "TAB_Hinge_Designs_V31.json").read_text(encoding="utf-8"))
            self.assertEqual(designs["designs"][0]["signature"], "V31_CLEARANCE_RESCAN_REQUIRED")
            self.assertEqual(designs["designs"][0]["metrics"]["settings"]["threshold"], 25.4)
            self.assertEqual(designs["designs"][0]["metrics"]["settings"]["pair_clearances"]["Link AB / TAB"], 25.4)
            self.assertTrue((folder / "TAB_Hinge_V31_Settings.json").exists())


class V32ScalingAndDirectionTests(unittest.TestCase):
    def setUp(self):
        mode, points = app.EXAMPLES['Crank-rocker']
        self.mechanism = app.Mechanism(mode, {k: list(v) for k, v in points.items()})
        self.config = dict(app.DEFAULT19, offset=[0.0, 0.0], signs=[1, 1])

    def test_uniform_scale_moves_ground_pivots_and_halves_every_length(self):
        original=self.mechanism.serial()
        scaled=app.scale_mechanism_points('4-bar',original,0.5)
        anchor=(self.mechanism.p['A']+self.mechanism.p['D'])/2.
        for key in original:
            np.testing.assert_allclose(scaled[key],anchor+0.5*(self.mechanism.p[key]-anchor))
            self.assertFalse(np.allclose(scaled[key],original[key]))
        candidate=app.Mechanism('4-bar',scaled)
        self.assertAlmostEqual(app.moving_link_length(candidate),0.5*app.moving_link_length(self.mechanism))

    def test_best_fit_centre_reduces_sampled_path_error(self):
        samples=app.scale_path_samples(self.mechanism,5.)
        self.assertGreater(len(samples),1)
        anchor=app.path_fit_scale_centre(self.mechanism,samples)
        fit=app.Mechanism('4-bar',app.scale_mechanism_points('4-bar',self.mechanism.serial(),0.75,anchor))
        centroid=app.Mechanism('4-bar',app.scale_mechanism_points('4-bar',self.mechanism.serial(),0.75))
        self.assertLessEqual(app.scale_path_deviation(fit,samples)['rms'],app.scale_path_deviation(centroid,samples)['rms']+1e-8)

    def test_path_fit_falls_back_to_valid_centre(self):
        samples=app.scale_path_samples(self.mechanism,5.)
        factor=0.9
        centroid=np.mean([self.mechanism.p[k] for k in sorted(app.ground_joint_keys(self.mechanism.mode))],axis=0)
        fit=app.path_fit_scale_centre(self.mechanism,samples)
        delta=fit-centroid
        self.assertGreater(np.linalg.norm(delta),1e-6)
        def validate(candidate):
            anchor=(candidate.p['A']-factor*self.mechanism.p['A'])/(1-factor)
            t=np.dot(anchor-centroid,delta)/np.dot(delta,delta)
            if t>0.5:raise ValueError('mounting constraint')
        anchor,candidate,adjusted=app.feasible_scale_centre(self.mechanism,samples,factor,validate)
        self.assertTrue(adjusted);validate(candidate)
        np.testing.assert_allclose(anchor,centroid+0.5*delta,atol=np.linalg.norm(delta)*0.001)

    def test_path_fit_rejects_when_no_tested_centre_is_valid(self):
        def validate(candidate):raise ValueError('mounting constraint')
        with self.assertRaisesRegex(ValueError,'No valid scale centre'):
            app.feasible_scale_centre(self.mechanism,app.scale_path_samples(self.mechanism,5.),0.9,validate)

    def test_custom_scale_centre_and_identity(self):
        for factor in (1.,0.7):
            anchor=np.array([33.,-51.])
            for key,value in app.scale_mechanism_points('4-bar',self.mechanism.serial(),factor,anchor).items():
                np.testing.assert_allclose(value,anchor+factor*(self.mechanism.p[key]-anchor))
        with self.assertRaises(ValueError):app.scale_mechanism_points('4-bar',self.mechanism.serial(),0.7,[0,float('nan')])

    def test_scale_factor_must_be_positive_and_finite(self):
        for factor in (0.0, -1.0, float('nan'), float('inf')):
            with self.subTest(factor=factor), self.assertRaises(ValueError):
                app.scale_mechanism_points('4-bar', self.mechanism.serial(), factor)

    def test_initial_opening_metric_selects_upward_sign(self):
        result = app.initial_opening_metrics(self.mechanism, self.config)
        self.assertTrue(result['initial_opening_upward'])
        self.assertIn(result['initial_opening_sign'], (-1, 1))
        self.assertGreater(result['initial_opening_dz'], 0.0)

    def test_vehicle_z_sign_changes_the_selected_upward_angle_sign(self):
        result_up = app.initial_opening_metrics(self.mechanism, self.config)
        inverted = dict(self.config, signs=[1, -1])
        result_down = app.initial_opening_metrics(self.mechanism, inverted)
        self.assertTrue(result_down['initial_opening_upward'])
        self.assertEqual(result_down['initial_opening_sign'], -result_up['initial_opening_sign'])

    def test_full_range_feasibility_rejects_downward_initial_opening(self):
        result = {
            'total': 2, 'pair_minima': {'TAB vs BAB': 30.0}, 'hits': 0,
            'branches': [
                {'stopped': False, 'first': None},
                {'stopped': False, 'first': None},
            ],
            'direction_failed': True,
        }
        self.assertFalse(app.full_range_feasible(result))

    def test_v32_upgrades_default_link_weight_but_preserves_custom_weights(self):
        old = dict(app.DEFAULT19, weights=[25, 20, 15, 10, 10, 10, 5, 5], objective_model='v27')
        upgraded = app.upgrade32(old)
        self.assertEqual(upgraded['weights'][6], 15.0)
        custom = dict(old, weights=[1, 2, 3, 4, 5, 6, 7, 8])
        self.assertEqual(app.upgrade32(custom)['weights'], [1, 2, 3, 4, 5, 6, 7, 8])

    def test_engine_optimizer_auto_selects_upward_sign_and_reports_mass(self):
        from shapely.geometry import Polygon
        geo = {
            'TAB': Polygon([(9, 9), (11, 9), (11, 11), (9, 11)]),
            'BAB': Polygon([(30, 30), (35, 30), (35, 35), (30, 35)]),
        }
        config = dict(self.config, direction=-1, target=1.0, link_linear_mass_kg_m=2.0)
        settings = {
            'lo': -1.0, 'hi': 0.0, 'step': 0.5, 'target': 1.0, 'threshold': 0.0,
            'link_half_width': 0.0, 'obstacle_half_width': 0.0, 'joint_relief_radius': 0.0,
            'planes': app.default_planes('4-bar'), 'pair_clearances': {}, 'unassigned': False,
            'seam': True, 'closed_groups': [], 'boundary': None, 'exclusion': None,
            'v19': config, 'mode19': '4-bar', 'auto_upward_direction': True,
        }
        result = app.Engine19(geo).evaluate(self.mechanism, settings)
        self.assertFalse(result['direction_failed'])
        self.assertTrue(result['v19_metrics']['initial_opening_upward'])
        sign = result['v19_metrics']['initial_opening_sign']
        self.assertEqual(result['settings']['hi'] > 0, sign > 0)
        self.assertAlmostEqual(result['v19_metrics']['estimated_link_mass_kg'], result['v19_metrics']['length'] / 1000.0 * 2.0)

    def test_engine_rejects_a_selected_downward_opening_branch(self):
        from shapely.geometry import Polygon
        geo = {
            'TAB': Polygon([(9, 9), (11, 9), (11, 11), (9, 11)]),
            'BAB': Polygon([(30, 30), (35, 30), (35, 35), (30, 35)]),
        }
        config = dict(self.config, direction=-1, target=1.0)
        settings = {
            'lo': -1.0, 'hi': 0.0, 'step': 0.5, 'target': 1.0, 'threshold': 0.0,
            'link_half_width': 0.0, 'obstacle_half_width': 0.0, 'joint_relief_radius': 0.0,
            'planes': app.default_planes('4-bar'), 'pair_clearances': {}, 'unassigned': False,
            'seam': True, 'closed_groups': [], 'boundary': None, 'exclusion': None,
            'v19': config, 'mode19': '4-bar', 'auto_upward_direction': False,
        }
        result = app.Engine19(geo).evaluate(self.mechanism, settings)
        self.assertTrue(result['direction_failed'])
        self.assertFalse(result['full_range_feasible'])

    def test_uniform_scaling_preserves_kinematics_for_every_topology(self):
        for name,(mode,points) in app.EXAMPLES.items():
            with self.subTest(topology=name):
                original=app.Mechanism(mode,points)
                factor=0.9;anchor=np.array([12.,-17.])
                scaled=app.Mechanism(mode,app.scale_mechanism_points(mode,original.serial(),factor,anchor))
                for a,b in original.links():
                    self.assertAlmostEqual(np.linalg.norm(scaled.p[a]-scaled.p[b]),factor*np.linalg.norm(original.p[a]-original.p[b]))
                for angle in (-45.,-10.,0.,10.,45.):
                    p=original.solve(angle);q=scaled.solve(angle)
                    self.assertEqual(p is None,q is None)
                    if p is None:continue
                    np.testing.assert_allclose(p[0],q[0],atol=1e-8)
                    self.assertAlmostEqual(p[2],q[2],places=7)
                    self.assertAlmostEqual(p[4],q[4],places=7)
                    for k in original.p:np.testing.assert_allclose(q[3][k],anchor+factor*(p[3][k]-anchor),atol=1e-7)
                for phi in (-5.,0.,5.):
                    p=original.solve_tab(phi);q=scaled.solve_tab(phi)
                    self.assertEqual(p is None,q is None)
                    if p is not None:self.assertAlmostEqual(p[0],q[0],places=6)


class V32MigrationTests(unittest.TestCase):
    def test_v31_files_are_copied_to_v32_without_modifying_v31(self):
        with tempfile.TemporaryDirectory() as tmp:
            folder = Path(tmp)
            (folder / "TAB_Hinge_Section.csv").write_text("CurveID,X,Y\n1,0,0\n1,10,10\n", encoding="utf-8")
            old_settings = dict(app.DEFAULT19, weights=[25, 20, 15, 10, 10, 10, 5, 5], objective_model='v27')
            (folder / 'TAB_Hinge_V31_Settings.json').write_text(json.dumps(old_settings), encoding='utf-8')
            (folder / 'TAB_Hinge_Groups_V31.json').write_text(json.dumps({'version': 'V31'}), encoding='utf-8')
            (folder / 'TAB_Hinge_Designs_V31.json').write_text(json.dumps({'designs': [{'name': 'old', 'signature': 'old', 'metrics': {}}]}), encoding='utf-8')
            app.prepare_v32(folder)
            v32 = json.loads((folder / 'TAB_Hinge_V32_Settings.json').read_text(encoding='utf-8'))
            self.assertEqual(v32['weights'][6], 15.0)
            self.assertEqual(json.loads((folder / 'TAB_Hinge_V31_Settings.json').read_text(encoding='utf-8'))['weights'][6], 5)
            self.assertEqual(json.loads((folder / 'TAB_Hinge_Groups_V32.json').read_text(encoding='utf-8'))['version'], 'V31')
            designs = json.loads((folder / 'TAB_Hinge_Designs_V32.json').read_text(encoding='utf-8'))
            self.assertEqual(designs['designs'][0]['signature'], 'V32_RESCAN_REQUIRED')


class CandidateSettingsCompatibilityTests(unittest.TestCase):
    def test_partial_candidate_settings_restore_missing_signs(self):
        upgraded = app.upgrade32({"target": 90.0})
        self.assertEqual(upgraded["signs"], app.DEFAULT19["signs"])
        self.assertEqual(upgraded["offset"], app.DEFAULT19["offset"])
        self.assertEqual(upgraded["target"], 90.0)

    def test_candidate_without_signs_preserves_current_project_orientation(self):
        current = dict(app.DEFAULT19, signs=[-1, 1], offset=[125.0, 77.0])
        upgraded = app.upgrade32({"target": 90.0}, base=current)
        self.assertEqual(upgraded["signs"], [-1, 1])
        self.assertEqual(upgraded["offset"], [125.0, 77.0])

    def test_malformed_candidate_signs_fall_back_to_current_orientation(self):
        current = dict(app.DEFAULT19, signs=[1, -1])
        upgraded = app.upgrade32({"signs": [1]}, base=current)
        self.assertEqual(upgraded["signs"], [1, -1])

    def test_valid_saved_candidate_signs_are_preserved(self):
        current = dict(app.DEFAULT19, signs=[1, 1])
        upgraded = app.upgrade32({"signs": [-1, -1]}, base=current)
        self.assertEqual(upgraded["signs"], [-1, -1])

    def test_partial_snapshot_requirements_are_safe_to_normalize(self):
        current = dict(app.DEFAULT19, signs=[-1, -1])
        snapshot_requirements = {"mount": False, "ribs": [], "target": 90.0}
        upgraded = app.upgrade32(snapshot_requirements, base=current)
        self.assertEqual(upgraded["signs"], [-1, -1])
        self.assertFalse(upgraded["mount"])
        self.assertEqual(upgraded["target"], 90.0)




class CandidatePreflightTests(unittest.TestCase):
    def setUp(self):
        from types import SimpleNamespace
        mode,points=app.EXAMPLES['Crank-rocker']
        self.m=app.Mechanism(mode,points)
        # A flat TAB high enough not to restrict the sample mechanism.
        self.viewer=SimpleNamespace(c19=dict(app.DEFAULT19, mount=False),
            all_curves={'1':np.array([[-100.,1000.],[100.,1000.]])})
        self.snap={'assignments':{'1':'TAB'},'deleted':[],
                   'v19_requirements':{'mount':False,'signs':[1,1],'offset':[0,0]}}
        self.d={'metrics':{'settings':{'v19':{'mount':False}}}}

    def test_candidate_preflight_supplies_coordinate_settings(self):
        app.validate_candidate_snapshot(self.viewer,self.m,self.d,self.snap)

    def test_candidate_preflight_still_enforces_saved_exclusion(self):
        snap=dict(self.snap, restrict_exclusion=True,
                  exclusion=[[-1000,-1000],[1000,-1000],[1000,1000],[-1000,1000]])
        with self.assertRaisesRegex(ValueError,'excluded'):
            app.validate_candidate_snapshot(self.viewer,self.m,self.d,snap)

    def test_candidate_preflight_does_not_mutate_saved_data(self):
        import copy
        before=copy.deepcopy((self.snap,self.d,self.viewer.c19))
        app.validate_candidate_snapshot(self.viewer,self.m,self.d,self.snap)
        self.assertEqual(before,(self.snap,self.d,self.viewer.c19))


if __name__ == "__main__":
    unittest.main(verbosity=2)
