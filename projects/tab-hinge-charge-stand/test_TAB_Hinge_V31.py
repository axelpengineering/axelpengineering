"""Regression tests for V31 clearance defaults and pair-override semantics.

Run from the application folder:
    python -m unittest -v test_TAB_Hinge_V31
"""
import json
import shutil
import tempfile
import unittest
from pathlib import Path

from shapely.geometry import box

import TAB_Hinge_Viewer_V31 as app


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
        source_folder = Path(__file__).resolve().parent
        with tempfile.TemporaryDirectory() as tmp:
            folder = Path(tmp)
            shutil.copy2(source_folder / "TAB_Hinge_Section.csv", folder / "TAB_Hinge_Section.csv")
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


if __name__ == "__main__":
    unittest.main(verbosity=2)