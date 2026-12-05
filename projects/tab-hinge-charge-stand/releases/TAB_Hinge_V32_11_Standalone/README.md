# TAB Hinge V32.11 standalone (development)

Derived from V32.10. Install Python 3.13 with Tkinter, run `py -3.13 -m pip install -r requirements.txt`, then Run_TAB_Hinge.bat or `py -3.13 TAB_Hinge_Viewer_V32_11_Standalone.py`. Choose your existing project directory containing TAB_Hinge_Section.csv. No previous viewer source is required.

## Visual comparison exceptions
Red = contact/overlap; orange = low clearance or spacing; grey = ignored for comparison. Ignored crosses and labels remain visible; live failure count and collision tables still report technical failure. Full-scan trail points are grey only when all pairs at that sample are ignored. Global exceptions apply to all mechanisms; candidate exceptions apply only when the active saved name, topology, joint coordinates and geometry match uniquely. Editing a candidate can invalidate that match. Set/restore exceptions in Library > Evaluate candidates > Inspect failures. Original collision rules, technical PASS/FAIL and graph collision bands remain unchanged.

## Project mass / CG
Setup > Mass / CG: total moving TAB mass (kg), positive integer hinge count, optional closed-state vehicle CG Y and Z (mm). Leave both CG fields blank for length-weighted TAB skin centre. Apply mass / CG saves the project values in the existing TAB_Hinge_Comparison_Settings_V32_10.json, preserving V32.10 presets/exceptions. Graph and comparison fields display the same applied inputs, and link back to Setup for editing. Changing inputs updates an open graph and invalidates cached force scores; rescan comparisons to recalculate. The optional CG marker follows the moving TAB. The legacy input-crank effort panel is separate. Force remains the quasi-static hand-path estimate, with equal load sharing; no springs/friction/inertia. These values are project-local, not automatically included in Share setup bundles.

## Validation
Run `py -3.13 -m unittest -v test_candidate_review test_visual_load`. Windows GUI and complete regression execution are outstanding. V32.10 comparison limitations still apply.
