# TAB Hinge V32.15 standalone (development)

Independent viewer based on V32.14. Install Python 3.13 with Tkinter and run `py -3.13 -m pip install -r requirements.txt`. Run Run_TAB_Hinge.bat or the standalone Python file; select the existing project folder containing TAB_Hinge_Section.csv.

## Engineering handoff
Library > Evaluate candidates > Rescan all > Export best candidates. Choose the number of top-ranked designs for detailed plots/animations, choose whether to include the interactive viewer and geometry, and select a destination. Creates a timestamped handoff folder and ZIP.

- OPEN_COMPARISON.html: offline readable tables of engineering metrics, scores and criterion explanations, including actual measurement angles, missing values and force assumptions.
- Tables: Engineering_Comparison.csv, Scoring_Details.csv, Failure_Details.csv, Force_Curves.csv, Motion_Clearance_Curves.csv, GIF_Manifest.csv. Includes all candidates; full-branch first-contact extents computed for exported top candidates.
- Graphs: seven PNG comparisons, including opening/reach, force/transmission, clearance/access/elevation, packaging/material, force curves, geometry curves and scores. Top-ranked candidates only.
- Animations: one folder per exported candidate, with first_collision.gif (clean; no comparison exceptions, stops just before first sampled physical contact over full intended branch) and full_kinematic.gif (full reach; red/orange/grey diagnostic crosses). Zero opening gives a static closed image if solvable.
- Data: scoring settings and detailed comparison measurements.
- App (optional): standalone Python source, requirements, Windows install/launch scripts, geometry CSV, all original saved candidate designs, current applied project state, saved configuration, comparison settings and available presets. It is an independent writable copy; no original project saves are overwritten. Lead must install Python/dependencies and rescan to regenerate comparison caches. Contains private design data, so only share with authorized recipients.

The first-contact search samples at <=0.5 degree with additional near-closed samples, refines the first sampled contact bracket, and rechecks rendered poses. It honors physical collision settings (including configured seam and plane exemptions), not review-only waivers. Clearance-only violations do not stop the GIF. Full kinematic reach is bounded by the 180-degree solver horizon. These are sampled results, not continuous collision guarantees. Raw comparison metrics are bounded by the configured scan; first-contact export can extend beyond that scan if no contact occurs. No compiled executable is supplied.

Run `py -3.13 -m unittest -v test_candidate_review test_visual_load test_bulk_preview test_operating_review test_gif_export test_handoff`. Tests supplied; full Python execution, Windows GUI and actual export/reopen validation remain outstanding. Previous releases remain untouched.
