# TAB Hinge V32.14 standalone (development)

Independent viewer based on V32.13. Install Python 3.13 with Tkinter and run `py -3.13 -m pip install -r requirements.txt`. Run Run_TAB_Hinge.bat or the standalone Python file; select the existing project folder containing TAB_Hinge_Section.csv.

## Dual GIF exports
Library > Evaluate candidates > Rescan all > Export best candidates. Choose the number of ranked designs and destination. For every candidate the export attempts two GIFs:

- `01_Name_adjusted.gif`: adjusted comparison opening, respecting ignored collision-pair exceptions, clean rendering without failure crosses. Presentation only, not proof of collision-free motion.
- `01_Name_full_kinematic.gif`: intended-direction, closed-connected sampled kinematic reach, including travel beyond the configured scan angle and any collisions, up to the existing 180-degree inverse solver horizon. Red crosses = contact/overlap; orange = low clearance; grey = ignored for comparison. Collision checks are recomputed at each rendered pose using frozen scan geometry/settings. Near-closed angles and known failure transitions are included. A numerically unreachable full-range endpoint is backed off to a solved pose.

Both animations open and close; zero-range candidates receive a static labelled closed pose if solvable. `gif_manifest.csv` records requested/rendered ranges and any export errors by candidate and mode. Existing CSV, scoring settings and score/force/transmission graphs are preserved. Force graphs still show raw usable motion. GIFs are sampled kinematic visualizations, not continuous collision guarantees. Neither changes the technical verdict or candidate library.

Existing mass/CG, initial lift check, grading, exception settings and failure preview are retained. Run `py -3.13 -m unittest -v test_candidate_review test_visual_load test_bulk_preview test_operating_review test_gif_export`. Tests supplied; full Python execution and Windows GUI validation remain outstanding. No vehicle geometry is included.
