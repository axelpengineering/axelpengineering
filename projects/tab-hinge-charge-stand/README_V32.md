# TAB Hinge Viewer V32

V32 is the current versioned Python desktop application for preliminary TAB/BAB hinge mechanism synthesis, TAB-driven motion simulation, sampled collision/clearance screening and candidate optimization.

## V32 changes

- **Initial opening direction:** Measures TAB geometry-centroid vertical displacement over the first 0.5° in both signed TAB-angle directions using calibrated vehicle Z (positive upward). The application selects the sign that initially raises the TAB; the optimizer does the same for each candidate. A mechanism without an upward initial branch is infeasible. This is an initial-motion check, not a requirement that the TAB continue rising through the entire deployment.
- **Compact-link objective:** Increases the default total moving-link centreline-length objective weight from 5 to 15. With identical member material and cross-section, this is a useful mass proxy.
- **Optional mass estimate:** Requirements → Mounting accepts a uniform linear mass in kg/m and reports estimated moving-link mass as total centreline length [m] × linear mass [kg/m]. No material, section dimensions or hardware mass is inferred.
- **Anchored scaling:** Mechanism → Scale mechanism scales moving-joint offsets about the centroid of the fixed pivots while preserving fixed mounting pivots. This is not a uniform scale of the ground link. The candidate must remain constructible and retain initial upward motion. Run a new collision scan after applying a scale.
- **Versioned migration:** V32 creates separate V32 project/settings files. Available V31 state, candidates and presets are copied forward without overwriting V31 files. Migrated candidates are marked for rescanning.

## Cumulative software scope

- Four-bar, Watt I, Watt II and Stephenson III linkages.
- TAB-angle-driven inverse kinematics on closed-connected branches.
- CATIA section-CSV import, curve classification, delete/restore and reusable geometry presets.
- Vehicle Y–Z coordinate calibration, interior/mounting regions, TAB attachment band, canopy deck and role/plane-specific restrictions.
- Plane-aware rigid-body grouping, link/obstacle width envelopes, pin-contact handling, stiffener/rib envelopes and ground-support exceptions.
- Live pose checks, sampled full-range collision scans, contact/first-failure inspection, trajectory overlays and transmission-angle reporting.
- Global clearance default of 25.4 mm; pair-specific clearances are absolute overrides. A zero value still rejects actual overlap. Joint-centre spacing and roll-cage grace are separate rules.
- Candidate library, CSV comparison export, eight-neighbour local refinement, differential-evolution search, coordinate locks, tolerance study and limited Pareto screening.
- Motion playback/recording, distance measurement and diagnostic ZIP export.

## Windows setup

Use Python 3.10 or later; Python 3.13 is the development target. Keep TAB_Hinge_Viewer_V32.py and your own TAB_Hinge_Section.csv in the same local folder. The CSV must contain CurveID,X,Y columns. The vehicle-specific geometry is intentionally not included in this public repository.

Install dependencies and launch:

~~~powershell
py -3.13 -m pip install -r requirements.txt
py -3.13 TAB_Hinge_Viewer_V32.py
~~~

Alternatively, double-click Run_TAB_Hinge_V32.bat. Tkinter is part of the standard Windows Python installation. FFmpeg is optional and is used only for MP4 conversion.

## Regression tests

~~~powershell
py -3.13 -m unittest -v test_TAB_Hinge_V32.py
~~~

The suite contains 23 tests and uses small synthetic geometry fixtures; it does not require the private vehicle CSV. The development environment passed all 23 tests, Python compilation and a GUI-startup smoke test in a virtual display. Windows-specific validation on the target machine remains outstanding.

## Local files and migration

On first launch, V32 creates its own versioned settings and project files. When V31 files exist in the same folder, V32 copies supported project state, candidates and presets into V32 files. The V31 originals remain unchanged. Candidate analysis results are marked stale where a rescan is required.

Geometry CSVs, local project state, candidate libraries, presets, recordings and diagnostic ZIPs are not part of this public source release. They remain in the local project folder and are excluded by .gitignore. Diagnostic ZIPs contain geometry and joint/state information; review them before sharing.

## Engineering limitations

This is a sampled planar 2D screening tool, not a 3D kinematic solver or continuous collision detector. Depth-plane assignments are packaging assumptions, not measured 3D dimensions. Results depend on the imported curves, calibration, member/obstacle widths, pin-contact settings and sampling interval.

The 2× drawing scale and 77 mm BAB ground-clearance offset are provisional and must be checked against a known CAD dimension. UCA accessibility, service gap and TAB elevation are geometric proxies. The optional mass estimate assumes uniform linear mass. The optimizer is best-found heuristic search, not proof of a global optimum. Structural stiffness, composite stresses, FEA, fatigue, modal response, physical testing and final CAD validation are outside the current application scope.

## Repository files

- TAB_Hinge_Viewer_V32.py — current application
- test_TAB_Hinge_V32.py — 23 regression tests
- TAB_Hinge_Viewer_V31.py — previous source baseline
- test_TAB_Hinge_V31.py — previous regression tests
- requirements.txt — Python dependencies
- Run_TAB_Hinge_V32.bat — Windows launcher
- TAB_Hinge_Demo.mp4 — concept-stage motion recording

The section CSV and user-specific project state are intentionally not published.


## V32.1 compatibility patch

For candidate-load errors such as `KeyError: 'signs'`, use [TAB_Hinge_Viewer_V32_1.py](./TAB_Hinge_Viewer_V32_1.py). It completes partial saved requirement dictionaries and preserves the active project's coordinate orientation when candidate signs are missing or malformed. It continues using the existing V32 project-data files.
