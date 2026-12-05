# TAB Hinge & Charge Stand — Concept Development

**Blue Sky Solar Racing · Solar vehicle body integration · Started November 2026**  
**Current software baseline: V32 · Project phase: preliminary 2D synthesis and packaging assessment**  
*No final hinge, validated 3D mechanism, detailed production CATIA assembly, FEA result or fabricated prototype is claimed.*

## Problem and engineering context

The **Top Aerobody (TAB)** carries the vehicle's solar array and must open relative to the **Bottom Aerobody (BAB)** to orient the solar cells for charging and permit access. This is not simply a hinge-selection problem: the TAB is a large, comparatively flexible structure that must remain supported and controlled throughout movement.

The proposed hinge and charge-stand system must balance:

- **Motion and packaging:** Open and close without contacting the BAB, roll cage, rear fin, solar array or other structures. The TAB and BAB begin in contact at their intended closed interface.
- **Structural behaviour:** Resist unintended TAB bending, twisting and lateral motion. Avoid concentrating loads in composite mounting areas or hardpoints close to an edge.
- **Ergonomics:** Reduce lifting effort, personnel and setup time, particularly where hinge leverage or moments are unfavourable at small opening angles.
- **Solar performance:** Choose a TAB/BAB split line compatible with solar coverage, stiffness, aerodynamics and an achievable opening path.
- **Maintenance:** Keep fasteners, hardpoints and charge supports accessible during installation and servicing.

## Current project contribution

The work combines early functional-requirement development, previous-generation and competitor benchmarking, interface definition, and a custom mechanism-synthesis tool. The draft requirements are working design inputs for team review, not an approved final specification.

### Representative functional requirements

| Topic | Working requirement / investigation |
| --- | --- |
| Controlled opening | Enable controlled TAB opening and closing while constraining unintended degrees of freedom |
| Charging positions | Reach **90°** and support adjustments from **30° to 90°** in increments of **3° or finer** (existing team target) |
| Clearance | Avoid interference through the prescribed motion range, particularly with the BAB, roll cage, rear fin and internal structure |
| TAB/BAB split | Balance solar coverage, aerobody manufacturability, stiffness and hinge clearance |
| Hinge arrangement | Evaluate hinge count, location and spacing; two hinges remain a reference, not a selected design |
| Charge stands | Investigate tool-free length adjustment, stationary load capacity and charging access |
| TAB removal | Preserve the team target of removal by **six or fewer people in under five minutes**, using standard tools |

These are design inputs, not demonstrated test outcomes. Single-stand loading, tool-free adjustment and other team-level requirements still require confirmation.

### Preliminary benchmarking

Benchmarking considers previous Blue Sky Solar and other teams' systems: TAB/BAB split-line reasoning, mechanism family (four-bar versus six-bar), support count and layout, clearance path, charge-stand adjustment, and assembly/service access. A previous-generation four-bar example motivates evaluating kinematics, stiffness and solar coverage together; it is not a decision to reuse that geometry.

## TAB Hinge synthesis software — V32

A Python desktop application imports cross-sectional curves exported from CATIA as CSV and screens candidate hinge mechanisms before detailed CAD design.

**Current files**

- [V32 application source](./TAB_Hinge_Viewer_V32.py)
- [V32 regression tests](./test_TAB_Hinge_V32.py)
- [V32 release notes and setup](./README_V32.md)
- [Python dependencies](./requirements.txt)
- [Windows launcher](./Run_TAB_Hinge_V32.bat)
- [V31 source baseline](./TAB_Hinge_Viewer_V31.py) · [V31 regression tests](./test_TAB_Hinge_V31.py)
- [V18 historical source snapshot](./TAB_Hinge_Viewer_V18.py)

### V32 changes

1. **Initial upward-opening feasibility.** The application measures the TAB geometry centroid's vertical movement over the first **0.5°** in both signed TAB-rotation directions, using calibrated vehicle Z (positive upward). When a mechanism is installed, V32 selects the sign that initially raises the TAB. The optimizer makes the same choice for each candidate and rejects mechanisms without an upward initial branch. This is an initial-direction requirement; the TAB is not required to keep moving upward throughout the complete deployment.
2. **Stronger compact-link objective.** The default weight on total moving-link centreline length increases from **5 to 15**. With identical member material and cross-section, shorter total link length is a useful mass proxy.
3. **Optional link-mass estimate.** Requirements → Mounting accepts a uniform member linear mass in kg/m. If supplied, the viewer estimates moving-link mass as total centreline length in metres multiplied by that value. It does not infer material, section dimensions or the mass of pins, brackets or fasteners.
4. **Anchored mechanism scaling.** Mechanism → Scale mechanism scales moving-joint offsets about the centroid of the fixed pivots while leaving fixed mounting pivots unchanged. This is a packaging scale, not a strict uniform scaling of the complete linkage including its ground link. The candidate is checked for constructibility and initial upward motion; run a fresh collision scan after applying it.
5. **Separate V32 project files.** On first launch, V32 creates V32 state/settings files and copies available V31 project data into the new versioned files. V31 files are not overwritten. Migrated candidate metrics are marked stale and require rescanning.

### Cumulative application capabilities

- **Mechanism families:** Four-bar, Watt I, Watt II and Stephenson III topologies, with editable revolute-joint coordinates, example mechanisms, assembly-branch handling and TAB-driven inverse kinematics.
- **TAB-driven motion:** Signed TAB rotation relative to the closed pose is the driving coordinate for the slider, playback, trajectories, scans and refinement. The solver follows the closed-connected branch rather than jumping between assembly branches.
- **Geometry management:** Import and classify section curves; show/hide, delete, undo and restore curves; save named geometry presets; retain candidate-specific geometry snapshots; and persist joint, boundary and display settings.
- **Mounting constraints:** Define the vehicle interior, TAB attachment band, canopy mounting deck, allowed/excluded closed-position regions and motion-region exclusions. Apply minimum joint spacing and minimum/maximum link lengths.
- **Physical link model:** Group ternary members as rigid bodies and assign links and obstacles to named depth planes. Plane assignments are discrete packaging assumptions, not measured 3D locations.
- **Clearance and collision checks:** Use finite link/obstacle-width envelopes, local pin-footprint handling, surface-to-surface gaps, explicit closed-seam allowance, ground-support exemptions, and sampled link/TAB/body interference checks. Hidden components remain included in the analysis.
- **Clearance rules:** The default global surface clearance is **25.4 mm**. A pair-specific value is an absolute override and may be lower, higher or zero; zero still rejects physical overlap. Joint-centre spacing is a separate rule. Roll-cage grace is handled separately from the global clearance.
- **Ribs and stiffeners:** Add multiple polygonal or profile-based mounting-rib envelopes, enable/disable them independently, and check TAB clearance against active ribs.
- **Vehicle and service objectives:** Use calibrated vehicle Y–Z coordinates, editable suspension references, hinge-side mirroring, 90° UCA-edge accessibility, local TAB/BAB service gap, seam extraction, swept-envelope area and TAB elevation relative to the BAB rim.
- **Analysis and candidate library:** Run live pose checks and full-range scans, inspect first failures and contact locations, view trajectories and transmission angles, save/shortlist candidates, compare metrics and export candidate data to CSV.
- **Optimization:** Use differential evolution followed by local refinement, with topology selection, coordinate locks, evaluation budget, seed, pause/cancel and candidate rescanning. An eight-neighbour refinement checks the full configured sampled motion range. A tolerance study perturbs joint coordinates and reports sampled robustness.
- **Recording and diagnostics:** Record motion to GIF and pose CSV/JSON, optionally convert to MP4 with FFmpeg, measure distances in the plot, and export a diagnostic ZIP containing the current geometry/state and analysis data.

The default weighted objective includes UCA accessibility, local service gap, clearance, transmission-angle quality, seam extraction, swept-envelope area, compact-link length/mass proxy and TAB elevation. Weights are normalized; the link-length/mass-proxy weight is 15 in V32. The optimizer returns best-found candidates, not a guaranteed global optimum.

### Coordinate and geometry setup

The viewer expects a local TAB_Hinge_Section.csv beside the Python source, with columns CurveID,X,Y. **The vehicle-specific CSV is intentionally not committed to this public repository.** Export the appropriate section from CATIA and keep the project geometry and saved local state in a separate working folder.

V32 currently uses a **provisional 2× drawing scale** and a **77 mm BAB ground-clearance offset**. Verify the scale against a known CATIA dimension and confirm the vehicle-coordinate origin and axis signs before relying on dimensional or accessibility results. The default coordinate convention is vehicle Y lateral and vehicle Z vertical, with positive Z upward.

### Running the viewer

Use Python 3.10 or later; Python 3.13 is the tested development target. On Windows, install the dependencies and launch:

~~~powershell
py -3.13 -m pip install -r requirements.txt
py -3.13 TAB_Hinge_Viewer_V32.py
~~~

Alternatively, double-click Run_TAB_Hinge_V32.bat. Keep TAB_Hinge_Section.csv in the same folder as the application. Tkinter is included with the standard Windows Python installer. FFmpeg is optional and is only required for MP4 conversion.

Run the regression suite from the application folder:

~~~powershell
py -3.13 -m unittest -v test_TAB_Hinge_V32.py
~~~

The 23-test suite uses synthetic geometry fixtures and does not require the vehicle CSV. It covers clearance semantics, V30/V31 migration, V32 migration, anchored scaling, upward-direction selection and optimizer feasibility. The development environment passed all 23 tests; GUI startup was also smoke-tested in a virtual display. Windows validation on the target machine remains outstanding.

### Local project files and data

The application creates versioned local files for geometry assignments, deleted curves, mechanisms, candidates, geometry/boundary presets, label layout and V32 requirements. It can also create:

- TAB_Hinge_Design_Comparison_V32.csv when the comparison export is requested.
- TAB_Hinge_Recordings/ for GIF, CSV, JSON and optional MP4 recordings.
- TAB_Hinge_Diagnostics/ for diagnostic ZIP exports.
- TAB_Hinge_V32_Errors.log for refinement/callback errors.

These files are stored beside the application/section CSV, not in the VS Code working directory. The project .gitignore excludes the vehicle CSV and generated local state/output files. Diagnostic ZIPs contain geometry and joint/state information; inspect them before sharing. Nothing is automatically uploaded.

### Motion demonstration

[Watch the 17-second TAB hinge simulation (MP4)](./TAB_Hinge_Demo.mp4)

This screen recording illustrates preliminary four-bar motion-path exploration. It is a concept-stage demonstration, not a validated collision-free or production-ready mechanism.

### Model assumptions and limitations

- The application is a **planar, sampled 2D kinematic screening tool**. It is not a 3D mechanism solver, continuous collision detector or substitute for final CATIA interference checks.
- Collision results depend on the imported section geometry, assigned member/obstacle widths, pin footprints, plane assignments and scan resolution. A coarse scan can miss a short-lived contact between samples.
- Depth planes are discrete occupancy labels. Treating two bodies as plane-separated assumes adequate real out-of-plane separation; the software does not establish that separation.
- The 2× drawing scale and 77 mm vertical offset are provisional until verified against CAD.
- UCA accessibility and local service gap are geometric proxies, not validated hand/tool access envelopes. TAB elevation is a geometric shading proxy, not a solar-irradiance or electrical-output calculation.
- The optional mass estimate assumes one uniform kg/m value for all moving links. It excludes non-link hardware and does not replace a mass-properties model.
- The compact-link objective is a heuristic preference, not a strength, stiffness, buckling or fatigue constraint. The global optimizer is best-found, not a proof of a global optimum; the Pareto flag is limited and is not an NSGA-II optimizer.
- Effort/torque estimates are idealized quasi-static screening. The equivalent handle-force estimate is not a direct human lifting-force calculation at the actual TAB lifting point.
- No longitudinal stiffness, composite hardpoint stress, modal/natural-frequency analysis, structural FEA, physical prototype testing or final validation is represented here.

## Future development log

| Stage | Status | Evidence to add |
| --- | --- | --- |
| Requirements and preliminary benchmarking | **In progress** | Approved FOCs, comparison matrix and team feedback |
| Concept generation and down-selection | **In progress** | Mechanism alternatives and decision matrix |
| Kinematics / packaging | **Preliminary 2D screening in progress** | Detailed CATIA motion studies and 3D clearance validation |
| Structural analysis | Planned | Load paths, fasteners, composite hardpoints and FEA |
| Prototyping | Planned | Mechanism and charge-stand prototypes, measured test results |
| Integration and validation | Planned | Installation, motion testing, measured opening effort and design review |

## Engineering focus

**Mechanism conceptualization · Functional requirements · Benchmarking · Kinematics · CAD integration · Design for Assembly · Composite interfaces · Structural load-path thinking · Cross-team integration**

*This is an ongoing collaborative student design-team project. The current contribution includes requirements development, early research and preliminary mechanism-synthesis software—not a completed hinge.*

[← Back to main engineering portfolio](../../README.md)


## Simulation software patch release — V32.1

V32.1 fixes candidate-loading failures caused by partial or legacy requirement settings, including the reported `KeyError: 'signs'`. Missing or malformed candidate coordinate signs now inherit the active project's orientation; valid saved candidate settings remain intact.

- [V32.1 application source](./TAB_Hinge_Viewer_V32_1.py)
- [V32.1 regression tests](./test_TAB_Hinge_V32_1.py)
- [V32.1 installation notes](./README_V32_1.md)
- [Windows launcher](./Run_TAB_Hinge_V32_1.bat)

Verification: 28 regression tests passed in the development environment. The supplied diagnostic archive was a V24 snapshot and did not contain the specific “Alex 4 Bar” candidate record, so that exact record could not be replayed.


## V32.2 — Candidate loading repair

- [Application](./TAB_Hinge_Viewer_V32_2.py)
- [Regression tests](./test_TAB_Hinge_V32_2.py)
- [Installation notes](./README_V32_2.txt)

Corrects incomplete placement-validator settings during candidate loading. Restores the saved geometry, coordinate settings and closed-contact allowances, and saves after synchronizing motion settings. All 31 regression tests passed; five actual saved candidates loaded successfully during a GUI replay, including a save/restart check. The project data used for validation remains private. Windows-specific V32.2 validation is pending.

## Simulation release V32.3 — proportional scaling

All mechanism joints, including grounded pivots, scale uniformly. The scale tool preserves link-length ratios and angular kinematics, and offers a placement-aware best-fit centre to reduce the full-size TAB's sampled path displacement. The ground-pivot-centroid option remains available. Scaling requires fresh collision and clearance validation.

- [Application](./TAB_Hinge_Viewer_V32_3.py)
- [Regression tests](./test_TAB_Hinge_V32_3.py)
- [Release notes and setup](./README_V32_3.txt)
- [Windows launcher](./Run_TAB_Hinge_V32_3.bat)

Verification: 35 regression tests passed; saved-candidate scaling and save/reopen were exercised in a development GUI replay. Windows validation remains outstanding. Private geometry and candidate data are not published.

## Simulation release V32.5 — undo and opening-path optimization

- [Application](./TAB_Hinge_Viewer_V32_5.py)
- [Regression tests](./test_TAB_Hinge_V32_5.py)
- [Release notes and setup](./README_V32_5.txt)
- [Windows launcher](./Run_TAB_Hinge_V32_5.bat)

Keep the V32.3 and V32.4 application modules in the same directory. Existing V32 project saves remain compatible. V32.5 adds session undo/redo, a full-range sampled TAB opening-path constraint relative to the BAB upper envelope and closed seam heights, and adaptive compact refinement with coordinate locks and fine collision verification. Older candidate metrics require revalidation. All 86 regression tests passed in the development environment; GUI replay verified undo/redo and save/reopen. Windows testing and continuous 3D collision verification remain outstanding. No private project data is included.

## V32.6–V32.7 — Rigid link routing and optimizer workflow

V32.6 adds adjustable TAB/BAB lift-off grace (clearance only), custom rigid routed two-pivot links, material-length limits and detailed compact-search recommendations. V32.7 adds angular joint relocation, hard numerical goal constraints, batch candidate rescanning, a permanently visible Optimize tab, rough/refine/fine-polish controls, and permissive seed placement while retaining mounting checks during scans and optimization.

- [V32.7 application](./TAB_Hinge_Viewer_V32_7.py)
- [V32.7 instructions](./README_V32_7.txt)
- [V32.7 tests](./test_TAB_Hinge_V32_7.py)
- [Windows launcher](./Run_TAB_Hinge_V32_7.bat)

Install all application modules V32.3 through V32.7 together. The viewer continues to use the V32 local state files. Development verification: 122 regression tests passed, and a six-record GUI batch scan (five saved candidates plus an intentionally incomplete record) completed without scan errors. Windows validation remains outstanding. No vehicle geometry or private candidate data is published.

## V32.8 — Project folder recovery and kinematic lock-out diagnostics

- [V32.8 application](./TAB_Hinge_Viewer_V32_8.py)
- [Release notes and installation instructions](./README_V32_8.txt)
- [Regression tests](./test_TAB_Hinge_V32_8.py)
- [Windows launcher](./Run_TAB_Hinge_V32_8.bat)

Keep all application modules V32.3 through V32.8 together. If the geometry CSV is missing, the application offers to open the parent project folder or lets the user select the existing project folder. The Check and Optimize tabs report conservative sampled TAB-driven kinematic reach in both directions, separately from collision-limited opening. An optional minimum kinematic reach constraint and target angular reserve are available. The pivot editor is renamed Rotate joint about pivot. The existing V32 saves remain compatible; rescan candidates for updated metrics.

Development verification: 132 regression tests passed across isolated version runs; Windows-specific GUI validation remains outstanding. The sampled reach is not an exact singularity calculation or proof of mechanical locking under load. No private vehicle geometry, saved designs, or diagnostic archives are included.

## V32.8 standalone release — recommended download

- [Download complete standalone ZIP](./releases/TAB_Hinge_V32_8_Standalone.zip)
- [Independent release folder](./releases/TAB_Hinge_V32_8_Standalone/)
- [Standalone Python application](./releases/TAB_Hinge_V32_8_Standalone/TAB_Hinge_Viewer_V32_8_Standalone.py)

Every new release should be independently runnable: a single viewer source file with no dependency on earlier viewer files, its own requirements, launcher, instructions and regression tests, and a downloadable ZIP. The private project CSV and JSON files remain separate. V32.8 standalone embeds the exact previous viewer sources with isolated namespaces. It passed 136 regression tests and a Linux GUI launch and diagnostic export with a temporary copy of the saved project. Windows-specific validation is outstanding.


## V32.10 candidate evaluation (development)

- [Independent standalone folder](./releases/TAB_Hinge_V32_10_Standalone/)
- [Viewer source](./releases/TAB_Hinge_V32_10_Standalone/TAB_Hinge_Viewer_V32_10_Standalone.py)
- [Instructions](./releases/TAB_Hinge_V32_10_Standalone/README.md)

Weighted candidate evaluation, comparison-only exceptions, common or saved setup scans, and closed-state grace in Setup. V32.9 force graphs and Share retained. GUI and regression validation pending.


## V32.11 review visualization and project load inputs (development)

- [Independent standalone release folder](./releases/TAB_Hinge_V32_11_Standalone/)
- [Standalone Python viewer](./releases/TAB_Hinge_V32_11_Standalone/TAB_Hinge_Viewer_V32_11_Standalone.py)
- [Installation and usage](./releases/TAB_Hinge_V32_11_Standalone/README.md)

Grey comparison-ignored collision markers and labels, shared Setup mass/CG/hinge count for graphs and candidate scoring, optional moving CG marker. Technical failure checks remain unchanged. Existing V32.10 comparison settings are reused. GUI and full regression validation pending.


## V32.12 bulk failure review and visual preview (development)

- [Standalone release folder](./releases/TAB_Hinge_V32_12_Standalone/)
- [Viewer](./releases/TAB_Hinge_V32_12_Standalone/TAB_Hinge_Viewer_V32_12_Standalone.py)

Ignore all eligible failures in the selected candidate, separate global exception actions, multi-select, and automatic collision-pose preview including common-setup snapshots. GUI/regression validation pending.


## V32.13 operating comparison and exports (development)

- [Standalone release folder](./releases/TAB_Hinge_V32_13_Standalone/)
- [Viewer](./releases/TAB_Hinge_V32_13_Standalone/TAB_Hinge_Viewer_V32_13_Standalone.py)

Initial-only dip check, graded opening and clearance, physical-contact-limited operating range, force-curve overlay, criterion descriptions, CSV/PNG/GIF comparison export. Strict scan diagnostics retained separately. GUI and regression validation pending.


## V32.14 dual GIF comparison exports (development)

- [Standalone release folder](./releases/TAB_Hinge_V32_14_Standalone/)
- [Viewer](./releases/TAB_Hinge_V32_14_Standalone/TAB_Hinge_Viewer_V32_14_Standalone.py)

Clean adjusted-opening GIF and full kinematic diagnostic GIF with red/orange/grey collision markers per candidate, plus export manifest. Zero-travel designs can export a closed-state GIF. Prior comparison tools retained. GUI and regression validation pending.


## V32.15 organized engineering handoff (development)

- [Standalone release folder](./releases/TAB_Hinge_V32_15_Standalone/)
- [Viewer](./releases/TAB_Hinge_V32_15_Standalone/TAB_Hinge_Viewer_V32_15_Standalone.py)

First-contact and full kinematic GIFs, readable engineering comparison tables, measured-unit graphs, organized ZIP handoff, optional interactive app and project snapshot. GUI/export/reopen and regression validation pending.
