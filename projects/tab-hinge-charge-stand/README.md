# TAB Hinge & Charge Stand — Concept Development

**Blue Sky Solar Racing · Solar vehicle body integration · Started November 2026**  
**Project phase: requirements, benchmarking and preliminary 2D mechanism synthesis.**  
*No final mechanism, detailed CATIA hinge design, validated 3D kinematics, fabricated prototype or FEA results yet.*

## Problem and engineering context

The **Top Aerobody (TAB)** carries the vehicle's solar array and must open relative to the **Bottom Aerobody (BAB)** to orient the solar cells for charging and permit access. This is not simply a hinge selection problem: the TAB is a large, comparatively flexible structure that must remain supported and controlled throughout movement.

The proposed hinge and charge-stand system must balance:

- **Motion and packaging:** Open and close without contacting the BAB, roll cage, rear fin, solar array or other structures. The TAB and BAB begin in contact at their intended closed interface.
- **Structural behaviour:** Resist unintended TAB bending, twisting and lateral motion. Avoid concentrating loads in composite mounting areas or hardpoints close to an edge.
- **Ergonomics:** Reduce the lifting effort, personnel and time needed, particularly where hinge leverage or moments are unfavorable at small opening angles.
- **Solar performance:** Choose a TAB/BAB split line compatible with solar coverage, stiffness, aerodynamics and an achievable opening path.
- **Maintenance:** Keep fasteners, hardpoints and charge supports accessible during installation and servicing.

## Current contribution — early-phase engineering definition

The work so far consists of **consolidating and drafting functions, objectives and constraints**, beginning competitor/previous-generation **benchmarking**, and mapping interfaces that will influence later concept generation. The draft requirements were prepared for team-lead review; they should not be treated as an approved final specification.

### Representative functional requirements

| Topic | Working requirement / investigation |
| --- | --- |
| Controlled opening | Enable controlled TAB opening and closing, while constraining unintended degrees of freedom |
| Charging positions | Reach **90°** and support adjustments from **30° to 90°** in increments of **3° or finer** (existing team requirement) |
| Clearance | Ensure no interference through the prescribed motion range, particularly with the roll cage, rear fin and BAB |
| TAB/BAB split | Establish a split line that balances array effectiveness, aerobody manufacturability, stiffness and hinge clearance |
| Hinge arrangement | Evaluate the number, locations and spacing of hinges; two-hinge solutions are a reference, not yet a selected design |
| Charge stands | Investigate tool-free length adjustment, stationary load capacity and access for charging operations |
| TAB removal | Preserve the team target of removal by **six or fewer people in under five minutes**, using standard tools |

These are **design inputs**, not demonstrated test outcomes. Some requirements (especially single-stand loading and tool-free adjustment) still require team confirmation.

### Preliminary benchmarking questions

Early research is comparing previous Blue Sky Solar and other teams' systems by TAB/BAB split-line reasoning, hinge mechanism family (e.g., four-bar versus six-bar), number and layout of supports, clearance path, charge-stand adjustment, and ease of assembly.

A previous-generation example used a four-bar mechanism. Research notes suggest its split line was determined primarily by composite manufacturing draft analysis, which motivates considering kinematics, stiffness and solar coverage more explicitly for the next-generation system. This is a **benchmarking observation**, not a decision to reuse that geometry.

## Preliminary mechanism synthesis software

A Python-based interactive mechanism viewer was developed to investigate candidate TAB motion paths before detailed CAD design. The tool uses cross-sectional curves exported from CATIA through DXF/CSV and supports:

- Interactive four-bar, Watt I, Watt II and Stephenson III linkage configurations, joint placement and motion preview.
- Curve classification, geometry cleanup, optional snapping and closed-position mounting regions.
- Sampled 2D clearance and interference checks, trajectory visualization and candidate comparison.
- Local pivot refinement, link-length ratios and ideal quasi-static input torque screening.
- V10: reusable geometry presets, candidate-specific geometry snapshots, motion recording and output-file management.
- V11: concealed-hinge Watt I topology with two moving ternary links, a moving TAB carrier, seven editable revolute joints, and a normalized example. Both loop closures are checked at every sampled pose.
- V12: global joint/link label toggle; distinct square ground-pivot, triangular TAB-attachment and circular moving-joint markers; optional optimizer projection onto the nearest assigned TAB/BAB curve.
- V13: sampled pairwise collision and clearance checks for every moving linkage bar against the moving TAB, BAB, roll cage, internal structure and included unassigned curves, plus link-to-link checks outside shared pin zones. Adds link/obstacle half-width envelopes, configurable joint relief zones, filled closed TAB/BAB contours, and per-pair minimum-clearance reporting.
- V14: topology-aware rigid-body grouping for ternary links, explicit per-topology out-of-plane crossing allowances (conservative default: none), named allowed/excluded mounting-boundary presets, and automatic saving of boundary changes. Separate link/body interference remains enabled even for permitted link pairs.
- V15: topology-specific editable depth-plane assignments for every physical link, including the TAB carrier, and all body/obstacle groups; multiple named planes or ALL; default layer layouts and a conservative all-links-same-plane preset. Adds a separate Chassis group, shared plot label/drag toolbar, and full boundary editing and named presets in both Geometry and Mechanism.
- V16: strict full-range sampled refinement; rejects any candidate with a collision, clearance violation, or premature closure limit anywhere in the requested input interval. Uses at most 0.5° sampling, retains existing geometry if no feasible improvement, adds a global clearance floor and higher pair-specific rules, and puts drive/scan controls, quick edits, trajectory toggles and live diagnostics beneath the plot.
- V17: responsive plot-first layout with pinned drive, path and visibility controls; smaller initial figure, wrapping quick-action rows, scrollable side tabs and a compact candidate table. Manual axes and detailed scan-range settings open separate small windows. V16 collision and optimization rules are unchanged.
- V18: TAB rotation is the prescribed driving coordinate for the slider, motion scans, refinement and trajectories. The inverse solver traces connected monotonic TAB branches and solves the internal AB angle by bracketing. Red X markers denote physical intersections and orange X markers denote insufficient clearance.

[View the V18 Python source](TAB_Hinge_Viewer_V18.py) · [Previous V17 source](TAB_Hinge_Viewer_V17.py) · [V16 source](TAB_Hinge_Viewer_V16.py)

The viewer is a preliminary design aid; it does not demonstrate a validated hinge. Collision checks are sampled in 2D and depend on the accuracy of the imported curves and user-entered half-widths. Enter half the physical link and obstacle thicknesses where CAD curves represent member centre-lines; use the joint relief radius only for intentional pin/hardpoint regions. Closed TAB/BAB contours are treated as filled projected obstacles, while roll-cage and other structure curves remain members. Abstract ground-reference edges are excluded. The TAB carrier is checked against obstacles and other links, but not against its own attached TAB. Plane-separated pairs are omitted on the assumption of adequate physical depth separation; planes are discrete occupancy labels, not measured 3D dimensions. The handle-force model is not a direct human lifting-force calculation. Vehicle geometry, project presets and candidate data are not included with the source.

### Four-bar motion demonstration

[Watch the 17-second TAB hinge simulation (MP4)](TAB_Hinge_Demo.mp4)

This screen recording illustrates preliminary four-bar motion-path exploration in the interactive viewer. It is a concept-stage demonstration, not a validated collision-free or production-ready mechanism. The portfolio copy is compressed for convenient playback.

### Running the viewer

Place the Python file alongside `TAB_Hinge_Section.csv` with columns `CurveID,X,Y`. Install dependencies with:

```powershell
python -m pip install numpy pandas matplotlib shapely pillow
python TAB_Hinge_Viewer_V18.py
```

In Geometry or Mechanism → Named mounting boundaries, save/load the allowed and excluded polygons independently of the linkage. Use Configure collision planes to assign names (e.g. P1, P2) to each rigid body or ALL for every plane. Defaults: four-bar AB=P1, CD=P2, BC=P3; Watt I AB/DCF/EG=P1, BCE/FG=P2; Watt II AB/DCE/FG=P1, BC/EF=P2; Stephenson III AB/CD/EF=P1, BCE/FG=P2. All obstacle groups default to ALL. These are proposed packaging assumptions, not 3D validation. The all-links-same-plane preset provides conservative projected screening. V14 crossing exemptions do not migrate to the plane model; rescan older candidates. The Files / Recording tab displays actual output locations. Saved JSON files and CSV comparison exports remain local; recording output is stored in `TAB_Hinge_Recordings`. Optional MP4 conversion requires FFmpeg on PATH.

## Future development log

| Stage | Status | Evidence to add here |
| --- | --- | --- |
| Requirements and preliminary benchmarking | **In progress** | Finalized FOCs, comparison matrix and team feedback |
| Concept generation and down-selection | **In progress** | Mechanism alternatives and decision matrix |
| Kinematics / packaging | **Preliminary 2D screening in progress** | Detailed CATIA motion studies and clearance validation |
| Structural analysis | Planned | Load paths, fastener and composite hardpoint assessment, ANSYS FEA |
| Prototyping | Planned | Mechanism and charging-stand prototypes, testing observations |
| Integration and validation | Planned | Installation, motion testing, measured opening effort and design review |

### Planned design artefacts

As development progresses, this page can include **concept sketches**, **TAB/BAB split-line alternatives**, **kinematic diagrams**, **CATIA assemblies**, **FEA results**, **physical prototypes** and **final validation metrics**. None are presented as finished today.

## Engineering focus

**Mechanism conceptualization · Functional requirements · Benchmarking · Kinematics planning · Composites interfaces · Design for Assembly · Structural load-path thinking · Cross-team integration**

*This is an ongoing collaborative student design-team project; individual contributions include requirements, early research and preliminary mechanism-synthesis software rather than claiming a completed hinge.*

[← Back to main engineering portfolio](../../README.md)

### V16 refinement and clearance workflow

- Set the input scan range beneath the plot. For one-direction deployment, set one endpoint to zero. Both nonzero directions are required if both endpoints are nonzero. The input drive slider limits are independent of this scan interval.
- Set the global clearance floor and optional pair-specific minimums using Clearances… or Designs → Specific pairs. The effective requirement is the maximum of the floor and pair rule; physical intersections fail even at zero clearance. Rules persist per topology and with saved candidates. Only eligible pairs in shared planes are tested, with the existing intentional connection/seam exclusions.
- Refine selected evaluates each of eight neighbouring joint positions at no more than 0.5° input spacing. The accepted candidate must reach both requested endpoints without sampled interference or premature closure. If no feasible improvement exists, the current geometry stays unchanged. A successful refinement adopts the finer scan step. Results are sampled 2D/plane screening, not continuous or 3D clearance guarantees. Rescan older candidates under the V16 settings.
- The global plot panel includes drive mode, slider, reset, limits, safe range, scan range, coordinate editing, refinement, first failure, live checks, visibility and trajectory toggles. Manual translation/rotation sliders appear only in Manual mode.

### V17 compact layout

The graph shrinks when the window is resized; drive, joint editing, quick scans, body visibility, and path toggles remain in the shared footer. Drag the divider between the plot and settings to resize the panels. Manual… opens manual motion sliders; Scan range opens detailed scan settings. All side tabs have horizontal and vertical scrolling. V16 project and candidate files remain migration sources; the V16 collision model identifier is retained because the physics and evaluation settings have not changed.

### V18 TAB-driven kinematics

- All new drive/scan angles are signed TAB rotation relative to closed (0 degrees). Choose the intended signed opening direction, e.g. 0 to 90 degrees, or -90 to 0 degrees. Limits → Reachable range sets slider limits to the sampled kinematic interval, not collision-safe limits.
- The internal AB solver remains the forward closure solver; its inverse follows a monotonic branch connected to the closed configuration. Where multiple branches produce the same signed rotation, the greatest sampled reachable range is selected. Internal branch sampling uses 0.25 degree AB increments, and inverse angle solutions use bracketed refinement. Flat TAB-angle mechanisms (e.g. pure-translation parallelograms) cannot be driven by TAB rotation alone. The sampled branch/clearance model is not a continuous or 3D guarantee.
- Red crosses mark actual intersections; orange crosses mark clearance-only violations. Small red crosses show failing sampled configurations along the B trajectory when enabled.
- Prior project geometry, candidate definitions, plane/clearance settings, and named presets remain loadable. Prior AB-based scan intervals and drive limits are reset rather than reinterpreted; previous metrics are stale and require rescanning. Recordings include requested TAB angle and internal AB angle. Effort plots use TAB angle on the horizontal axis but torque and equivalent handle force remain referenced to AB, not the actual TAB lifting point.


## Latest simulation software release — V32

The versioned Python viewer is now maintained alongside this project page.

V32 adds an initial-upward-opening feasibility check, a stronger compact-link objective, optional estimated link-mass reporting from a supplied linear mass, and an anchored mechanism-scaling control. The V31 source and regression tests are retained as a baseline.

- [V32 source code](./TAB_Hinge_Viewer_V32.py)
- [V32 regression tests](./test_TAB_Hinge_V32.py)
- [V32 setup and release notes](./README_V32.md)
- [Windows launcher](./Run_TAB_Hinge_V32.bat)

The development regression suite passed 23 tests. Vehicle geometry CSVs and local project-state files are intentionally kept out of this public repository; they remain user-managed local project data.
