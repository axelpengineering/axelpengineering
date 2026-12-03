TAB HINGE V32.4 — project sharing and collaboration

INSTALL
Back up your project, extract this ZIP into the folder containing your original
TAB_Hinge_Section.csv and V32 JSON files. Launch TAB_Hinge_Viewer_V32_4.py or
Run_TAB_Hinge_V32_4.bat. V32.4 imports the included V32.3 core; keep both Python
application files together. Your existing V32 saves remain compatible.

PROJECT MENU
Export project ZIP: saves current state and packages CSV, candidate library,
settings, geometry and boundary presets, and label layout if present. Optional
bug-report inclusion. Import project ZIP: validates manifest/checksums, CSV and
candidate records, extracts into a NEW folder, and opens another app instance.
Never overwrites an existing project. Share the ZIP privately with teammates.
No geometry or project files are uploaded by the export itself.

Report a bug: describe actual/expected behavior and steps to reproduce. Attach
an optional PNG/JPEG/WebP screenshot. Diagnostic ZIP includes the report, plot,
settings, contact diagnostics and both application sources. Review it before
sharing: it contains private geometry and candidates. The report is kept in
memory for the current session and can be included in subsequent project ZIPs.

VIEW MENU
Mouse wheel over plot: zoom about pointer; View > Zoom out/in, Fit, and Toggle
instructions. Long static instructions hidden by default. Existing tooltips and
short status messages remain available.

TOOLS MENU
Create shape: draw a filled polygon (left-click vertices, right-click finish,
Escape cancels), or enter a rectangle/ellipse in vehicle Y/Z coordinates.
Choose collision plane and TAB/link scope. Shapes are existing Motion exclusion
regions and can be deleted in Setup > Planes. They are not new CAD curves or
3D models. Ellipses use 64 polygon vertices. Recheck mechanism motion after edits.
Compact refinement: uses current mechanism, coordinate locks, current clearance
and mounting constraints, seed, and refinement step. Tests all-pivot scale
trials plus local pivot perturbations. Feasible candidates are ranked primarily
by moving-link length; a near-feasible candidate can guide further trials.
Every accepted result is checked with a scan step no larger than 0.5 degrees.
The trial budget is in addition to one baseline evaluation. It does not prove
continuous collision-free motion or a global optimum. Cancel between scans.
The original geometry stays active until the user confirms a shorter result.

SHARED LIBRARY (GITHUB)
1. Create a dedicated PRIVATE repository (e.g. TAB-Hinge-Designs), initialized
   with a README. Invite your teammate as a collaborator. Do not use your public
   portfolio repository. Confirm team permission to share design coordinates.
2. Each teammate installs Git, signs in via Git Credential Manager/VS Code,
   and clones that same repository to a separate folder. Keep your geometry CSV
   in the simulation project folder, NOT the Git clone. Both need the same CSV.
3. Shared library > Choose GitHub clone selects the root of the clone.
4. Save a candidate, select its row, then Publish selected four-bar. Pull designs
   adds compatible records locally without overwriting existing designs.
5. Optional auto-pull every two minutes while the viewer is open. Optional
   auto-publish newly saved four-bars (manual Save candidate) requires explicit
   consent. Both default OFF on each launch. Imported or previously saved
   candidates are not automatically republished. If busy, save remains local;
   manually publish later. No background sync when app is closed.
6. Files have immutable content-derived IDs. Same-name revisions receive a
   distinct local name. Imported designs require a new scan. Git uses fast-forward
   pulls and ordinary pushes; no force pushes. A dirty or diverged clone requires
   manual Git resolution. The app does not store passwords or access tokens.
   Records contain coordinates, settings, saved metrics and classification IDs,
   but not the source CSV or diagnostic ZIP. Treat even these records as private.

VERIFICATION
67 unit/regression tests passed (35 inherited + 32 new) in Linux/Python 3.13.
Real saved-project GUI replay: five candidates loaded with matching coordinates;
export/import and reopening worked; diagnostic ZIP included the bug report;
Alex's candidate record round-tripped; zoom and instruction toggle worked.
Local two-clone Git test passed. Actual GitHub authentication from a Windows
client has not been tested. New compact search was exercised on Alex's actual
95-degree candidate; initial four evaluations were rejected, no change applied.
No private vehicle data included in the release package.

Run tests: py -3.13 -m unittest -v test_TAB_Hinge_V32_3 test_TAB_Hinge_V32_4
Dependencies: numpy pandas matplotlib shapely scipy pillow; Git optional for sync.
