TAB Hinge V32.6 — lift-off grace, routed links, optimization recommendations

INSTALL: close the viewer and back up the project. Extract this ZIP in the
existing project folder. Keep all four application modules (V32_3 through V32_6)
and existing V32 JSON files and geometry CSV. Launch TAB_Hinge_Viewer_V32_6.py
or Run_TAB_Hinge_V32_6.bat. No private project data is included.

LIFT-OFF: Tools > Lift-off / optimizer settings. Default 5 degrees, range 0–20.
The existing TAB/BAB seam option must be enabled. At nonzero linkage-driven
angles inside the grace range, only insufficient TAB/BAB clearance is waived
when the effective surfaces are separated. Contact/overlap remains a failure,
including buffered material envelopes. At exactly closed, the existing seam
allowance applies. Beyond the grace angle the ordinary pair clearance applies
immediately; scans include additional early samples and a sample just beyond
that angle. Manual motion, other pairs and the no-dip rule are not exempted.

DRAW LINK: Tools > Draw rigid link. Select a binary moving link; pins are
included automatically. Click intermediate centreline vertices in the closed
pose, right-click to finish, Esc to cancel. Route coordinates are stored relative
to its two pins, so it rotates as a rigid body and scales with the pin spacing
when editing geometry. It replaces the straight collision centreline and uses
the existing link half-width. It is checked against other links, TAB/BAB and
motion obstacles under the existing plane/contact policies; mounting interior
checks also use the routed centreline. Use Straighten link or Undo to revert.
The carrier's intentional attachment exemption remains unchanged. No ternary
routing, independent vertex dragging, automatic route synthesis, CAD section
or structural stress validation. Bent links may require bending/torsion checks.
Routes are persisted in project settings and new candidate snapshots. Legacy
candidates load their own straight links rather than inheriting custom routes.

OPTIMIZER SETTINGS: min/max pin span, minimum joint spacing, maximum material
length per member, maximum total material length, minimum transmission angle,
compact budget (default 64), initial step (default 10 mm), maximum per-pivot
shift from the original compact-search geometry. Zero disables optional upper
limits and the minimum angle; pin span limits and material length are distinct.
For ternary members, material length is the sum of existing modelled edges.
Uniform linear mass remains an estimate only. Existing global weights, target,
coordinate locks and clearance controls remain available. Global and regular
scans enforce the new material/angle limits; pivot displacement budget applies
only to compact search.

COMPACT SEARCH: uses locked coordinates, bounded shifts, scale/coordinate/random
trials, multiple search centres, early length screening and fine verification.
A scrollable recommendation report provides original and selected geometry,
vehicle Y/Z coordinates and offsets, member lengths, safe angle, transmission,
first collision/dip and rejection reasons. If no candidate passes, the best
rechecked near miss (or unchanged baseline) is labelled infeasible and cannot
be applied. Only a verified feasible improvement can be applied. The global
optimizer's existing algorithm remains, with the new checks and a selected
result recommendation view. No global optimum guarantee or CPU parallelism.

TEST: python -m unittest -v test_TAB_Hinge_V32_3 test_TAB_Hinge_V32_4 test_TAB_Hinge_V32_5 test_TAB_Hinge_V32_6
108 tests passed in development, plus Linux Tk GUI replay of five actual saved
candidates, route undo/redo, save/reopen and legacy-candidate restoration.
Alex still has closed link collisions under the supplied December 2 settings;
the grace cannot waive them. Four compact trials plus baseline found no feasible
candidate. Windows execution and continuous/3D collision verification remain
outstanding. Existing scans should be refreshed after changing rules/routes.
