TAB Hinge V32.5 — undo, no-dip opening path, adaptive optimization

INSTALL: Close the viewer, back up your project, extract the patch into the
existing project folder. Run TAB_Hinge_Viewer_V32_5.py (or the included BAT).
Keep all three application modules together and retain the existing V32 JSON
and original geometry CSV. No conversion or manual edits required.

UNDO / REDO: Buttons below the plot and Edit menu; Ctrl+Z / Ctrl+Y outside
text entries. Up to 30 session checkpoints. Covers accepted joint edits,
mechanism scaling, clearing, applying optimizer results, candidate/preset
loading, curve assignments/deletions, boundary edits, requirements applied,
shape creation/deletion and rib edits. Restores the tracked project state,
invalidates old scan and saves the restored project. Not persistent across
restarts. Does not undo saved-candidate library edits or GitHub operations.
Not all individual UI settings are independently recorded.

OPENING PATH: A hard constraint in scans and all optimizer modes. Retains
initial-upward centroid check. For all sampled TAB poses, the full TAB outline
must remain above the BAB upper convex envelope over their overlapping Y range;
both outboard TAB seam points must also remain at or above their respective
closed Z heights even outside the BAB footprint. Closed contact is accepted
within 0.1 mm numerical tolerance; existing clearance rules still apply.
The convex envelope intentionally bridges BAB gaps, so it can be conservative.
This is not a monotonically rising constraint: descent is allowed while above
these floors. Path sampling at 0.5 degrees or finer, with an extra 0.1-degree
initial sample. Not continuous 3D collision certification. Check tab reports
path pass/fail and first dip angle; First failure can jump to the dip.
Old metrics need rescanning. TAB and BAB must be assigned.

COMPACT REFINEMENT: Tools > Compact refinement. Default 48 trial budget plus
baseline. Adaptive step reductions, both signs of each unlocked coordinate,
combined perturbations, whole-mechanism scaling with placement-aware path-fit
centre, coarse screening and <=0.5-degree fine recheck before acceptance.
The original stays unchanged unless a shorter feasible candidate is approved.
Global search and eight-neighbour refinement also enforce the path rule.
No global optimum guarantee. Cancellation between candidate scans.

TESTS: 86 automated tests passed (67 prior + 19 new). Actual December 2 saved
project replay: Alex 4 Bar loaded, undo/redo, clear/undo, save and reopen passed.
Alex's 95-degree branch passed the new path rule; the overall collision scan
failed (safe collision opening 0 degrees under saved settings). Eight new
compact trials plus baseline rejected by existing constraints; no change.
Windows-specific testing remains outstanding. No private project geometry or
candidate data included. Shared library setup from V32.4 remains unchanged.

Run tests: py -3.13 -m unittest -v test_TAB_Hinge_V32_3 test_TAB_Hinge_V32_4 test_TAB_Hinge_V32_5
