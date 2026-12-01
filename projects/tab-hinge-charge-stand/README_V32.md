# TAB Hinge Viewer V32

Versioned Python desktop application for 2D TAB/BAB hinge mechanism synthesis, motion simulation, collision checking and optimization.

## V32 changes

- Checks the TAB's initial opening direction in vehicle Y–Z coordinates and selects the angle sign that initially raises the TAB.
- Rejects candidate mechanisms without a valid upward initial opening branch.
- Increases the default compact-link objective weight and reports an optional estimated moving-link mass using a user-supplied uniform linear mass.
- Adds anchored mechanism scaling: moving-joint offsets are scaled about the fixed-pivot centroid while fixed mounting pivots remain in place.
- Keeps V31 project data intact by using separate V32 state/settings filenames and migration copies.

The upward-motion requirement applies to the initial part of opening, not the complete deployment trajectory. The scale operation is anchored, so it is not a strict uniform scaling of the complete linkage including the ground link.

## Windows setup

Keep `TAB_Hinge_Viewer_V32.py` and the user's own `TAB_Hinge_Section.csv` in the same local folder.

```powershell
py -3.13 -m pip install -r requirements.txt
py -3.13 TAB_Hinge_Viewer_V32.py
```

Alternatively, double-click `Run_TAB_Hinge_V32.bat`.

## Regression tests

```powershell
py -3.13 -m unittest -v test_TAB_Hinge_V32.py
```

Development verification: 23 regression tests passed in the development environment. Windows-specific validation against the user's installed Python environment remains outstanding.

## Repository contents

- `TAB_Hinge_Viewer_V31.py` — V31 baseline source
- `test_TAB_Hinge_V31.py` — V31 regression tests
- `TAB_Hinge_Viewer_V32.py` — current V32 source
- `test_TAB_Hinge_V32.py` — V32 regression tests
- `requirements.txt` — Python dependencies
- `Run_TAB_Hinge_V32.bat` — Windows launcher

Vehicle geometry CSVs and local project-state/settings files are intentionally not included in this public source release. Keep those in the local project folder and back them up separately.
