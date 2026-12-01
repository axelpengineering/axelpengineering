# TAB Hinge Viewer V32.1

V32.1 is a compatibility patch for the V32 application. It addresses candidate-load failures caused by incomplete or legacy requirement dictionaries, including `KeyError: 'signs'`.

## Fix

- Completes partial candidate and snapshot settings from defaults/current project settings.
- If a candidate omits or contains malformed coordinate signs, the active project's vehicle-axis orientation is retained.
- Valid saved candidate settings continue to take precedence.
- Preserves the V32 solver, collision checks, optimization objectives, anchored scaling, and initial-upward-opening logic.

## Install

Copy these files into the same local folder as your existing `TAB_Hinge_Section.csv` and V32 project data:

- `TAB_Hinge_Viewer_V32_1.py`
- `test_TAB_Hinge_V32_1.py`
- `Run_TAB_Hinge_V32_1.bat`

Do not replace your CSV, settings, candidate library, or presets. V32.1 deliberately continues to use the existing V32 project-data files; it does not create a second candidate library.

Run with:

```powershell
py -3.13 TAB_Hinge_Viewer_V32_1.py
```

Run regression tests with:

```powershell
py -3.13 -m unittest -v test_TAB_Hinge_V32_1.py
```

## Verification

28 regression tests passed in the development environment, including five new tests covering missing/malformed signs and preservation of the active coordinate orientation. The exact `Alex 4 Bar` candidate record was not present in the supplied diagnostic ZIP, so that individual record could not be replayed directly.
