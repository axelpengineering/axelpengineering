TAB Hinge V32.8 — standalone release

Run TAB_Hinge_Viewer_V32_8_Standalone.py (or the Windows launcher). This is the entire application in one Python file: no previous TAB Hinge Python files are needed. It embeds the tested V32.3–V32.8 code, with separate module namespaces to preserve behavior. V32.7 is included for historical regression tests only; V32.8 uses the V32.6 branch at runtime.

Install Python 3.13 with Tkinter and run:
  py -3.13 -m pip install -r requirements.txt
  py -3.13 TAB_Hinge_Viewer_V32_8_Standalone.py

If the geometry CSV is not next to the script, choose your existing project folder. Keep the original TAB_Hinge_Section.csv and V32 JSON saves together. The release does not include private geometry, settings or candidate records. Back up project data before upgrading. You can also specify --project PATH.

Run regression tests with python run_tests.py. The tests run each historical stage in a separate process, plus standalone isolation tests. No real vehicle data is required for automated tests. Linux validation only; Windows-specific testing remains outstanding. This is a packaging update, not a new optimizer or kinematic model.

Git is optional for shared-library synchronization. Python libraries are external dependencies, not bundled executables. For subsequent versions, distribute one independent viewer file, requirements, tests, launcher and README per release folder. Keep project files separate from source releases.
