TAB Hinge V32.2 — candidate loading fix

Extract into the existing TAB Hinge project folder, retaining the CSV and all JSON files. Back up that folder first. Run TAB_Hinge_Viewer_V32_2.py or the included Windows launcher. This patch shares V32 state files; no migration or manual JSON edits are needed.

Fix: candidate preflight now receives complete requirements, coordinate settings, link planes, placement boundaries and the saved classified geometry. Loading preserves verified closed contact allowances even for migrated candidate signatures, and saves after motion range synchronization. Old metrics require a fresh scan.

31 regression tests passed in the development environment. All five actual saved candidates were loaded through the GUI using a temporary copy of the diagnostic export; Alex 4 Bar was successfully saved and reopened. Windows-specific execution remains unverified for V32.2. Saved data and vehicle CSV are not distributed in the patch or published to GitHub.

Run tests in the project folder: py -3.13 -m unittest -v test_TAB_Hinge_V32_2
