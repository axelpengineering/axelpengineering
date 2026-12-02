TAB Hinge V32.3 — proportional mechanism scaling

Extract into your existing project folder. Back up the folder first. Keep all CSV and JSON files; this release continues to use the V32 state files. Run TAB_Hinge_Viewer_V32_3.py or Run_TAB_Hinge_V32_3.bat.

Mechanism > Scale mechanism: enter a positive factor (0.90 = 10% shorter links). All joints, including ground pivots, scale uniformly. Yes selects the least-squares TAB path centre, adjusted along the line toward the ground centroid if mounting/initial-upward constraints require it. No uses the ground centroid. The confirmation shows link length, pivot displacement, and sampled TAB path error. The full-size TAB and fixed vehicle geometry are not scaled. Recheck collisions, clearance and access after applying; scaling does not certify feasibility.

35 regression tests passed; actual Alex 4 Bar loaded, scaled to 90%, saved and reopened in a temporary GUI replay. Windows testing and full collision validation remain outstanding. The tests use synthetic CSV fixtures, so they can run without private vehicle geometry.

Run tests: py -3.13 -m unittest -v test_TAB_Hinge_V32_3
