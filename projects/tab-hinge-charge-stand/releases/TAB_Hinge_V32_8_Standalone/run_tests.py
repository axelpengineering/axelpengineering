"""Run historical regression suites against the exact embedded sources."""
from pathlib import Path
import subprocess
import sys

ROOT = Path(__file__).resolve().parent
for stage in range(3, 9):
    command = ('import sys, unittest; '
               'import TAB_Hinge_Viewer_V32_8_Standalone as bundle; '
               f'bundle.load_release({stage}); '
               "sys.path.insert(0, 'tests'); "
               f'unittest.main(module="test_TAB_Hinge_V32_{stage}", argv=["tests", "-v"])')
    subprocess.run([sys.executable, '-c', command], cwd=ROOT, check=True)
subprocess.run([sys.executable, '-m', 'unittest', '-v', 'test_standalone'], cwd=ROOT, check=True)
