"""Standalone packaging regressions, no vehicle data required."""
import os
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile
import unittest

SOURCE = Path(__file__).with_name('TAB_Hinge_Viewer_V32_8_Standalone.py')


class StandaloneTests(unittest.TestCase):
    def check(self, code, decoys=False):
        with tempfile.TemporaryDirectory() as temp:
            folder = Path(temp)
            shutil.copy2(SOURCE, folder)
            if decoys:
                for stage in range(3, 9):
                    (folder / f'TAB_Hinge_Viewer_V32_{stage}.py').write_text('raise RuntimeError("external viewer was imported")\n')
            env = os.environ.copy()
            env.pop('PYTHONPATH', None)
            env['MPLBACKEND'] = 'Agg'
            subprocess.run([sys.executable, '-c', code], cwd=folder, env=env, check=True, timeout=60)

    def test_single_source_without_older_files(self):
        self.check('import TAB_Hinge_Viewer_V32_8_Standalone as b; a=b.load_release(); assert a.VERSION=="V32.8"; assert a.core.Mechanism; assert b.standalone_viewer(a)')

    def test_ignores_older_viewer_files(self):
        self.check('import TAB_Hinge_Viewer_V32_8_Standalone as b; a=b.load_release(); assert a.VERSION=="V32.8"', decoys=True)

    def test_sibling_stage_not_loaded(self):
        self.check('import sys; import TAB_Hinge_Viewer_V32_8_Standalone as b; a=b.load_release(); assert "TAB_Hinge_Viewer_V32_7" not in sys.modules; assert b.load_release() is a')

    def test_change_point(self):
        self.check('import TAB_Hinge_Viewer_V32_8_Standalone as b; a=b.load_release(); mode,p=a.core.EXAMPLES["Double crank"]; m=a.core.Mechanism(mode,p); assert a.kinematic_limit(m,{"hi":95})["reach"]==180')


if __name__ == '__main__':
    unittest.main()
