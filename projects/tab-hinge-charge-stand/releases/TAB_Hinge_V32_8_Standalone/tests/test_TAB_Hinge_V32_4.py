import unittest, tempfile, zipfile, json, copy, threading, subprocess, shutil
from pathlib import Path
from unittest.mock import patch
import numpy as np
import TAB_Hinge_Viewer_V32_4 as app
from shapely.geometry import box

class SharingTests(unittest.TestCase):
    def setUp(self):
        self.tmp=tempfile.TemporaryDirectory();self.root=Path(self.tmp.name);self.src=self.root/'src';self.src.mkdir()
        csv=b'CurveID,X,Y\n1,0,0\n1,10,0\n1,10,10\n1,0,0\n';(self.src/app.CSV).write_bytes(csv)
        self.hash=app.digest(csv);self.state={'scale':app.core.SCALE,'geometry_hash':self.hash,'assignments':{'1':'TAB'},'deleted':[]}
        (self.src/app.PROJECT_FILES[1]).write_bytes(app.json_bytes(self.state));self.out=self.root/'project.zip'
    def tearDown(self):self.tmp.cleanup()
    def test_round_trip_and_report(self):
        report={'bug_report.json':app.json_bytes({'description':'Example'}),'bug_screenshot.png':b'example'}
        app.export_project(self.src,self.out,report);dest=app.import_project(self.out,self.root/'new')
        self.assertEqual((dest/app.CSV).read_bytes(),(self.src/app.CSV).read_bytes());self.assertEqual((dest/'bug_report.json').read_bytes(),report['bug_report.json'])
    def test_no_overwrite(self):
        app.export_project(self.src,self.out)
        with self.assertRaises(ValueError):app.import_project(self.out,self.src)
    def test_wrong_hash(self):
        self.state['geometry_hash']='wrong';(self.src/app.PROJECT_FILES[1]).write_bytes(app.json_bytes(self.state))
        with self.assertRaises(ValueError):app.export_project(self.src,self.out)
    def test_nonfinite_csv(self):
        (self.src/app.CSV).write_text('CurveID,X,Y\n1,NaN,0\n')
        with self.assertRaises(ValueError):app.export_project(self.src,self.out)
    def test_zip_traversal(self):
        app.export_project(self.src,self.out)
        with zipfile.ZipFile(self.out,'a') as z:z.writestr('../bad','x')
        with self.assertRaises(ValueError):app.read_project(self.out)
    def test_duplicate_zip(self):
        app.export_project(self.src,self.out)
        with zipfile.ZipFile(self.out,'a') as z:z.writestr(app.CSV,'duplicate')
        with self.assertRaises(ValueError):app.read_project(self.out)
    def test_checksum(self):
        app.export_project(self.src,self.out);files=app.read_project(self.out)
        with zipfile.ZipFile(self.out) as z:manifest=z.read('manifest.json')
        with zipfile.ZipFile(self.out,'w') as z:
            z.writestr('manifest.json',manifest)
            for n,b in files.items():z.writestr(n,b+b' ' if n==app.CSV else b)
        with self.assertRaises(ValueError):app.read_project(self.out)
    def test_invalid_json(self):
        (self.src/app.PROJECT_FILES[1]).write_text('{invalid')
        with self.assertRaises(ValueError):app.export_project(self.src,self.out)
    def test_oversize(self):
        app.export_project(self.src,self.out)
        with patch.object(app,'MAX_FILE',10),self.assertRaises(ValueError):app.read_project(self.out)
    def test_bad_schema(self):
        with zipfile.ZipFile(self.out,'w') as z:z.writestr('manifest.json','{"schema":999}')
        with self.assertRaises(ValueError):app.read_project(self.out)

class LibraryTests(unittest.TestCase):
    def setUp(self):
        mode,p=app.core.EXAMPLES['Crank-rocker'];self.d=dict(name='Alex',mode=mode,points={k:list(v) for k,v in p.items()},metrics={'best':{'safe':1,'clear':None,'quality':50,'direction':'positive','first':None,'stopped':False},'settings':{'target':1,'threshold':0,'unassigned':False,'seam':True},'hits':0},signature='original',geometry_snapshot={'geometry_hash':'abc','scale':app.core.SCALE})
        self.rec=app.shared_record(self.d,'abc')
    def test_duplicate(self):
        r,n,errors=app.merge_shared([], [self.rec,self.rec],'abc');self.assertEqual(n,1);self.assertEqual(len(r),1);self.assertFalse(errors)
    def test_name_collision(self):
        other=copy.deepcopy(self.d);other['points']['B'][0]+=1
        r,n,e=app.merge_shared([other],[self.rec],'abc');self.assertEqual(n,1);self.assertEqual(r[1]['name'],'Alex (shared 2)')
    def test_other_geometry(self):self.assertEqual(app.merge_shared([],[self.rec],'wrong')[1],0)
    def test_tampering(self):
        self.rec['candidate']['points']['A'][0]+=1;self.assertEqual(app.merge_shared([],[self.rec],'abc')[1],0)
    def test_no_mutation(self):
        old=copy.deepcopy(self.d);app.merge_shared([self.d],[self.rec],'abc');self.assertEqual(self.d,old)
    def test_reject_corrupt_record(self):self.assertEqual(len(app.merge_shared([],[None,{},self.rec],'abc')[2]),2)
    def test_missing_motion_settings_rejected(self):
        bad=copy.deepcopy(self.d);del bad['metrics']['settings']['target']
        with self.assertRaises(ValueError):app.validate_candidate(bad)
    @unittest.skipUnless(shutil.which('git'),'git executable required')
    def test_two_clones_sync_and_duplicate_publish(self):
        with tempfile.TemporaryDirectory() as tmp:
            root=Path(tmp);remote=root/'remote.git';a=root/'a';b=root/'b'
            subprocess.run(['git','init','--bare','--initial-branch=main',str(remote)],check=True,capture_output=True)
            subprocess.run(['git','clone',str(remote),str(a)],check=True,capture_output=True)
            app.git(a,'config','user.name','Fixture');app.git(a,'config','user.email','fixture@example.invalid')
            (a/'README.md').write_text('Fixture');app.git(a,'add','README.md');app.git(a,'commit','-m','Initial');app.git(a,'push','-u','origin','main')
            subprocess.run(['git','clone',str(remote),str(b)],check=True,capture_output=True)
            # Only bypass the GitHub-host allowlist; all actual Git operations execute.
            with patch.object(app,'check_repo',return_value=str(remote)):
                self.assertIn('Published',app.publish_library(a,self.rec));self.assertIn('Already present',app.publish_library(a,self.rec));records,errors=app.pull_library(b)
            self.assertEqual(len(records),1);self.assertEqual(records[0],self.rec);self.assertFalse(errors)
    def test_portfolio_blocked(self):
        with tempfile.TemporaryDirectory() as tmp:
            root=Path(tmp).resolve()
            with patch.object(app,'git',side_effect=[str(root),'https://github.com/axelpengineering/axelpengineering.git']),self.assertRaises(ValueError):app.check_repo(root)
    def test_fake_github_host_blocked(self):
        with tempfile.TemporaryDirectory() as tmp:
            root=Path(tmp).resolve()
            with patch.object(app,'git',side_effect=[str(root),'https://notgithub.com/user/designs.git']),self.assertRaises(ValueError):app.check_repo(root)
    def test_validator_rejects(self):
        def bad(d):raise ValueError('mounting violation')
        self.assertEqual(app.merge_shared([],[self.rec],'abc',bad)[1],0)

class GeometryTests(unittest.TestCase):
    def test_inverted_zoom(self):self.assertEqual(app.zoom_limits((10,-10),2),(20,-20))
    def test_center_zoom(self):self.assertEqual(app.zoom_limits((0,10),2,0),(0,20))
    def test_rectangle_calibration(self):
        cfg=dict(signs=[-1,1],offset=[20,30]);p=app.shape_points('Rectangle',[10,15],4,8,cfg)
        pts=app.core.vehicle(p,cfg);np.testing.assert_allclose(pts.mean(axis=0),[10,15]);np.testing.assert_allclose(np.ptp(pts,axis=0),[4,8])
    def test_ellipse_valid(self):
        p=app.shape_points('Ellipse',[0,0],10,20,dict(signs=[1,1],offset=[0,0]));self.assertTrue(app.core.Polygon(p).is_valid)
    def test_filled_shape_is_checked(self):
        mode,p=app.core.EXAMPLES['Crank-rocker'];m=app.core.Mechanism(mode,p)
        tab=box(9,9,11,11);geo={'TAB':tab,'BAB':box(30,30,35,35)}
        cfg=dict(app.core.DEFAULT19,signs=[1,1],offset=[0,0],regions=[dict(name='Obstacle',plane='ALL',role='All moving',when='Motion',exclude=True,points=app.shape_points('Rectangle',[10,10],1,1,dict(signs=[1,1],offset=[0,0])))])
        s=dict(v19=cfg,planes=app.core.default_planes(mode),unassigned=False,seam=True,threshold=0,mode19=mode)
        _,hits,_,_=app.core.Engine19(geo).collision_measure(m.solve(0),0,s,m)
        self.assertIn('TAB vs Region Obstacle',hits)
    def test_bad_shapes(self):
        for width in (-1,0,float('nan')):
            with self.assertRaises(ValueError):app.shape_points('Rectangle',[0,0],width,10,app.core.DEFAULT19)
    def test_nonfinite_zoom(self):
        with self.assertRaises(ValueError):app.zoom_limits((0,10),float('inf'))

class OptimizerTests(unittest.TestCase):
    def setUp(self):
        mode,p=app.core.EXAMPLES['Crank-rocker'];self.m=app.core.Mechanism(mode,p);self.s={'step':1,'lo':0,'hi':1,'v19':dict(app.core.DEFAULT19)}
    def test_lock_respected(self):
        visited=[]
        def evaluate(engine,m,s):visited.append(m.serial());return {'score19':1}
        with patch.object(app.core.Engine19,'evaluate',evaluate),patch.object(app.core,'full_range_feasible',return_value=True):
            best,r,failed,n=app.compact_search(self.m,self.s,{},8,1,locks={'A':[True,True]})
        self.assertGreater(n,1);self.assertTrue(all(p['A']==self.m.serial()['A'] for p in visited))
    def test_full_scan_required(self):
        def evaluate(engine,m,s):self.assertLessEqual(s['step'],.5);return {'score19':1}
        with patch.object(app.core.Engine19,'evaluate',evaluate),patch.object(app.core,'full_range_feasible',return_value=False):
            b,r,failed,n=app.compact_search(self.m,self.s,{},5,1)
        self.assertIsNone(b);self.assertGreater(n,0)
    def test_cancel(self):
        event=threading.Event();event.set()
        with patch.object(app.core.Engine19,'evaluate',return_value={'score19':1}),patch.object(app.core,'full_range_feasible',return_value=True):
            b,r,failed,n=app.compact_search(self.m,self.s,{},5,1,cancel=event)
        self.assertEqual(n,1)
    def test_invalid_budget(self):
        with self.assertRaises(ValueError):app.compact_search(self.m,self.s,{},0,1)

if __name__=='__main__':unittest.main(verbosity=2)
