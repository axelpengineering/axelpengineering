import unittest
from pathlib import Path
from tempfile import TemporaryDirectory
import TAB_Hinge_Viewer_V32_15_Standalone as v

class HandoffTests(unittest.TestCase):
    def test_raw_not_adjusted(self):
        r={'opening':12,'adjusted_opening':85,'all_metrics':{'settings':{'lo':0,'hi':90,'v19':{'direction':1}},'kinematic_limit':{'branches':{'CCW':{'reach':124},'CW':{'reach':60}}}}}
        self.assertEqual(v.review_gif_ranges(r),[('first_collision',12),('full_kinematic',124)])
    def test_first_contact_on_full_branch(self):
        import numpy as np
        from shapely.geometry import LineString
        class Mechanism:
            def __init__(self,*args):pass
            def solve_tab(self,a):return (0,a)
        class App:
            @staticmethod
            def collision_geometry(source):return {}
        class Engine:
            def __init__(self,*args):pass
            def collision_measure(self,pose,a,s,m):
                x=LineString([(0,0),(1,0)]);y=LineString([(0,0),(0,1)]) if abs(a)>=62.2 else LineString([(0,1),(1,1)])
                return None,['pair'],{'pair':x.distance(y)},{'pair':(x,y)}
        class Core:
            SCALE=1
        Core.Mechanism=Mechanism;Core.App=App;Core.Engine19=Engine
        snap={'geometry_hash':'g','scale':1,'assignments':{'a':'TAB'},'deleted':[]}
        r=v.handoff_first_contact(Core,{'mode':'4-bar','points':{}},snap,{'a':np.array([[0,0],[1,0]])},'g',{'settings':{'hi':30,'lo':0,'v19':{'direction':1}}},100)
        self.assertLess(r['opening'],62.2)
        self.assertAlmostEqual(r['opening'],62.2,places=2)
        self.assertAlmostEqual(r['contact'],62.2,places=2)
    def test_report_missing_values_and_html_escape(self):
        rows=[{'rank':1,'name':'<script>alert(1)</script>','opening':70}]
        with TemporaryDirectory() as d:
            p=Path(d)/'report.html';v.handoff_html(p,rows,{},False)
            text=p.read_text(encoding='utf-8')
            self.assertIn('&lt;script&gt;',text)
            self.assertNotIn('<script>',text)
            self.assertNotIn('App/START_HERE.txt',text)
            self.assertIn('—',text)
    def test_csv_preserves_numeric_sign(self):
        with TemporaryDirectory() as d:
            p=Path(d)/'report.csv';v.handoff_csv(p,[('name','Name'),('margin','Margin')],[{'name':'=1+1','margin':-12.5}])
            text=p.read_text(encoding='utf-8-sig')
            self.assertIn("'=1+1,-12.5",text)

if __name__=='__main__':unittest.main()
