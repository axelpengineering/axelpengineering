import unittest
import TAB_Hinge_Viewer_V32_15_Standalone as v

class GifExportTests(unittest.TestCase):
    def test_adjusted_and_full(self):
        r={'adjusted_opening':85,'opening':0,'all_metrics':{'settings':{'lo':0,'hi':90,'v19':{'direction':1}},'kinematic_limit':{'branches':{'CCW':{'reach':124},'CW':{'reach':60}}}}}
        self.assertEqual(v.review_gif_ranges(r),[('first_collision',0),('full_kinematic',124)])
    def test_negative_branch(self):
        r={'adjusted_opening':0,'opening':0,'all_metrics':{'settings':{'lo':-90,'hi':90,'v19':{'direction':-1}},'kinematic_limit':{'branches':{'CCW':{'reach':140},'CW':{'reach':115}}}}}
        self.assertEqual(v.review_gif_ranges(r),[('first_collision',0),('full_kinematic',115)])
        self.assertEqual(v.review_gif_angles(0,r['all_metrics']),[0.])
    def test_diagnostic_samples(self):
        metrics={'settings':{'v19':{'closed_grace_deg':5,'initial_lift_deg':3}},'review_samples':[{'angle':0,'contact':[],'hits':[]},{'angle':.3,'contact':['TAB vs BAB'],'hits':['TAB vs BAB']},{'angle':1.1,'contact':[],'hits':[]}]}
        angles=v.review_gif_angles(110,metrics,True)
        self.assertEqual(angles[0],0)
        self.assertEqual(angles[-1],110)
        for a in (.1,.3,.5,1.1,3.,5.):self.assertIn(a,angles)
        self.assertEqual(angles,sorted(set(angles)))
    def test_marker_classification(self):
        from shapely.geometry import LineString
        class Core:
            @staticmethod
            def contact_locations(x,y):return [(0.,0.)],True
        class Engine:
            def collision_measure(self,*args):
                a=LineString([(0,0),(1,0)])
                b=LineString([(0,0),(0,1)])
                c=LineString([(0,2),(1,2)])
                return None,['contact','clearance','ignored'],{'contact':0,'clearance':2,'ignored':0},{'contact':(a,b),'clearance':(a,c),'ignored':(a,b)}
        groups,counts=v.review_gif_marker_data(Core,Engine(),None,None,0,{}, {'pair:ignored'})
        self.assertEqual(counts,{'contact':1,'clearance':1,'ignored':1})
        self.assertEqual(len(groups['clearance']),2)
        self.assertEqual(groups['ignored'],[(0.,0.)])

if __name__=='__main__':unittest.main()
