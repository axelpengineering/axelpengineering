import unittest
import TAB_Hinge_Viewer_V32_14_Standalone as v

class Core:
    @staticmethod
    def required_clearance(k,s): return 25.4
    @staticmethod
    def full_range_feasible(r): return False

class ReviewTests(unittest.TestCase):
    def test_points(self):
        self.assertEqual(v.review_points(90,90,'min'),1)
        self.assertEqual(v.review_points(45,90,'min'),.5)
        self.assertEqual(v.review_points(200,100,'max'),.5)
        self.assertIsNone(v.review_points(None,100,'max'))
    def test_coverage(self):
        score,coverage,_=v.review_score({'opening':90},{})
        self.assertEqual(score,100)
        self.assertEqual(coverage,15)
    def test_pair_exception(self):
        r=dict(total=10,hits=1,marks=[(10,[0,0],['TAB vs BAB'])],pair_minima={'TAB vs BAB':12,'Link AB vs BAB':30},clearance_margin=-13.4,settings={'hi':90,'lo':0,'step':.5},best={'safe':9.5},branches=[{'direction':'CCW','reach':90}],v19_metrics={})
        self.assertEqual(v.review_failures(r,Core)[0]['key'],'pair:TAB vs BAB')
        self.assertEqual(v.review_values(r,Core)['opening'],9.5)
        a=v.review_values(r,Core,['pair:TAB vs BAB'])
        self.assertEqual(a['opening'],90)
        self.assertAlmostEqual(a['clearance'],4.6)
        self.assertEqual(r['best']['safe'],9.5)
    def test_excluded(self):
        score,cov,_=v.review_score({'opening':45,'force':100},{},['opening'])
        self.assertEqual(score,100)
        self.assertAlmostEqual(cov,100*10/85)
    def test_error(self):
        self.assertEqual(v.review_failures({'batch_error':'bad geometry'},Core)[0]['key'],'scan:error')

if __name__=='__main__':unittest.main()
