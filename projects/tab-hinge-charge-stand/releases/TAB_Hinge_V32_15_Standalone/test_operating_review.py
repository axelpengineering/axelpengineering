import unittest
import TAB_Hinge_Viewer_V32_15_Standalone as v

def sample(a,contact=(),margin=0):
    return dict(angle=a,tab=a,contact=list(contact),hits=['TAB vs BAB'] if margin<0 else [],margins={'TAB vs BAB':margin},q=50,access=0,gap=30,elevation=0,seam=10,hull=[[0,0],[1,0],[0,1]])

class OperatingReviewTests(unittest.TestCase):
    def metrics(self,samples):
        return dict(review_samples=samples,settings={'v19':{'initial_lift_deg':5},'hi':90,'lo':0},v19_metrics={'length':500},review_force_rows=[dict(angle=0,force=20),dict(angle=10,force=30),dict(angle=50,force=200)])
    def test_clearance_is_soft(self):
        r=self.metrics([sample(0),sample(1,margin=-8),sample(10),sample(90)])
        a=v.review_operating_metrics(r,None)
        self.assertEqual(a['opening'],90)
        self.assertEqual(a['clearance'],-8)
        self.assertEqual(v.review_assessment(r),'RATED')
    def test_late_contact_caps_opening(self):
        r=self.metrics([sample(0),sample(10),sample(50,['TAB vs BAB'],-25),sample(90)])
        a=v.review_operating_metrics(r,None)
        self.assertEqual(a['opening'],10)
        self.assertEqual(a['force'],30)
        self.assertEqual(a['stop']['angle'],50)
        self.assertEqual(v.review_assessment(r),'CONTACT-LIMITED')
        self.assertEqual(v.review_operating_metrics(r,None,['pair:TAB vs BAB'])['opening'],90)
        self.assertEqual(a['opening'],10)
    def test_early_contact_and_lip(self):
        r=self.metrics([sample(0),sample(2,['TAB vs BAB'],-25)])
        self.assertEqual(v.review_assessment(r),'INITIAL CONTACT')
        r['review_lift_path']={'first_angle':1}
        self.assertEqual(v.review_assessment(r),'INITIAL LIFT ISSUE')
    def test_intended_branch(self):
        self.assertEqual(v.review_intended_end({'lo':-80,'hi':90,'v19':{'direction':-1}}),-80)
    def test_shorter_opening_scores_lower(self):
        self.assertLess(v.review_points(75,90,'min'),v.review_points(90,90,'min'))
        self.assertEqual(v.review_points(90,90,'min'),1)

if __name__=='__main__':unittest.main()
