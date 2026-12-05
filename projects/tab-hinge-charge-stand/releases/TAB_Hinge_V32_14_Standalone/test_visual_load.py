import unittest
import TAB_Hinge_Viewer_V32_14_Standalone as v

class VisualLoadTests(unittest.TestCase):
    def test_load_validation(self):
        self.assertEqual(v.validated_load_inputs('25','2','-100','400'),dict(mass='25.0',hinges='2',cy='-100.0',cz='400.0'))
        self.assertEqual(v.validated_load_inputs(25,2)['cy'],'')
        for inputs in [(0,2,'',''),(25,1.5,'',''),(25,2,'3',''),(25,2,'nan','0'),(25,0,'','')]:
            with self.assertRaises(ValueError):v.validated_load_inputs(*inputs)
    def test_pair_scope(self):
        self.assertTrue(v.review_pair_ignored('TAB vs BAB',{'pair:TAB vs BAB':'review'},{}))
        self.assertTrue(v.review_pair_ignored('TAB vs BAB',{}, {'pair:TAB vs BAB':'review'}))
        self.assertFalse(v.review_pair_ignored('TAB vs BAB',{}, {'pair:CD vs TAB':'review'}))
    def test_markers(self):
        rows=[dict(pair='A vs B',kind='Contact / overlap',points=[[1,2]]),dict(pair='C vs D',kind='Low clearance',points=[[3,4]]),dict(pair='E vs F',kind='Contact / overlap',points=[[5,6]])]
        self.assertEqual(v.review_marker_groups(rows,{'A vs B'}),{'contact':[[5,6]],'clearance':[[3,4]],'ignored':[[1,2]]})
        self.assertEqual(rows[0]['kind'],'Contact / overlap')
    def test_mixed_scan(self):
        marks=[(1,[1,2],['a']),(2,[3,4],['a','b']),(3,[5,6],['b'])]
        self.assertEqual(v.review_scan_marker_groups(marks,{'a'}),([[3,4],[5,6]],[[1,2]]))

if __name__=='__main__':unittest.main()
