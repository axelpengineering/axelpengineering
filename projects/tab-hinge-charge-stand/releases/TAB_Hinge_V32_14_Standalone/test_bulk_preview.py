import unittest
import TAB_Hinge_Viewer_V32_14_Standalone as v

class BulkExceptionTests(unittest.TestCase):
    def test_all_eligible(self):
        fs=[{'key':'pair:TAB vs BAB'},{'key':'opening'},{'key':'scan:error'},{'key':'opening'}]
        keys=v.review_exception_keys(fs)
        self.assertEqual(keys,['pair:TAB vs BAB','opening'])
        local={};global_store={'pair:other':'existing'}
        self.assertEqual(v.review_change_exceptions(local,keys,'reviewed'),2)
        self.assertEqual(local,{'pair:TAB vs BAB':'reviewed','opening':'reviewed'})
        self.assertEqual(global_store,{'pair:other':'existing'})
        v.review_change_exceptions(local,keys,restore=True)
        self.assertEqual(local,{})
    def test_no_scan_error_waiver(self):
        store={}
        v.review_change_exceptions(store,['scan:error','path'],'review')
        self.assertEqual(store,{'path':'review'})
        with self.assertRaises(ValueError):v.review_change_exceptions(store,['opening'],' ')
    def test_preview_angles(self):
        r={'settings':{'lo':-90,'hi':0},'best':{'safe':87},'opening_path':{'first_angle':-2},'branches':[{'direction':'CW','reach':-88}]}
        self.assertEqual(v.review_preview_angle({'key':'pair:a','angle':-12.5},r),-12.5)
        self.assertEqual(v.review_preview_angle({'key':'path'},r),-2)
        self.assertEqual(v.review_preview_angle({'key':'opening'},r),-87)
        self.assertEqual(v.review_preview_angle({'key':'reach:CW'},r),-88)
        self.assertIsNone(v.review_preview_angle({'key':'constraint:length'},r))

if __name__=='__main__':unittest.main()
