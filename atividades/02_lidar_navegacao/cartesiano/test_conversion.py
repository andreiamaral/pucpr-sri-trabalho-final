"""Synthetic mathematics/edge-case checks, separate from captured simulator results."""
import copy
import math
import unittest
from convert_scan import convert_one


def fixture():
    return {'header':{'frame_id':'synthetic_test_frame'}, 'angle_min':0.0,
            'angle_max':1.5*math.pi,'angle_increment':math.pi/2,
            'range_min':0.1,'range_max':10.0,'ranges':[1.0,2.0,3.0,4.0]}


class ConversionTests(unittest.TestCase):
    def test_cardinal_directions(self):
        rows=convert_one(fixture())
        for row,(x,y) in zip(rows,[(1,0),(0,2),(-3,0),(0,-4)]):
            self.assertAlmostEqual(row['x_m'],x,places=12)
            self.assertAlmostEqual(row['y_m'],y,places=12)

    def test_invalid_ranges_preserve_beam_indices(self):
        s=fixture();s['ranges']=['NaN','Infinity','-Infinity',0.09,10.01,2]
        rows=convert_one(s)
        self.assertEqual([r['status'] for r in rows],['nan','positive_infinity','negative_infinity','below_range_min','above_range_max','valid'])
        self.assertEqual(rows[-1]['beam_index'],5)
        self.assertAlmostEqual(rows[-1]['angle_rad'],5*math.pi/2)
        self.assertTrue(all(r['x_m'] is None and r['y_m'] is None for r in rows[:-1]))

    def test_limits_are_inclusive(self):
        s=fixture();s['ranges']=[0.1,10]
        self.assertTrue(all(r['status']=='valid' for r in convert_one(s)))

    def test_use_increment_not_interpolation(self):
        s=fixture();s.update(angle_min=-0.3,angle_increment=0.2,angle_max=2.5,ranges=[2,2,2])
        self.assertAlmostEqual(convert_one(s)[-1]['angle_rad'],0.1)

    def test_input_preserved(self):
        s=fixture();before=copy.deepcopy(s);convert_one(s);self.assertEqual(s,before)

    def test_reject_invalid_metadata(self):
        for key,value in [('angle_increment',0),('angle_min',math.nan),('range_max',0.01)]:
            s=fixture();s[key]=value
            with self.assertRaises(ValueError):convert_one(s)

    def test_reject_unknown_encoding_and_missing_frame(self):
        s=fixture();s['ranges']=['corrupt']
        with self.assertRaises(ValueError):convert_one(s)
        s=fixture();s['header']['frame_id']=''
        with self.assertRaises(ValueError):convert_one(s)


if __name__=='__main__':
    unittest.main(verbosity=2)
