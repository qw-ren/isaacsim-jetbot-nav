import unittest,math
import numpy as np
from speed_preview import preview
class PreviewTests(unittest.TestCase):
 def call(self,r,v=.8,w=0):return preview(r,-math.pi,2*math.pi/1440,.15,20,v,w)
 def test_clear_unchanged(self):
  out,meta=self.call(np.full(1440,5.));self.assertEqual(out,(.8,0.));self.assertFalse(meta['reduced'])
 def test_obstacle_reduces_speed_preserves_turn(self):
  r=np.full(1440,np.nan);r[710:731]=1.2
  out,meta=self.call(r,w=.1);self.assertLess(out[0],.8);self.assertEqual(out[1],.1);self.assertGreaterEqual(meta['output_clearance'],.5)
 def test_unknown_not_filled(self):
  with self.assertRaises(ValueError):self.call(np.full(1440,np.nan))
 def test_current_margin_unavailable_stops(self):
  out,meta=self.call(np.full(1440,.45));self.assertEqual(out,(0.,0.));self.assertTrue(meta['margin_unavailable'])
 def test_negative_speed_never_increases_magnitude(self):
  out,_=self.call(np.full(1440,.9),v=-.8);self.assertGreaterEqual(out[0],-.8);self.assertLessEqual(out[0],0)
 def test_random_output_satisfies_retained_gate(self):
  rng=np.random.default_rng(4)
  for _ in range(100):
   r=rng.uniform(.51,5,1440);v=float(rng.uniform(0,.8));w=float(rng.uniform(-.6,.6));out,m=self.call(r,v,w)
   self.assertLessEqual(out[0],v);self.assertGreaterEqual(m['output_clearance'],.5)
if __name__=='__main__':unittest.main()
