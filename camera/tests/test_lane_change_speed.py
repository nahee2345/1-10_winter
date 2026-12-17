import math,sys,unittest
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'scripts'))
import numpy as np
from lane_change_speed import fast_geometry,fast_request,stopping_horizon,FAST_LIMIT

class LaneChangeSpeedTests(unittest.TestCase):
    def setUp(self):
        x=np.linspace(.25,2.80,260)
        self.wide=[dict(points_xy_m=np.column_stack((x-.1285,0*x)).tolist())]
        self.yellow=np.vstack([np.column_stack((x,np.full_like(x,y))) for y in (-.45,.45)])
    def geometry(self,wide=None,yellow=None,k=0.,speed=FAST_LIMIT,age=.05,delta=.02):
        return fast_geometry(self.wide if wide is None else wide,(0.,0.),self.yellow if yellow is None else yellow,k,speed,age,delta,.1285,.38)
    def test_fast_limit_requires_long_current_support(self):
        h=self.geometry()
        self.assertAlmostEqual(h,stopping_horizon(FAST_LIMIT,.05,.02))
        self.assertGreater(h,1.35)
        self.assertIsNone(self.geometry(yellow=self.yellow[self.yellow[:,0]<1.55]))
        self.assertIsNone(self.geometry(yellow=self.yellow[self.yellow[:,1]>0]))
        self.assertIsNone(self.geometry(yellow=self.yellow[(self.yellow[:,0]<.9)|(self.yellow[:,0]>1.5)]))
        self.assertIsNone(self.geometry(wide=self.wide+self.wide))
        self.assertIsNone(self.geometry(wide=[dict(points_xy_m=self.wide[0]['points_xy_m'][:100])]))
    def test_invalid_scan_and_curvature_deny_speedup(self):
        for kwargs in (dict(age=.101),dict(delta=.101),dict(delta=-.051),dict(k=.351),dict(k=math.nan),dict(speed=3.0)):
            self.assertIsNone(self.geometry(**kwargs))
    def test_boost_is_bounded_by_ramp_and_camera(self):
        self.assertAlmostEqual(fast_request(1.65,1.65,.05,3.0),1.70)
        self.assertAlmostEqual(fast_request(1.65,1.90,.10,3.0),FAST_LIMIT)
        self.assertEqual(fast_request(1.65,1.65,.05,1.60),1.65)
        self.assertEqual(fast_request(1.65,1.65,.20,3.0),1.65)
        self.assertEqual(fast_request(0.,1.65,.05,3.0),0.)

if __name__=='__main__':unittest.main()
