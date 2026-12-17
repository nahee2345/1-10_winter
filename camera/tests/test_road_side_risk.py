import sys,unittest
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'scripts'))
import numpy as np
from road_side_risk import SideRiskMemory,road_membership,corridor_risk,UNKNOWN,IN_ROAD,OUTSIDE

class RoadSideRiskTests(unittest.TestCase):
    def setUp(self):
        x=np.linspace(.30,1.40,100)
        self.yellow=np.vstack([np.column_stack((x,np.full_like(x,y))) for y in (-.225,.675)])
        self.fit=(0.,0.);self.empty=np.empty((0,2))
    def test_outside_membership_only_on_observed_support(self):
        p=np.array([[.6,.45],[.6,.80],[.6,.70],[-.3,.80],[1.6,.80]])
        np.testing.assert_array_equal(road_membership(p,self.yellow,self.fit),[IN_ROAD,OUTSIDE,UNKNOWN,UNKNOWN,UNKNOWN])
        np.testing.assert_array_equal(road_membership(p,self.yellow[:100],self.fit),[UNKNOWN]*5)
        # Close return near a competing corridor remains a veto even when
        # road membership is unknown; a confirmed outside return is not a race target.
        self.assertTrue(corridor_risk(np.array([[-.3,.45]]),self.yellow,self.fit,.45)[0])
        self.assertFalse(corridor_risk(np.array([[.6,.80]]),self.yellow,self.fit,.90)[0])
    def test_recent_side_return_veto_survives_disappearance(self):
        m=SideRiskMemory()
        m.observe(1,0,self.empty,self.yellow,self.fit)
        self.assertTrue(m.blocked(1,0))
        m.observe(2,100_000_000,np.array([[.5,.45]]),self.yellow,self.fit)
        m.observe(3,200_000_000,self.empty,self.yellow,self.fit)
        self.assertTrue(m.blocked(1,200_000_000))
        self.assertFalse(m.blocked(-1,200_000_000))
        for i in range(4,13):m.observe(i,(i-1)*100_000_000,self.empty,self.yellow,self.fit)
        self.assertFalse(m.blocked(1,1_100_000_000))
        self.assertEqual(m.evidence()['rear_clearance_status'],'UNKNOWN_FRONT_SENSOR_ONLY')
    def test_dropout_requires_fresh_distinct_scans(self):
        m=SideRiskMemory();m.invalidate(1_000_000_000)
        for i in range(10):m.observe(1,1_100_000_000+i*5_000_000,self.empty,self.yellow,self.fit)
        self.assertTrue(m.blocked(1,1_200_000_000))
        m.observe(2,1_200_000_000,self.empty,self.yellow,self.fit)
        m.observe(3,1_300_000_000,self.empty,self.yellow,self.fit)
        self.assertTrue(m.blocked(-1,1_300_000_000))
        for i in range(4,11):m.observe(i,1_000_000_000+i*100_000_000,self.empty,self.yellow,self.fit)
        self.assertFalse(m.blocked(1,2_000_000_000))
    def test_active_conflict_unknown_not_clear(self):
        m=SideRiskMemory()
        self.assertTrue(m.current_target_conflict(np.array([[-.2,.04]]),self.yellow,self.fit))
        self.assertFalse(m.current_target_conflict(np.array([[.6,1.0]]),self.yellow,self.fit))
        self.assertEqual(m.active_conflicts,1)

if __name__=='__main__':unittest.main()
