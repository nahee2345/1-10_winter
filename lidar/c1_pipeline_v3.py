"""Front C1 V3 integration API; no camera/ROS driver or actuator.
All world coordinates are in a common sensor-estimated odometry frame.
Rear lidar deferred. Never authorize a maneuver from front-only visibility.
"""
from math import hypot,isfinite,pi,inf
from c1_pipeline_v2 import FrontC1
from c1_tracking import decode,finite_pose,DEFAULT_MASK,MAX_SCAN_AGE
from c1_perception import valid_geometry
from c1_core import MIN_RANGE,MAX_RANGE
from c1_multi_tracker import MultiTracker
from c1_curve_risk import curve_conflict,path_visibility,merge_windows
from c1_maneuver import ManeuverAdvisor
from c1_prediction_v2 import Box

class FrontC1V3(FrontC1):
    def __init__(self,mask=DEFAULT_MASK):
        super().__init__(mask)
        self.tracker=MultiTracker()
        self.scan=None;self.scan_health='STALE';self.scan_period=None
        self.advisor=ManeuverAdvisor()
    def ingest(self,scan,start,end,acquisition_s):
        if not valid_geometry(scan):raise ValueError('invalid scan geometry')
        if not finite_pose(start) or not finite_pose(end):raise ValueError('invalid odometry')
        if self.last is not None and scan.stamp<=self.last:raise ValueError('non-monotonic scan')
        period=None if self.last is None else scan.stamp-self.last
        f=decode(scan,start,end,acquisition_s=acquisition_s,mask=self.mask)
        bad=sum(1 for x in scan.ranges if x!=inf and (not isfinite(x) or not MIN_RANGE<=x<=MAX_RANGE))
        coverage=(len(scan.ranges)-1)*abs(scan.angle_increment)
        self.scan_period=period
        self.scan_health=('DEGRADED' if bad/len(scan.ranges)>.10 or coverage<2*pi-.10
                          or (period is not None and period>.15) or not f.clusters else 'RECEIVING')
        self.tracks=self.tracker.update(f)
        self.frame=f;self.last=scan.stamp;self.pose=end;self.scan=scan
        return f
    def report(self,now,ego_pose,ego_velocity,*,zone=None,paths=None,
               merge_areas=(),phase='FOLLOW',original_lane_reached=False,
               passed_confirmed=False,advise=True):
        if (not isfinite(now) or not finite_pose(ego_pose) or
                not all(map(isfinite,ego_velocity))):raise ValueError('invalid evaluation state')
        if self.tracker.overloaded and self.last is not None and 0<=now-self.last<=MAX_SCAN_AGE:
            # Do not run an unbounded prediction workload or advertise clearance.
            r=dict(health='DEGRADED',reason='ASSOCIATION_OVERLOAD',boundary_valid=False,
                   raw_cluster_count=len(self.frame.clusters),tracked_count=len(self.tracks),
                   objects=[],path_risks={},overtake_allowed=False,visibility_verified=False)
        else:
            r=super().report(now,ego_pose,ego_velocity,zone=zone,paths=paths)
        if r['health']!='STALE' and not self.tracker.overloaded:
            if self.tracker.overloaded:r['health']='DEGRADED'
            r['association_ambiguous_ids']=sorted(self.tracker.ambiguous_ids)
            r['turn_rates_rad_s']=dict(self.tracker.turn_rates)
            speed=hypot(*ego_velocity)
            for name,knots in (paths or {}).items():
                p=r['path_risks'][name]
                p.update(curve_conflict(self.tracks,knots,now,self.tracker.turn_rates,speed))
                p['visibility']=path_visibility(self.scan,knots,self.pose,self.mask)
                p['merge_windows']=[merge_windows(self.tracks,knots,area,now,
                                      self.tracker.turn_rates,speed) for area in merge_areas]
                p['merge_conflict']=any(m['conflict'] for m in p['merge_windows'])
                p['visibility_verified']=False
                if p['curve_ttc_s'] is not None or p['merge_conflict']:
                    p['state']='NOMINAL_CONFLICT' if p['nominal_ttc_s'] is not None else 'POSSIBLE_CONFLICT'
            follow=r['path_risks'].get('follow',{})
            r['possible_hazard']=bool(follow.get('possible_ttc_s') is not None or
                                      follow.get('curve_ttc_s') is not None or
                                      follow.get('merge_conflict',False))
        r['scan_stamp']=self.last
        r['scan_period_s']=self.scan_period
        if r['health']=='RECEIVING' and self.scan_health!='RECEIVING':r['health']=self.scan_health
        if advise:
            r['maneuver']=self.advisor.update(now,r,speed=hypot(*ego_velocity),
                      phase=phase,original_lane_reached=original_lane_reached,
                      passed_confirmed=passed_confirmed)
        r['rear_lidar_enabled']=False
        return r

def self_test():
    from math import inf,pi
    from c1_core import Scan
    from c1_tracking import Pose,Knot
    from c1_track_zone import Zone
    p=Pose(0.,0.,0.)
    f=FrontC1V3(mask=())
    rays=[inf]*500;rays[250]=1.8
    f.ingest(Scan(rays,-pi,2*pi/500,0.),p,p,0.)
    f.ingest(Scan(rays,-pi,2*pi/500,.1),p,p,0.)
    z=Zone(.1,((-1.,.7),(5.,.7)),((-1.,-.7),(5.,-.7)),'odom')
    follow=[Knot(0.,p),Knot(2.,Pose(4.,0.,0.))]
    r=f.report(.1,p,(2.,0.),zone=z,paths={'follow':follow},
               merge_areas=(Box(2.,0.,0.,.25,.25),))
    assert r['avoidance_needed'] and r['possible_hazard']
    assert r['path_risks']['follow']['merge_conflict']
    assert r['path_risks']['follow']['visibility']['unknown_fraction']>0
    assert not r['overtake_allowed'] and not r['rear_lidar_enabled']
    assert r['maneuver']['state']=='FOLLOW_BLOCKED'
    r=f.report(.31,p,(2.,0.))
    assert r['health']=='STALE' and r['maneuver']['stop_requested']
    print('V3 front-only integrated checks passed')
if __name__=='__main__':self_test()
