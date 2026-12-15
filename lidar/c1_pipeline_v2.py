"""Front-C1 V2 odometry mode. No ROS or camera imports.

Input odometry must come from sensors (encoder/IMU), not Gazebo truth.
Paths/boundaries optional, observed in same odom frame. If missing, do not
invent a lane or permit passing. Existing c1_stream.py stays scan-only.
"""
from dataclasses import asdict
from math import hypot,isfinite
from c1_core import Scan
from c1_tracking import Pose,Tracker,decode,relative_velocity,DEFAULT_MASK,MAX_SCAN_AGE,angle_wrap,finite_pose
from c1_perception import valid_geometry
from c1_track_zone import polygon,classify,evaluate
from c1_prediction_v2 import envelope_candidates,predict

class FrontC1:
    def __init__(self,mask=DEFAULT_MASK):
        self.mask=tuple(mask)
        self.tracker=Tracker(max_speed=7.,retention=.6)
        self.last=None;self.frame=None;self.tracks=();self.pose=None
    def ingest(self,scan,start,end,acquisition_s):
        if not valid_geometry(scan):raise ValueError('invalid scan geometry')
        if not finite_pose(start) or not finite_pose(end):raise ValueError('invalid odometry')
        if self.last is not None and scan.stamp<=self.last:raise ValueError('non-monotonic scan')
        if self.last is not None and scan.stamp-self.last>.6:
            next_id=self.tracker.next_id
            self.tracker=Tracker(max_speed=7.,retention=.6)
            self.tracker.next_id=next_id
        f=decode(scan,start,end,acquisition_s=acquisition_s,mask=self.mask)
        self.tracks=self.tracker.update(f)
        self.frame=f;self.last=scan.stamp;self.pose=end
        return f
    def report(self,now,ego_pose,ego_velocity,*,zone=None,paths=None):
        if (not isfinite(now) or not finite_pose(ego_pose)
            or not all(map(isfinite,ego_velocity))):raise ValueError('invalid evaluation state')
        if self.last is None or not 0<=now-self.last<=MAX_SCAN_AGE:
            return dict(health='STALE',objects=[],path_risks={},overtake_allowed=False,
                        visibility_verified=False)
        poly=polygon(zone,now,'odom')
        objects=[]
        for t in self.tracks:
            age=now-t.stamp
            if not 0<=age<=.6:continue
            observed,shapes=envelope_candidates(t)
            vx,vy=t.velocity or (0.,0.)
            pts=tuple((x+vx*age,y+vy*age) for x,y in t.points)
            membership=classify(pts,zone,poly)
            # Measured exterior surfaces are not proof of full object exterior.
            if membership=='OUTSIDE_OBSERVED':
                # If a plausible car envelope could touch the track, preserve as uncertain.
                from c1_tracking import xy
                from c1_track_zone import contains,intersects,segments
                edges=segments(poly+(poly[0],))
                for b in shapes:
                    p=Pose(b.x+vx*age,b.y+vy*age,b.yaw)
                    corners=tuple(xy(p,x,y) for x,y in
                       [(-b.half_l,-b.half_w),(b.half_l,-b.half_w),(b.half_l,b.half_w),(-b.half_l,b.half_w)])
                    if (any(contains(c,poly) for c in corners) or any(contains(c,corners) for c in poly)
                        or any(intersects(a,b,c,d) for a,b in segments(corners+(corners[0],)) for c,d in edges)):
                        membership='BOUNDARY_UNCERTAIN';break
                if age>.15:membership='UNKNOWN'
            objects.append(dict(id=t.id,membership=membership,
                                race_obstacle=membership!='OUTSIDE_OBSERVED',
                                relative_velocity_mps=relative_velocity(t,ego_pose,ego_velocity),
                                observed_box=asdict(observed),shape_hypotheses=[asdict(b) for b in shapes],
                                age_s=age))
        risks={}
        if paths:
            for k,knots in paths.items():
                if not knots:raise ValueError('empty path')
                p=knots[0].pose
                if hypot(p.x-ego_pose.x,p.y-ego_pose.y)>.02 or abs(angle_wrap(p.yaw-ego_pose.yaw))>.05:
                    raise ValueError('path must begin at current ego pose')
            legacy=evaluate(self.tracks,zone,paths,now,self.last)
            for name,knots in paths.items():
                risks[name]=predict(self.tracks,knots,now,self.last,ego_speed=hypot(*ego_velocity))
                risks[name]['within_observed_boundary']=legacy['paths'][name]['within_observed_boundary']
        follow=risks.get('follow',{})
        needed=follow.get('nominal_ttc_s') is not None
        # A possible-only conflict merits verification, not a lane change.
        return dict(health='RECEIVING' if self.frame.clusters else 'DEGRADED',
                    boundary_valid=poly is not None,objects=objects,path_risks=risks,
                    avoidance_needed=needed,possible_hazard=follow.get('possible_ttc_s') is not None,
                    visibility_verified=False,overtake_allowed=False)

def self_test():
    from math import inf,pi
    from c1_tracking import Knot
    from c1_track_zone import Zone
    o=Pose(0.,0.,0.);p=Pose(.2,0.,0.)
    f=FrontC1(mask=())
    def scan(t,r):
        rays=[inf]*500;rays[250]=r
        return Scan(rays,-pi,2*pi/500,t)
    f.ingest(scan(0.,1.8),o,o,0.)
    f.ingest(scan(.1,1.6),p,p,0.)
    z=Zone(.1,((-1.,.7),(5.,.7)),((-1.,-.7),(5.,-.7)),'odom')
    path=[Knot(0.,p),Knot(2.,Pose(4.2,0.,0.))]
    r=f.report(.1,p,(2.,0.),zone=z,paths={'follow':path})
    assert r['boundary_valid'] and r['avoidance_needed']
    assert abs(r['objects'][0]['relative_velocity_mps'][0]+2.)<1e-8
    assert not r['overtake_allowed']
    assert f.report(.31,p,(2.,0.))['health']=='STALE'
    print('C1 V2 integration checks passed')
if __name__=='__main__':self_test()
