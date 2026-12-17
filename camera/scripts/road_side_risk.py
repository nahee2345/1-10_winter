"""Front-C1 side-risk memory for a Gazebo-only experimental maneuver.

Never certify rear clearance from a missing return. Road membership is only
for race/side-corridor classification; raw points remain in the final C1
collision guard. No map truth, odometry, or rear sensor is assumed.
"""
import numpy as np

UNKNOWN,IN_ROAD,OUTSIDE=0,1,2
HOLD_NS=1_000_000_000  # provisional simulation hold after a close return
REARM_NS=200_000_000
LANE_PITCH=.45
SIDE_HALF=.235
OUTSIDE_MARGIN=.08

def road_membership(points,yellow,fit):
    """Classify only within a currently observed, two-sided straight strip.

    Outside needs a margin from an observed boundary. No extrapolated rear
    road polygon; points in unsupported sections remain UNKNOWN.
    """
    p=np.asarray(points,float).reshape(-1,2)
    out=np.full(len(p),UNKNOWN,dtype=np.int8)
    if fit is None or yellow is None:return out
    a=np.asarray(yellow,float)
    if a.ndim!=2 or a.shape[1]!=2 or len(a)<16 or not np.isfinite(a).all():return out
    a=a[(a[:,0]>=.30)&(a[:,0]<=1.40)]
    bounds=[]
    for sign in (-1,1):
        b=a[sign*(a[:,1]-fit[0]-fit[1]*a[:,0])>.13]
        if len(b)<8 or np.ptp(b[:,0])<.25:return out
        k,z=np.polyfit(b[:,0],b[:,1],1)
        if abs(k-fit[1])>.15 or np.max(np.abs(b[:,1]-k*b[:,0]-z))>.055:return out
        bounds.append((float(k),float(z),float(b[:,0].min()),float(b[:,0].max())))
    lo=max(bounds[0][2],bounds[1][2]);hi=min(bounds[0][3],bounds[1][3])
    if hi-lo<.25:return out
    x,y=p.T
    right=bounds[0][0]*x+bounds[0][1]
    left=bounds[1][0]*x+bounds[1][1]
    valid=np.isfinite(p).all(axis=1)&(x>=lo)&(x<=hi)&(left>right)
    out[valid&(y>=right)&(y<=left)]=IN_ROAD
    out[valid&((y<right-OUTSIDE_MARGIN)|(y>left+OUTSIDE_MARGIN))]=OUTSIDE
    return out

def corridor_risk(points,yellow,fit,offset=0.,*,near_min=-.55,near_max=.85):
    """Observed/unknown close returns in an intended lane, not a free-space test."""
    p=np.asarray(points,float).reshape(-1,2)
    if fit is None or not len(p):return False,0,0
    x,y=p.T
    relevant=np.isfinite(p).all(axis=1)&(x>=near_min)&(x<=near_max)&(np.abs(y-(fit[0]+fit[1]*x+offset))<=SIDE_HALF)
    q=p[relevant]
    r=road_membership(q,yellow,fit)
    # Confirmed outside is not a race-lane target; UNKNOWN still vetoes a
    # maneuver when it lies in the intended swept lane. Raw returns remain.
    return bool(np.any(r!=OUTSIDE)),int(np.count_nonzero(r==UNKNOWN)),int(np.count_nonzero(r==OUTSIDE))

class SideRiskMemory:
    def __init__(self):
        self.last_seq=None;self.last_stamp=None;self.first_good=None;self.fresh_scans=0
        self.hold_until={-1:0,1:0}
        self.scans=0;self.blocks=0;self.unknown_returns=0;self.outside_returns=0;self.invalidations=0
        self.active_conflicts=0;self.active_seq=None;self.active_result=False;self.reason='REAR_UNKNOWN'
    def invalidate(self,stamp):
        self.last_seq=None;self.last_stamp=None;self.first_good=None;self.fresh_scans=0
        for s in (-1,1):self.hold_until[s]=max(self.hold_until[s],int(stamp)+HOLD_NS)
        self.active_seq=None;self.active_result=False
        self.invalidations+=1;self.reason='REARM_AFTER_LOSS'
    def observe(self,seq,stamp,points,yellow,fit):
        stamp=int(stamp)
        if self.last_stamp is not None and (stamp<self.last_stamp or stamp-self.last_stamp>300_000_000):
            self.invalidate(stamp)
        if self.last_seq==seq:return
        self.last_seq=seq;self.last_stamp=stamp;self.scans+=1
        # A missing guide or boundary cannot count as a new settled scan.
        a=np.asarray(yellow,float) if yellow is not None else np.empty((0,2))
        if fit is None or a.ndim!=2 or a.shape[1]!=2 or len(a)<16:
            self.first_good=None;self.fresh_scans=0;self.reason='ROAD_SUPPORT_UNKNOWN';return
        probe=np.array([[x,fit[0]+fit[1]*x] for x in (.65,.85)])
        if not np.all(road_membership(probe,a,fit)==IN_ROAD):
            self.first_good=None;self.fresh_scans=0;self.reason='ROAD_SUPPORT_UNKNOWN';return
        if self.first_good is None:self.first_good=stamp
        self.fresh_scans+=1
        for side in (-1,1):
            blocked,unknown,outside=corridor_risk(points,yellow,fit,side*LANE_PITCH)
            self.unknown_returns+=unknown;self.outside_returns+=outside
            if blocked:self.hold_until[side]=max(self.hold_until[side],stamp+HOLD_NS)
    def blocked(self,side,stamp):
        side=1 if side>0 else -1;stamp=int(stamp)
        if self.first_good is None or self.fresh_scans<3 or stamp-self.first_good<REARM_NS:
            self.reason='SIDE_SCAN_REARM';self.blocks+=1;return True
        if stamp<self.hold_until[side]:
            self.reason='RECENT_SIDE_OCCUPANCY';self.blocks+=1;return True
        # Does not mean rear is clear. This is an observed-side veto only.
        self.reason='NO_RECENT_SIDE_RISK_REAR_UNKNOWN';return False
    def current_target_conflict(self,points,yellow,fit,seq=None):
        if seq is not None and seq==self.active_seq:return self.active_result
        blocked,unknown,outside=corridor_risk(points,yellow,fit)
        self.active_seq=seq;self.active_result=blocked
        self.unknown_returns+=unknown;self.outside_returns+=outside
        if blocked:self.active_conflicts+=1;self.reason='OBSERVED_OR_UNKNOWN_NEAR_TARGET'
        return blocked
    def evidence(self):
        return dict(side_risk_scans=self.scans,side_risk_vetoes=self.blocks,
                    side_risk_unknown_returns=self.unknown_returns,side_risk_outside_returns=self.outside_returns,
                    side_risk_invalidations=self.invalidations,side_risk_active_conflicts=self.active_conflicts,
                    side_risk_reason=self.reason,rear_clearance_status='UNKNOWN_FRONT_SENSOR_ONLY')
