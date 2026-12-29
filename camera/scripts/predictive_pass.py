"""Opt-in ten-target Gazebo prediction. Never authorizes blind return.
Local coordinates use command dead reckoning, not measured odometry.
The C1 stop guard and observed lane/arc checks retain final authority.
"""
from collections import Counter
from math import cos, sin, hypot, isfinite, sqrt
import numpy as np
from c1_follow_guard import BRAKE, REACTION, MAX_AGE, SAFETY_GAP, PaceEligibility, creep_limit
from c1_core import FRONT_EXTENT, CAR_LENGTH, CAR_WIDTH
from c1_tracking import Tracker, ScanFrame, Cluster, Pose, xy

MAX_V = 11 / 3.6
CHANGE_V = 1.65
ACCEL = .8
ERROR = .05
LEAD_BRAKE = 3.0  # provisional stronger braking by the lead car
DEADLINE = 3_000_000_000


def headway(ego, lead, latency):
    reaction = REACTION + latency
    reserve = SAFETY_GAP + ERROR + .25*max(0.,ego-lead)
    stop = ego * reaction + ego**2 / (2 * BRAKE) - lead**2 / (2 * LEAD_BRAKE)
    return reserve + max(0., stop)


def pass_time(gap, ego, lead):
    """Estimated time through longitudinal clearance, excluding blind return.
    Budget a 1.65 m lane change, then acceleration and cruise at most 11 km/h.
    """
    if lead >= MAX_V:
        return None
    v = min(ego, CHANGE_V)
    ramp = (CHANGE_V - v) / ACCEL
    distance = (v + CHANGE_V) * ramp / 2
    change = (sqrt(v*v + 2*ACCEL*1.65)-v)/ACCEL if distance >= 1.65 else ramp+(1.65-distance)/CHANGE_V
    v = min(CHANGE_V, v + ACCEL*change)
    remaining = gap + 2*CAR_LENGTH + .20 + lead*change - 1.65
    if remaining <= 0:
        return change
    ramp = (MAX_V-v)/ACCEL
    gain = (v-lead)*ramp + .5*ACCEL*ramp**2
    if gain >= remaining:
        return change + (sqrt((v-lead)**2 + 2*ACCEL*remaining)-(v-lead))/ACCEL
    return change + ramp + (remaining-gain)/(MAX_V-lead)


class Predictor:
    def __init__(self,*,close_pass=False):
        self.close_pass=close_pass
        self.close_peak=0.
        self.counts = Counter()
        self.ego = 0.
        self.origin = None
        self.passed_id = None
        self.pass_ids = set()
        self.lost_pass = False
        self.return_reason = 'NO_PASS'
        self.emergencies = 0
        self.last_stamp = None
        self.reset()

    def reset(self):
        self.tracker = Tracker(retention=.22)
        self.pose = Pose(0., 0., 0.)
        self.seq = None
        self.objects = []
        self.lead_id = self.start = None
        self.windows = {}
        self.retry_samples = {}
        self.lane_error = self.moving_lower = None
        self.recovery_gate = PaceEligibility()
        self.recovery_until = 0
        self.ranges = {}
        self.closing = None
        self.short_candidate = False
        self.cap = self.eta = self.gap = self.required = self.lead = None
        self.reason = 'FOLLOW_NO_EVIDENCE'
        self.allowed = False
        if self.origin is not None:
            self.return_reason = 'HOLD_TRACK_LOST'
            self.lost_pass = True
            self.pass_ids.clear()
            self.passed_id = None

    def observe(self, stamp, guard, age, delta, speed, yaw, follow, preview, curve, merge):
        dt = 0. if self.last_stamp is None else (stamp-self.last_stamp)/1e9
        self.last_stamp = stamp
        frame = guard.scan_frame
        if (not guard.valid or frame is None or not 0 <= age <= MAX_AGE
                or not -.10 <= delta <= MAX_AGE or not 0 <= dt <= .15
                or not all(map(isfinite, (speed, yaw, frame.stamp)))):
            self.reset()
            return
        self.ego += max(-BRAKE*dt, min(1.5*dt, speed-self.ego))
        p = self.pose
        angle = p.yaw + yaw*dt/2
        self.pose = Pose(p.x+self.ego*dt*cos(angle), p.y+self.ego*dt*sin(angle), p.yaw+yaw*dt)
        p = self.pose
        if guard.seq != self.seq:
            last = self.tracker.last_stamp
            if last is not None and (not 0 < frame.stamp-last <= .21 or guard.seq < self.seq):
                self.reset()
                return
            self.seq = guard.seq
            clusters = tuple(Cluster(tuple(xy(p,*q) for q in c.points)) for c in frame.clusters)
            tracks = self.tracker.update(ScanFrame(frame.stamp,clusters,frame.valid_fraction,frame.masked_fraction))
            self.objects = []
            c,s = cos(p.yaw),sin(p.yaw)
            for t in tracks:
                x,y = t.center[0]-p.x,t.center[1]-p.y
                vx,vy = t.velocity or (0.,0.)
                stable = t.hits >= 4 and t.velocity is not None and t.stamp == frame.stamp and len(t.points)>=3
                front = min((a-p.x)*c+(b-p.y)*s for a,b in t.points)-FRONT_EXTENT
                self.objects.append((t.id,c*x+s*y,c*y-s*x,c*vx+s*vy,c*vy-s*vx,front,stable))
            # Distinct lidar timestamps only. Closing speed is independent
            # of command dead reckoning, absolute speed still depends on it.
            histories = {}
            observed = {t.id for t in tracks if t.stamp==frame.stamp}
            for ident,_,_,_,_,gap,_ in self.objects:
                history = self.ranges.get(ident, [])
                if history and frame.stamp-history[-1][0] > .21:
                    history = []
                if ident in observed:
                    history = (history+[(frame.stamp,gap)])[-4:]
                histories[ident] = history
            self.ranges = histories
            self.retry_samples = {i:r for i,r in self.retry_samples.items() if i in observed}
            self.windows = {i:w for i,w in self.windows.items() if i in histories}
            if any(hypot(max(0.,x-FRONT_EXTENT,-(CAR_LENGTH-FRONT_EXTENT)-x),
                         max(0.,abs(y)-CAR_WIDTH/2)) <= .05 for x,y in guard.points):
                self.emergencies += 1
        self.allowed = False
        self.cap = self.eta = self.gap = self.required = self.lead = None
        self.short_candidate = False
        self.lead_id = self.start = self.closing = self.moving_lower = None
        self.reason = 'FOLLOW_NO_LEAD'
        if self.origin is not None:
            ids = {o[0] for o in self.objects}
            if not self.pass_ids.issubset(ids):
                self.lost_pass = True
                self.pass_ids.intersection_update(ids)
            self.return_reason = 'HOLD_TRACK_LOST' if self.lost_pass else 'TRACKING_PASS'
        a = np.asarray(follow,float)
        if a.ndim != 2 or a.shape[1]!=2 or len(a)<2 or not np.isfinite(a).all() or np.any(np.diff(a[:,0])<0):
            self.reason = 'FOLLOW_GUIDE_UNKNOWN'
            return
        candidates = [o for o in self.objects if 0 <= o[5] <= 4 and o[1] <= a[-1,0]+.25
                      and abs(o[2]-np.interp(o[1],a[:,0],a[:,1])) <= CAR_WIDTH+.04]
        if not candidates:
            self.lead_id = self.start = None
            return
        ident,x,y,vx,vy,gap,stable = min(candidates,key=lambda o:o[5])
        self.start, expired = self.windows.setdefault(ident,(stamp,False))
        if not expired and stamp-self.start >= DEADLINE:
            expired = True
            self.windows[ident] = (self.start,True)
            self.counts['deadline_follow'] += 1
        self.lead_id,self.gap = ident,gap
        self.lane_error=abs(y-np.interp(x,a[:,0],a[:,1])) if x<=a[-1,0] else None
        latency = max(age,delta,0.)
        history = self.ranges[ident]
        if stable and len(history)==4 and history[-1][0]-history[0][0]>=.10:
            self.closing = (history[0][1]-history[-1][1])/(history[-1][0]-history[0][0])
        # Credit the slower estimate for braking and the faster for passing.
        range_lead = self.ego-self.closing if self.closing is not None else 0.
        lead = max(0.,min(vx,range_lead)-.15) if stable else 0.
        self.required = headway(self.ego,lead,latency)
        reserve = SAFETY_GAP + ERROR + .25*max(0.,self.ego-lead)
        # Positive root of the stopping inequality. The original static C1
        # check still runs afterwards, even if the moving estimate is faster.
        b = BRAKE*(REACTION+latency)
        self.cap = max(0.,sqrt(b*b+2*BRAKE*max(0.,gap-reserve+lead**2/(2*LEAD_BRAKE)))-b)
        reliable = (stable and self.closing is not None and abs(vy)<=.35
                    and vx>=-.15 and abs(range_lead-vx)<=.35)
        if reliable:
            self.moving_lower = max(0.,min(vx,range_lead))
        if expired and reliable and self.moving_lower>.05:
            # A fresh scan, not a camera frame, can contribute once.
            seq,n = self.retry_samples.get(ident,(None,0))
            if self.seq!=seq:
                self.retry_samples[ident]=(self.seq,n+1)
        else:
            self.retry_samples.pop(ident,None)
        if expired:
            self.reason = 'FOLLOW_DEADLINE'
        elif not reliable:
            self.reason = 'FOLLOW_UNCERTAIN_MOTION'
        else:
            self.lead = max(0.,vx,range_lead)
            self.eta = pass_time(gap,self.ego,self.lead)
            need = gap+2*CAR_LENGTH+.20+self.lead*(self.eta or 0.)
            if self.eta is None or self.lead+.15 >= MAX_V:
                self.reason = 'FOLLOW_SPEED_LIMIT'
            elif merge is not None or (curve is not None and (not isfinite(curve) or curve < need+.20)):
                self.reason = 'FOLLOW_CURVE_OR_MERGE'
            elif preview is None or not isfinite(preview) or preview < 2.10:
                self.short_candidate = bool(preview is not None and 1.70 <= preview < 2.10 and self.eta <= 5.)
                self.reason = 'FOLLOW_SHORT_PREVIEW'
            elif need+.20 > preview and self.eta > 5.:
                self.reason = 'FOLLOW_LONG_PASS_UNOBSERVED'
            else:
                # Only propose the locally observed lane change. The 3.5 m
                # BEV cannot certify the entire pass. Replan on each frame,
                # retain baseline merge handling and never promise a return.
                self.allowed = True
                self.reason = 'CANDIDATE' if need+.20 <= preview else 'LOCAL_CHANGE_ONLY'
        self.counts[self.reason] += 1

    def creep_target(self):
        # Preserve an opening speed above the 0.06 m/s tracking threshold.
        # The schedule is a ceiling, not a reason to catch a slower lead.
        if self.moving_lower is None or not isfinite(self.moving_lower):return 0.
        return min(creep_limit(self.gap),max(0.,self.moving_lower-.10))

    def opening_forecast(self,guard):
        """Only an isolated, consistently receding lead on a visible straight.
        Forecast is for steering selection only, never for stopping distance.
        """
        if not (self.close_pass and self.allowed and not self.short_candidate
                and self.seq==guard.seq and guard.valid and not guard.bad_count
                and self.gap is not None and .20-1e-12<=self.gap<1.
                and 0<=self.ego<=creep_limit(self.gap)+1e-12 and self.moving_lower is not None
                and self.moving_lower>.12 and self.required<=self.gap):
            return None
        front=[o for o in self.objects if o[0]==self.lead_id and o[6]]
        # During steering the lead rotates away from the sensor axis.
        # Check its lateral error on the observed guide, never extrapolate.
        if len(front)!=1 or self.lane_error is None or self.lane_error>.08 or abs(front[0][4])>.08:return None
        if any(o[0]!=self.lead_id and hypot(o[1],o[2])<3. for o in self.objects):return None
        history=self.ranges.get(self.lead_id,[])
        if len(history)!=4 or min(d for _,d in history)<SAFETY_GAP:return None
        rates=[]
        for (t,x),(u,y) in zip(history,history[1:]):
            if not .04<=u-t<=.16:return None
            rates.append((y-x)/(u-t))
        if min(rates)<.06 or max(rates)-min(rates)>.20:return None
        # Forecast only this measured cluster. Unassociated points stay fixed.
        clusters=[c for c in guard.scan_frame.clusters
                  if abs(min(x for x,y in c.points)-FRONT_EXTENT-self.gap)<.005
                  and abs(c.center[1]-front[0][2])<.03]
        if len(clusters)!=1:return None
        points=np.asarray(clusters[0].points)
        if (len(points)<3 or np.ptp(points[:,0])>.10 or np.ptp(points[:,1])<.08
                or np.max(np.abs(points[:,1]))>.22):return None
        # Range rates are relative. Convert to the same forward frame as
        # the ego arc; the independent stop bound gives no motion credit.
        return points,max(0.,min(self.moving_lower,self.ego+min(rates))-.05)

    def retry(self,stamp):
        """Start a new decision window, never authorize steering here."""
        if self.reason!='FOLLOW_DEADLINE' or self.start is None:return False
        if stamp-self.start<DEADLINE+500_000_000:return False
        if self.retry_samples.get(self.lead_id,(None,0))[1]<3:return False
        self.retry_samples.pop(self.lead_id,None)
        self.windows[self.lead_id]=(stamp,False)
        self.counts['retry_windows']+=1
        # Recompute motion, curve, merge, preview and clearance next frame.
        return True

    def aligned(self,stamp):
        self.recovery_gate=PaceEligibility()
        self.recovery_until=stamp+5_000_000_000

    def recover_speed(self,v,w,state,stamp,guard,age,delta,trial,branch,previous,dt):
        """Increase only the ramp on a stable straight before all final guards."""
        if not self.recovery_until or stamp>self.recovery_until:return v,w
        c=branch.base
        eligible=(state=='TRACKING' and v>0 and trial.phase=='FOLLOW'
                  and branch.reason=='BASE' and branch.merge_distance is None
                  and not c.tight_preview and c.curve_distance_m is None and abs(w/v)<.20
                  and 0<dt<=.15 and not len(guard.points))
        if not self.recovery_gate.update(stamp,guard,age,delta,'FOLLOW' if eligible else 'WAIT'):
            return v,w
        # Accumulate clean scans concurrently with camera stabilization.
        # Both gates must pass on the very frame that requests extra speed.
        if not (c.mode=='STRAIGHT_STABILIZED' and c.allow_straight_boost and c.fast
                and abs(c.offset)<=.012 and abs(c.heading)<=.026
                and c.speed_limit_mps>=MAX_V-1e-6):return v,w
        target=min(MAX_V,c.speed_limit_mps,previous+2.50*dt)
        if target<=v:return v,w
        self.counts['recovery_ramp_proposals']+=1
        return target,w*target/v

    def conflicts(self, fit, include_lead=False):
        # Veto traffic that may cross the candidate lane during the pass.
        # Include missed/tentative tracks as hazards. No clearance from absence.
        for ident,x,y,vx,vy,gap,stable in self.objects:
            if not include_lead and ident == self.lead_id:
                continue
            for t in np.linspace(0.,min(1.5 if include_lead else 3.,self.eta or 3.),16):
                px = x+vx*t
                width = CAR_WIDTH+.13+.05*t if stable else CAR_WIDTH+.20+.35*t
                if -1.-MAX_V*t <= px <= 2.1+MAX_V*t and abs(y+vy*t-fit[0]-fit[1]*px) <= width:
                    return True
        return False

    def limit(self,v,w):
        if self.cap is None or v<=self.cap:
            return v,w
        return self.cap,w*self.cap/v

    def log(self,stamp):
        return [self.reason,self.lead_id,self.ego,self.lead,
                self.closing,self.gap,self.required,
                self.eta,self.cap,None if self.start is None else (stamp-self.start)/1e9,
                self.return_reason,self.passed_id,len(self.objects)]

    def evidence(self):
        return dict(close_pass_enabled=self.close_pass,close_peak_accepted_command_kmh=self.close_peak*3.6,
                    predictive_counts=dict(self.counts),predictive_5cm_scans=self.emergencies,
                    predictive_closing_source='C1_RANGE_RATE',predictive_speed_source='COMMAND_DEAD_RECKONING',predictive_return=self.return_reason)

    def begin(self, signature, direction):
        self.recovery_until=0
        if self.origin is None:
            self.origin = signature
            self.direction = direction
        else:
            self.counts['successive_entry'] += 1
        self.passed_id = self.lead_id
        self.pass_ids.add(self.lead_id)
        self.return_reason = 'HOLD_TRACK_LOST' if self.lost_pass else 'TRACKING_PASS'
        self.counts['entries'] += 1
        self.start = None

    def return_check(self, matches, fit):
        """C1 rear mask cannot establish clearance. Never use a timed return."""
        if not matches:
            self.return_reason = 'HOLD_ORIGINAL_GUIDE_UNKNOWN'
            return False
        targets = [o for o in self.objects if o[0] in self.pass_ids and o[6]]
        if self.lost_pass or not targets or len(targets)!=len(self.pass_ids):
            self.return_reason = 'HOLD_TRACK_LOST'
        elif any(t[1] > -CAR_LENGTH-SAFETY_GAP for t in targets):
            self.return_reason = 'HOLD_PASS_UNCONFIRMED'
        elif self.conflicts(fit,include_lead=True):
            self.return_reason = 'HOLD_RETURN_TRAFFIC'
        else:
            self.return_reason = 'HOLD_REAR_UNKNOWN'
        return False
