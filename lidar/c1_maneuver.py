"""Advisory maneuver state machine. No actuator or authorization.
Front-only C1 does not establish rear coverage. Candidate names identify
externally supplied feasible paths; this code never invents a lane.
"""
from math import isfinite

class ManeuverAdvisor:
    def __init__(self):
        self.last=None;self.blocked_since=None;self.clear_since=None
        self.state='FOLLOW';self.last_observation=None;self.stalled_since=None
    def update(self,now,report,*,speed,phase='FOLLOW',original_lane_reached=False,
               passed_confirmed=False):
        if not isfinite(now) or not isfinite(speed) or speed<0:
            raise ValueError('invalid state')
        if self.last is not None and now<=self.last:raise ValueError('non-monotonic decision')
        if phase not in ('FOLLOW','CHANGING','PASSING','RETURNING','STOPPED'):
            raise ValueError('invalid maneuver phase')
        if self.last is not None and now-self.last>.25:
            self.clear_since=None;self.blocked_since=None;self.stalled_since=None
        self.last=now
        stamp=report.get('scan_stamp',now)
        fresh=isinstance(stamp,(float,int)) and isfinite(stamp) and 0<=now-stamp<=.20 and (self.last_observation is None or stamp>self.last_observation)
        if fresh:self.last_observation=stamp
        risks=report.get('path_risks',{})
        def blocked(p):
            return (p.get('nominal_ttc_s') is not None or p.get('possible_ttc_s') is not None
                    or p.get('curve_ttc_s') is not None or p.get('merge_conflict',False))
        def candidate(name):
            p=risks.get(name)
            return bool(p and p.get('within_observed_boundary') and p.get('state') not in ('STALE','INVALID')
                        and not blocked(p))
        follow=risks.get('follow',{})
        obstacle=blocked(follow)
        definite=follow.get('nominal_ttc_s') is not None
        possible_only=obstacle and not definite
        healthy=report.get('health')=='RECEIVING' and report.get('boundary_valid') and bool(follow) and follow.get('within_observed_boundary',False)
        alternatives=[k for k in ('left','right') if candidate(k)]
        if not healthy:
            self.blocked_since=None;self.clear_since=None;self.stalled_since=None
        elif obstacle:
            if self.blocked_since is None and fresh:self.blocked_since=now
            if speed<.10:
                if self.stalled_since is None and fresh:self.stalled_since=now
            else:self.stalled_since=None
            self.clear_since=None
        else:
            self.blocked_since=None;self.stalled_since=None
            if fresh and self.clear_since is None:self.clear_since=now
        if not healthy:
            state='SENSOR_OR_PATH_UNKNOWN';request='CONTROLLED_STOP_REVIEW'
        elif phase in ('CHANGING','PASSING','RETURNING'):
            active=risks.get('active')
            if not active or not active.get('within_observed_boundary') or blocked(active):
                state='ABORT_REVIEW'
                # A return is not intrinsically safe; continuing/decelerating
                # may be safer. Never force steering or reverse.
                request='CHECK_ABORT_OR_BRAKE' if candidate('abort') else 'BRAKE_REVIEW'
            elif phase=='RETURNING' and original_lane_reached:
                state='FOLLOW';request='RESUME_FOLLOW_REVIEW'
            elif passed_confirmed and candidate('return'):
                state='RETURN_REVIEW';request='VERIFY_RETURN_REAR_AND_SIDE'
            else:
                state='MANEUVER_MONITOR';request='MONITOR_ACTIVE_PATH'
        elif possible_only:
            state='POSSIBLE_HAZARD_REVIEW';request='RECHECK_AND_SPEED_REVIEW'
        elif obstacle:
            stalled=speed<.10 and self.stalled_since is not None and now-self.stalled_since>=1.5
            if stalled:
                state='CONGESTION';request='VERIFY_ESCAPE_CANDIDATES' if alternatives else 'WAIT_RECHECK'
            elif alternatives:
                state='OVERTAKE_REVIEW';request='VERIFY_SIDE_AND_REAR'
            else:
                state='FOLLOW_BLOCKED';request='DECELERATE_REVIEW'
        elif phase=='STOPPED':
            stable=fresh and self.clear_since is not None and now-self.clear_since>=.5
            state='RESTART_REVIEW' if stable else 'WAIT_RECHECK'
            request='VERIFY_RESTART_PATH' if stable else 'WAIT_RECHECK'
        else:
            state='FOLLOW_MONITOR';request='MONITOR'
        self.state=state
        return dict(state=state,request=request,alternatives_to_verify=alternatives,
                    overtake_allowed=False,restart_allowed=False,return_allowed=False,
                    stop_requested=state in ('SENSOR_OR_PATH_UNKNOWN','FOLLOW_BLOCKED','ABORT_REVIEW'),
                    visibility_verified=False)

def self_test():
    a=ManeuverAdvisor()
    good=dict(state='UNKNOWN',within_observed_boundary=True)
    hit=dict(state='NOMINAL_CONFLICT',within_observed_boundary=True,nominal_ttc_s=.7)
    def r(**paths):return dict(health='RECEIVING',boundary_valid=True,path_risks=paths)
    assert a.update(0.,r(follow=hit,left=good),speed=1.)['state']=='OVERTAKE_REVIEW'
    assert a.update(.1,r(follow=hit,left=good,active=hit,abort=good),speed=1.,phase='CHANGING')['state']=='ABORT_REVIEW'
    assert a.update(.2,r(follow=good,active=good,**{'return':good}),speed=1.,phase='PASSING',passed_confirmed=True)['state']=='RETURN_REVIEW'
    assert a.update(.3,r(follow=hit),speed=0.)['state']=='FOLLOW_BLOCKED'
    for i in range(4,20):a.update(i/10,r(follow=hit,left=good),speed=0.)
    assert a.update(2.,r(follow=hit,left=good),speed=0.)['state']=='CONGESTION'
    assert a.update(2.1,r(follow=good),speed=0.,phase='STOPPED')['state']=='WAIT_RECHECK'
    for i in range(22,27):a.update(i/10,r(follow=good),speed=0.,phase='STOPPED')
    o=a.update(2.7,r(follow=good),speed=0.,phase='STOPPED')
    assert o['state']=='RESTART_REVIEW' and not o['restart_allowed']
    assert a.update(2.8,{},speed=0.)['state']=='SENSOR_OR_PATH_UNKNOWN'
    a=ManeuverAdvisor()
    possible=dict(state='POSSIBLE_CONFLICT',within_observed_boundary=True,possible_ttc_s=.8)
    q=a.update(0.,r(follow=possible),speed=1.)
    assert q['state']=='POSSIBLE_HAZARD_REVIEW' and not q['stop_requested']
    a=ManeuverAdvisor()
    for i in range(18):
        q=a.update(i*.1,r(follow=hit),speed=1.)
    q=a.update(1.8,r(follow=hit,left=good),speed=0.)
    assert q['state']!='CONGESTION'
    print('V3 maneuver advisory state checks passed')
if __name__=='__main__':self_test()
