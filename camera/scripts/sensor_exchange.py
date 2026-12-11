"""Provisional camera-side asynchronous sensor contract. No drive authority."""
import math
from consumer_guard import ConsumerGuard
AGE=150_000_000
SKEW=50_000_000
FUTURE=5_000_000

def number(x):
    return type(x) in (int,float) and math.isfinite(x)
def stamp_ok(p,now):
    if not isinstance(p,dict):return False
    s=p.get('stamp_ns');u=p.get('valid_until_ns')
    return type(s) is int and type(u) is int and 0<s<u<=s+AGE and now>0 and s<=now+FUTURE and now<u
def unavailable(state):
    return dict(schema_version=1,state=state,stamp_ns=None,valid_until_ns=None,frame='odom',
                diagnostic_only=True,free_space='UNKNOWN',maneuver_permission='NOT_EVALUATED',
                lane_paths=[],road_boundaries=[],adjacency_candidates=[],junction_candidates=[],
                confirmed_lane_count=None,ego_lane_id=None)

def export_camera(guard,now,wall):
    meta=guard.report(now,wall)
    if not meta['valid']:return unavailable(meta['state'])
    graph=guard.parts['graph'];geometry=guard.parts['geometry']
    if graph.get('frame')!='odom':return unavailable('NON_ODOM_SOURCE')
    stamp=meta['stamp_ns'];expiry=meta['valid_until_ns']
    if now>=expiry or not meta['receipt_remaining_ns']:return unavailable('EXPIRED')
    out=unavailable('OBSERVATIONS_ONLY')
    out.update(stamp_ns=stamp,valid_until_ns=expiry,sequence=stamp,epoch=graph['epoch'],
               path_version=graph.get('path_version',graph['epoch']),
               receipt_remaining_ns=meta['receipt_remaining_ns'])
    for n in graph['nodes']:
        if not isinstance(n,dict) or n.get('state')!='OBSERVED_CANDIDATE' or n.get('last_seen_ns')!=stamp:continue
        p=n.get('points_xy_m');h=n.get('heading_rad');kind=n.get('kind')
        if kind not in ('WHITE','YELLOW'):continue
        if not isinstance(p,list) or not isinstance(h,list) or len(p)<8 or len(p)!=len(h) or not all(isinstance(q,list) and len(q)==2 and all(number(x) for x in q) for q in p) or not all(number(x) for x in h):
            return unavailable('MALFORMED_GEOMETRY')
        if type(n.get('id')) is not int or type(n.get('valid_until_ns')) is not int or n['valid_until_ns']<=now:
            return unavailable('INVALID_OBSERVATION')
        item=dict(id=n['id'],kind=kind,points_xy_m=p,heading_rad=h,stamp_ns=stamp,
                  valid_until_ns=min(expiry,n['valid_until_ns']),position_sigma_m=n.get('position_sigma_m'),
                  state='OBSERVED_CANDIDATE',free_space='UNKNOWN',direction_confirmed=False)
        # Do not convert unvalidated covariance into a confidence claim.
        if item['position_sigma_m'] is not None and (not number(item['position_sigma_m']) or item['position_sigma_m']<0):
            return unavailable('INVALID_UNCERTAINTY')
        out['lane_paths' if kind=='WHITE' else 'road_boundaries'].append(item)
    if not out['lane_paths']:return unavailable('NO_CURRENT_OBSERVATION')
    ids={n['id'] for n in out['lane_paths']}
    out['adjacency_candidates']=[e for e in graph.get('adjacency_candidates',[]) if isinstance(e,dict) and isinstance(e.get('lane_ids'),list) and len(e['lane_ids'])==2 and all(type(i) is int and i in ids for i in e['lane_ids'])]
    out['topology_state']=graph.get('topology_state','UNKNOWN')
    # Junction positions are camera-ground-local, NOT odom: withhold until explicitly transformed.
    return out

class LidarInbox:
    """Provisional tracked_objects/status envelope, latest per stream, local expiry."""
    def __init__(self):
        self.parts={};self.high={};self.arrival={};self.last_clock=None
    def reset(self):
        self.parts.clear();self.high.clear();self.arrival.clear()
    def clock(self,now):
        if self.last_clock is not None and now<self.last_clock:self.reset()
        self.last_clock=now
    def ingest(self,kind,p,now,wall):
        self.clock(now)
        expected={'tracks':'TRACKS_AVAILABLE','status':'TRACKS_AVAILABLE'}[kind]
        s=p.get('stamp_ns') if isinstance(p,dict) else None
        if type(s) is int and s<self.high.get(kind,-1):return
        if not stamp_ok(p,now) or p.get('state')!=expected or p.get('frame')!='odom':
            self.parts.pop(kind,None);self.arrival.pop(kind,None)
            if type(s) is int and s<=now+FUTURE:self.high[kind]=max(s,self.high.get(kind,-1))
            return
        if s<=self.high.get(kind,-1):return
        self.high[kind]=s;self.parts[kind]=p;self.arrival[kind]=wall
    def pair(self,camera,now,wall):
        self.clock(now)
        def answer(state,**extra):
            return dict(schema_version=1,state=state,diagnostic_only=True,free_space='UNKNOWN',
                        maneuver_permission='NOT_EVALUATED',**extra)
        if camera.get('state')!='OBSERVATIONS_ONLY' or camera.get('frame')!='odom' or not stamp_ok(camera,now):
            return answer('CAMERA_UNAVAILABLE')
        if len(self.parts)!=2 or any(wall-self.arrival[k]>=AGE or not stamp_ok(p,now) for k,p in self.parts.items()):
            return answer('LIDAR_UNAVAILABLE')
        t=self.parts['tracks'];s=self.parts['status']
        if t['stamp_ns']!=s['stamp_ns'] or t['valid_until_ns']!=s['valid_until_ns']:
            return answer('LIDAR_STAMP_MISMATCH')
        if not isinstance(t.get('objects'),list):return answer('LIDAR_MALFORMED')
        skew=abs(camera['stamp_ns']-t['stamp_ns'])
        if skew>SKEW:return answer('SENSOR_SKEW_EXCEEDED',skew_ns=skew)
        return answer('TIME_FRAME_COMPATIBLE',camera_stamp_ns=camera['stamp_ns'],lidar_stamp_ns=t['stamp_ns'],
                      skew_ns=skew,valid_until_ns=min(camera['valid_until_ns'],t['valid_until_ns']),
                      object_count=len(t['objects']),frame='odom',object_projection='NOT_EVALUATED')
