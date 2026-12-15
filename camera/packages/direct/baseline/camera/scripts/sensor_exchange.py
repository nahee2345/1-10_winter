"""Camera-only observation export. No drive authority."""
import math
from consumer_guard import ConsumerGuard
AGE=150_000_000

def number(x):
    return type(x) in (int,float) and math.isfinite(x)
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
