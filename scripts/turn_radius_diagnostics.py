"""Evaluation-only turn geometry and nominal wheel slip budget."""
import math,bisect,statistics
L,T,RADIUS=.257,.162,.0335
WHEELS=('front_left','front_right','rear_left','rear_right')
def time(r):return int(r['sec'])+int(r['nsec'])*1e-9
def yaw(r):
    x,y,z,w=(float(r[k]) for k in ('qx','qy','qz','qw'))
    return math.atan2(2*(w*z+x*y),1-2*(y*y+z*z))
def wrap(x):return math.remainder(x,2*math.pi)
def evaluate(poses,joints,start,end):
    grouped={}
    names=[n+'_spin' for n in WHEELS]+['front_left_steer','front_right_steer']
    for r in joints:
        n=r['name'].split('::')[-1];ts=time(r)
        if start<=ts<=end and n in names:grouped.setdefault(ts,{})[n]=float(r['position'])
    poses=sorted(poses,key=time);times=[time(r) for r in poses]
    aligned=[]
    for ts,d in sorted(grouped.items()):
        if not all(n in d for n in names):continue
        i=bisect.bisect_left(times,ts)
        options=[k for k in (i-1,i) if 0<=k<len(times)]
        if not options:continue
        k=min(options,key=lambda k:abs(times[k]-ts))
        if abs(times[k]-ts)>.02:continue
        r=poses[k];x,y=float(r['x']),float(r['y']);h=yaw(r)
        if all(map(math.isfinite,(x,y,h,*d.values()))):aligned.append((ts,x,y,h,d))
    assert len(aligned)>20,'missing aligned wheel and body telemetry'
    # Integrate over non-overlapping intervals of at least 0.10 s to limit timestamp jitter.
    ds=dy=dh=path=0.;elapsed=0.
    budgets={n:dict(encoder_m=0.,projected_m=0.,lateral_abs_m=0.) for n in WHEELS}
    old=aligned[0]
    for cur in aligned[1:]:
        dt=cur[0]-old[0]
        if dt<.1:continue
        if dt>.3:old=cur;continue
        turn=wrap(cur[3]-old[3]);mid=old[3]+turn/2
        wx,wy=cur[1]-old[1],cur[2]-old[2]
        dx=math.cos(mid)*wx+math.sin(mid)*wy
        lateral=-math.sin(mid)*wx+math.cos(mid)*wy
        ds+=dx;dy+=lateral;dh+=turn;path+=math.hypot(wx,wy);elapsed+=dt
        for n,b in budgets.items():
            x=L if n.startswith('front') else 0.
            y=T/2 if n.endswith('left') else -T/2
            steer=(old[4][n+'_steer']+cur[4][n+'_steer'])/2 if n.startswith('front') else 0.
            ux=dx-y*turn;uy=lateral+x*turn
            b['projected_m']+=math.cos(steer)*ux+math.sin(steer)*uy
            b['lateral_abs_m']+=abs(-math.sin(steer)*ux+math.cos(steer)*uy)
            b['encoder_m']+=RADIUS*(cur[4][n+'_spin']-old[4][n+'_spin'])
        old=cur
    assert elapsed>=1.8 and abs(dh)>.1 and ds>.1,'insufficient steady turn intervals'
    for b in budgets.values():
        b['longitudinal_slip_proxy_pct']=100*(b['encoder_m']-b['projected_m'])/max(abs(b['projected_m']),.001)
        b['lateral_scrub_proxy_pct']=100*b['lateral_abs_m']/max(abs(b['projected_m']),.001)
    rear_l,rear_r=(budgets[n]['encoder_m'] for n in ('rear_left','rear_right'))
    rear_s=(rear_l+rear_r)/2
    enc_yaw=(rear_r-rear_l)/T
    return dict(aligned_samples=len(aligned),integrated_seconds=elapsed,
        physical_forward_speed_mps=ds/elapsed,physical_lateral_speed_mps=dy/elapsed,
        physical_yaw_rate_rad_s=dh/elapsed,physical_path_radius_m=path/abs(dh),
        physical_longitudinal_radius_m=ds/abs(dh),body_slip_angle_deg=math.degrees(math.atan2(dy,ds)),
        encoder_forward_speed_mps=rear_s/elapsed,encoder_yaw_rate_rad_s=enc_yaw/elapsed,
        encoder_radius_m=abs(rear_s/enc_yaw) if abs(enc_yaw)>1e-6 else None,
        encoder_vs_physical_yaw_error_deg=math.degrees(enc_yaw-dh),wheel_budget=budgets,
        scope='nominal wheel centers and steering axes; slip proxies, not direct contact-point velocities; ground truth evaluation only')
