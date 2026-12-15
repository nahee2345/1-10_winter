"""V3 risk extensions. Diagnostic only; no map, ground truth or drive output."""
from math import sin,cos,atan2,hypot,pi,isfinite,floor
from dataclasses import replace
from c1_tracking import Pose,xy,angle_wrap,dense_path,blocked,DEFAULT_MASK,SENSOR_X,MAX_SCAN_AGE
from c1_core import MIN_RANGE,MAX_RANGE
from c1_prediction_v2 import Box,overlap,ego_box,envelope_candidates,motion,moved,shape_radius,broad_possible

def turn_hypotheses(track,t,measured_rate=None):
    """Constant speed/yaw-rate candidates; no assumed lane identity.
    Limit curvature by nominal 0.5m minimum radius. A measured rate is
    only a hypothesis (surface centroid motion can be noisy).
    """
    if track.velocity is None:return []
    vx,vy=track.velocity;speed=hypot(vx,vy)
    if speed<.25:return []
    yaw=atan2(vy,vx);limit=min(6.,speed/.5)
    rates=[-limit,-limit/2,limit/2,limit]
    if measured_rate is not None and isfinite(measured_rate):
        rates.append(max(-limit,min(limit,measured_rate)))
    out=[]
    for w in rates:
        if abs(w)<1e-4:continue
        dx=speed/w*(sin(yaw+w*t)-sin(yaw))
        dy=speed/w*(cos(yaw)-cos(yaw+w*t))
        out.append((w,dx,dy,.06+.08*t))
    return out

def curve_boxes(track,boxes,t,rate=None,query=None,radius=None):
    for w,dx,dy,pad in turn_hypotheses(track,t,rate):
        # Rotate all shape hypotheses about measured surface centroid,
        # not just the box orientation.
        cx,cy=track.center
        if query is not None and not broad_possible(query,cx+dx,cy+dy,radius,pad):continue
        a=w*t;c,s=cos(a),sin(a)
        for b in boxes:
            x,y=b.x-cx,b.y-cy
            yield Box(cx+dx+c*x-s*y,cy+dy+s*x+c*y,b.yaw+a,
                      b.half_l+pad,b.half_w+pad)

def curve_conflict(tracks,knots,now,rates=None,ego_speed=0.):
    rates=rates or {};first=None;hits={}
    samples=dense_path(knots)
    for tr in tracks:
        age=now-tr.stamp
        if not 0<=age<=.6:continue
        observed,boxes=envelope_candidates(tr)
        boxes=(observed,)+boxes
        radius=shape_radius(tr.center,boxes)
        if tr.velocity is None or hypot(*tr.velocity)<.25:continue
        for future,p,_ in samples:
            e=ego_box(p,.045+.01*ego_speed+.01*future)
            if any(overlap(e,b) for b in curve_boxes(tr,boxes,age+future,rates.get(tr.id),e,radius)):
                hits[tr.id]=future
                first=future if first is None else min(first,future)
                break
    return dict(curve_ttc_s=first,curve_conflict_ids=hits)

def ray_evidence(scan,point,pose,mask=DEFAULT_MASK,*,range_margin=.08):
    """Classify a point relative to current scan. This is point evidence,
    not full area clearance. Only valid finite returns support traversed rays.
    Use only scan-end pose for diagnostic view; real moving scan needs per-ray
    pose interpolation. Never use this function to grant maneuver permission.
    """
    dx,dy=point[0]-pose.x,point[1]-pose.y
    c,s=cos(pose.yaw),sin(pose.yaw)
    x,y=c*dx+s*dy-SENSOR_X,-s*dx+c*dy
    distance=hypot(x,y);angle=atan2(y,x)
    if distance<MIN_RANGE:return 'NEAR_UNKNOWN'
    if blocked(angle,mask):return 'MASKED'
    if distance>MAX_RANGE:return 'OUT_OF_RANGE'
    n=len(scan.ranges);inc=scan.angle_increment
    if n<2 or not isfinite(inc) or inc==0:return 'UNKNOWN'
    candidates=[]
    for a in (angle-2*pi,angle,angle+2*pi):
        i=round((a-scan.angle_min)/inc)
        if 0<=i<n:candidates.append((abs(a-(scan.angle_min+i*inc)),i))
    if not candidates:return 'UNKNOWN'
    err,i=min(candidates)
    if err>abs(inc)*.51:return 'UNKNOWN'
    r=scan.ranges[i]
    if not isfinite(r) or not MIN_RANGE<=r<=MAX_RANGE:return 'UNKNOWN'
    if abs(distance-r)<=range_margin:return 'RETURN_NEAR'
    return 'OCCLUDED' if distance>r+range_margin else 'RAY_TRAVERSED'

def path_visibility(scan,knots,pose,mask=DEFAULT_MASK):
    """Sample future padded footprints, including side/rear during turns.
    Current self-footprint omitted. No aggregate visibility certification."""
    counts={};seen=0;first_unknown=None;first_occluded=None
    for t,p,dist in dense_path(knots):
        if t<.05:continue
        for x in (-.12,0.,.2,.377):
            for y in (-.14,0.,.14):
                q=xy(p,x,y)
                # Points inside current ego body cannot establish visibility.
                d=(q[0]-pose.x,q[1]-pose.y);c,s=cos(pose.yaw),sin(pose.yaw)
                xx,yy=c*d[0]+s*d[1],-s*d[0]+c*d[1]
                if -.12<=xx<=.377 and abs(yy)<=.0945:continue
                k=ray_evidence(scan,q,pose,mask)
                counts[k]=counts.get(k,0)+1;seen+=1
                if k!='RAY_TRAVERSED' and first_unknown is None:first_unknown=dist
                if k in ('OCCLUDED','MASKED') and first_occluded is None:first_occluded=dist
    unknown=sum(v for k,v in counts.items() if k!='RAY_TRAVERSED')
    return dict(samples=seen,evidence=counts,unknown_fraction=unknown/seen if seen else 1.,
                first_unknown_path_m=first_unknown,first_occluded_path_m=first_occluded,
                visibility_verified=False)

def interval(times,step=.025):
    return None if not times else (max(0.,min(times)-step),max(times)+step)

def merge_windows(tracks,knots,conflict_box,now,rates=None,ego_speed=0.,buffer_s=.3):
    """Shared conflict area supplied by observed camera topology; no guessing
    priority from lane index. Compute occupied time windows, not right of way.
    """
    rates=rates or {}
    samples=dense_path(knots)
    ego_times=[t for t,p,_ in samples if overlap(ego_box(p,.045),conflict_box)]
    ew=interval(ego_times);out=[]
    for tr in tracks:
        age=now-tr.stamp
        if not 0<=age<=.6:continue
        nominal,boxes=envelope_candidates(tr);boxes=(nominal,)+boxes
        radius=shape_radius(tr.center,boxes)
        times=[]
        for t,_,_ in samples:
            elapsed=t+age
            candidates=(moved(b,dx,dy,pad) for _,dx,dy,pad in motion(tr,elapsed)
                        if broad_possible(conflict_box,tr.center[0]+dx,tr.center[1]+dy,radius,pad) for b in boxes)
            if any(overlap(b,conflict_box) for b in candidates) or any(
                    overlap(b,conflict_box) for b in curve_boxes(tr,boxes,elapsed,rates.get(tr.id),conflict_box,radius)):
                times.append(t)
        w=interval(times)
        if w is not None:
            clash=ew is not None and ew[0]<=w[1]+buffer_s and w[0]<=ew[1]+buffer_s
            order=('NO_EGO_ENTRY' if ew is None else 'TARGET_FIRST' if w[1]+buffer_s<ew[0]
                   else 'EGO_FIRST_CANDIDATE' if ew[1]+buffer_s<w[0] else 'OVERLAP_OR_UNCERTAIN')
            out.append(dict(id=tr.id,window_s=w,conflict=clash,arrival_order=order))
    out.sort(key=lambda x:x['window_s'][0])
    return dict(ego_window_s=ew,targets=out,conflict=any(x['conflict'] for x in out),
                merge_permission=False)

def self_test():
    from c1_tracking import Track,Knot
    from c1_core import Scan
    from math import inf
    t=Track(1,((0.,0.),),(0.,0.),0.,(1.,0.),3)
    arcs=turn_hypotheses(t,pi/4,2.)
    assert any(abs(dx-.5)<1e-6 and abs(dy-.5)<1e-6 for _,dx,dy,_ in arcs)
    assert any(dy<0 for _,dx,dy,_ in arcs)
    r=[inf]*500;r[250]=1.
    scan=Scan(r,-pi,2*pi/500,0.);p=Pose(0.,0.,0.)
    assert ray_evidence(scan,(.725,0.),p,())=='RAY_TRAVERSED'
    assert ray_evidence(scan,(1.5,0.),p,())=='OCCLUDED'
    assert ray_evidence(scan,(-1.,0.),p)=='MASKED'
    assert ray_evidence(scan,(.225,1.),p,())=='UNKNOWN'
    path=[Knot(0.,p),Knot(2.,Pose(4.,0.,0.))]
    q=Track(2,((2.,0.),),(2.,0.),0.,(0.,0.),3)
    out=merge_windows([q],path,Box(2.,0.,0.,.2,.2),0.)
    assert out['conflict'] and not out['merge_permission']
    assert not path_visibility(scan,path,p)['visibility_verified']
    print('V3 curved motion, occlusion and merge window checks passed')
if __name__=='__main__':self_test()
