"""Independent lane-specific lap and measured speed evaluation; never used in control."""
import argparse,csv,json,math
from pathlib import Path

def progress(x,y,r=1.,straight=4.):
    half=straight/2
    if x>half:return straight+r*(math.atan2(y,x-half)+math.pi/2)
    if x< -half:return 2*straight+math.pi*r+r*((math.atan2(y,x+half)-math.pi/2)%(2*math.pi))
    return x+half if y<0 else straight+math.pi*r+half-x

def evaluate(root):
    meta=json.loads((root/'mount.json').read_text())
    lane=int(meta.get('lane',2));r=float(meta.get('lane_radius_m',1.))
    radii=meta.get('track',{}).get('lane_center_radii_m',[.55,1.,1.45])
    valid=any(len(radii)==3 and all(abs(x-y)<1e-9 for x,y in zip(radii,expected)) for expected in ([.55,1.,1.45],[.50,.95,1.40]))
    if not valid or lane not in (1,2,3) or abs(r-radii[lane-1])>1e-9:
        raise ValueError('invalid target lane')
    length=float(meta.get('track',{}).get('straight_length_m',4.))
    if length not in (4.,15.):raise ValueError('unsupported track straight length')
    half=length/2
    lap=2*length+2*math.pi*r
    if not all((root/f).is_file() for f in ('poses.csv','perception.csv','run_summary.json')):
        return dict(status='BLOCKED',lane=lane,reason='missing run evidence')
    run=json.loads((root/'run_summary.json').read_text())
    control=list(csv.DictReader((root/'perception.csv').open()))
    if not control:return dict(status='FAIL',lane=lane,reason='no processed frames')
    modes={};mode_switches=0;previous_mode=None
    for row in control:
        mode=row.get('control_mode','')
        modes[mode]=modes.get(mode,0)+1
        if previous_mode is not None and mode!=previous_mode:mode_switches+=1
        previous_mode=mode
    lo=int(control[0]['stamp_ns']);hi=int(control[-1]['stamp_ns'])
    rows=[p for p in csv.DictReader((root/'poses.csv').open()) if lo<=int(p['stamp_ns'])<=hi]
    if len(rows)<2:return dict(status='BLOCKED',lane=lane,reason='no timestamp-aligned poses')
    travel=distance=max_error=max_step=max_gap=0.;prev=None;last=None;start=None
    first_stamp=int(rows[0]['stamp_ns']);last_stamp=first_stamp
    first_lap_seconds=first_lap_distance=None
    straight_speeds=[];corner_speeds=[]
    transition_errors={'entry':[],'exit':[]};transition_headings={'entry':[],'exit':[]}
    straight_errors=[];heading_errors=[];crossings=0;last_side=0;straight_distance=0.;prev_straight=False
    for p in rows:
        x,y=float(p['x']),float(p['y']);ts=int(p['stamp_ns'])
        if not math.isfinite(x+y):return dict(status='FAIL',lane=lane,reason='nonfinite pose')
        q=progress(x,y,r,length)%lap
        is_straight=abs(x)<half-1.
        # Pose-only transition windows: 1 m of straight immediately before/after each tangent.
        zone=None
        if half-1.<=abs(x)<=half:
            zone='entry' if (x>0)==(y<0) else 'exit'
            transition_errors[zone].append(abs(abs(y)-r))
            if all(p.get(k) not in (None,'') for k in ('qx','qy','qz','qw')):
                qx,qy,qz,qw=(float(p[k]) for k in ('qx','qy','qz','qw'))
                yaw=math.atan2(2*(qw*qz+qx*qy),1-2*(qy*qy+qz*qz));goal=0. if y<0 else math.pi
                transition_headings[zone].append(abs(math.degrees(math.atan2(math.sin(yaw-goal),math.cos(yaw-goal)))))
        if is_straight:
            signed=y+r if y<0 else r-y
            straight_errors.append(signed)
            if all(p.get(k) not in (None,'') for k in ('qx','qy','qz','qw')):
                qx,qy,qz,qw=(float(p[k]) for k in ('qx','qy','qz','qw'))
                yaw=math.atan2(2*(qw*qz+qx*qy),1-2*(qy*qy+qz*qz))
                goal=0. if y<0 else math.pi
                heading_errors.append(abs(math.degrees(math.atan2(math.sin(yaw-goal),math.cos(yaw-goal)))))
            side=1 if signed>.01 else (-1 if signed<-.01 else 0)
            if not prev_straight:last_side=0
            if side:
                if last_side and side!=last_side:crossings+=1
                last_side=side
        else:last_side=0
        if prev is not None:
            dt=(ts-last_stamp)/1e9
            if dt<=0:return dict(status='FAIL',lane=lane,reason='nonmonotonic pose time')
            dq=(q-prev+lap/2)%lap-lap/2
            step=math.hypot(x-last[0],y-last[1])
            if first_lap_seconds is None and travel<lap<=travel+dq:
                fraction=(lap-travel)/dq
                first_lap_seconds=(last_stamp-first_stamp)/1e9+dt*fraction
                first_lap_distance=distance+step*fraction
            mid_x=(x+last[0])/2
            if abs(mid_x)<half-1.:straight_speeds.append(step/dt*3.6)
            elif abs(mid_x)>half+.15:corner_speeds.append(step/dt*3.6)
            if is_straight and prev_straight:straight_distance+=step
            travel+=dq;distance+=step
            max_step=max(max_step,step);max_gap=max(max_gap,dt)
        else:start=(x,y)
        prev=q;last=(x,y);last_stamp=ts;prev_straight=is_straight
        max_error=max(max_error,abs(math.hypot(max(abs(x)-half,0),y)-r))
    duration=(last_stamp-first_stamp)/1e9
    target=run.get('target_speed_kmh')
    actual=first_lap_distance/first_lap_seconds*3.6 if first_lap_seconds else None
    adaptive=target is not None and target>8.
    stage67=run.get('profile') in ('stage67','stage68','stage69','stage70','stage71','stage72')
    accuracy=run.get('profile') in ('accuracy','stage66','stage60_baseline','stage67','stage68','stage69','stage70','stage71','stage72')
    required_laps=3 if adaptive or accuracy else 1
    error_limit=.08 if accuracy else (.125 if adaptive else .225)
    def stats(values):
        if not values:return None
        a=sorted(values)
        return dict(samples=len(a),mean_kmh=sum(a)/len(a),peak_kmh=a[-1],p95_kmh=a[int(.95*(len(a)-1))])
    straight=stats(straight_speeds);corner=stats(corner_speeds)
    abs_errors=sorted(map(abs,straight_errors))
    heading_errors.sort()
    precision=dict(straight_samples=len(abs_errors),straight_max_m=max(abs_errors) if abs_errors else None,
        straight_rms_m=math.sqrt(sum(e*e for e in abs_errors)/len(abs_errors)) if abs_errors else None,
        straight_p95_m=abs_errors[int(.95*(len(abs_errors)-1))] if abs_errors else None,
        straight_heading_p95_deg=heading_errors[int(.95*(len(heading_errors)-1))] if heading_errors else None,
        straight_distance_m=straight_distance,center_crossings=crossings,
        crossings_per_10m=crossings*10/straight_distance if straight_distance>0 else None)
    precision_ok=bool(abs_errors and len(heading_errors)==len(abs_errors) and straight_distance>10 and
        precision['straight_max_m']<=.05 and precision['straight_rms_m']<=.02 and
        precision['straight_heading_p95_deg']<=3. and precision['crossings_per_10m']<=2.)
    transition={}
    for zone,errs in transition_errors.items():
        angles=sorted(transition_headings[zone])
        transition[zone]=dict(samples=len(errs),max_error_m=max(errs) if errs else None,
            rms_error_m=math.sqrt(sum(x*x for x in errs)/len(errs)) if errs else None,
            heading_p95_deg=angles[int(.95*(len(angles)-1))] if angles else None)
    corner_reference=min(7.,3.6*math.sqrt(r*(2. if r<=.55 else (2.+(r-.55)*.5/.40 if r<=.95 else 2.5+min(r-.95,.45)*.2/.45)))) if stage67 else None
    corner_threshold=corner_reference+.5 if stage67 else 6.5
    straight_threshold=10. if run.get('profile') in ('stage69','stage70','stage71','stage72') else 9.
    speed_status=('PASS' if straight and corner and straight['p95_kmh']>=straight_threshold and corner['p95_kmh']<=corner_threshold else 'FAIL') if adaptive else 'NOT_REQUIRED'
    # Same lane deviation and jump bounds as stage58; additionally reject
    # insufficient sampling or a start on the wrong lane.
    geometry_ok=(first_lap_seconds is not None and travel>=required_laps*lap and max_error<=error_limit
        and max_step<=.20 and max_gap<=.25 and math.hypot(start[0],start[1]+r)<=.225
        and run.get('end')=='TIME_LIMIT')
    ros_evidence=None
    if run.get('profile')=='stage72':
        p=root/'ros_guard.csv'
        guard=list(csv.DictReader(p.open())) if p.is_file() else []
        accepted=[g for g in guard if g['event']=='ACCEPTED' and float(g['speed_mps'])>0.]
        stamps=[int(g['stamp_ns']) for g in accepted]
        ros_evidence=dict(accepted_moving_pairs=len(accepted),strictly_increasing=all(b>a for a,b in zip(stamps,stamps[1:])),watchdog_stops=sum(g['event']=='WATCHDOG' for g in guard),transport=run.get('transport'),backend=run.get('compute_backend'))
        geometry_ok=geometry_ok and bool(accepted) and ros_evidence['strictly_increasing'] and run.get('transport')=='ros2'
    status='PASS' if geometry_ok and (not accuracy or precision_ok) else 'FAIL'
    return dict(status=status,geometry_status='PASS' if geometry_ok else 'FAIL',profile=run.get('profile','legacy'),precision=precision,ros_evidence=ros_evidence,transition_precision=transition,control_modes=modes,control_mode_switches=mode_switches,precision_status=('PASS' if precision_ok else 'FAIL') if accuracy else 'NOT_REQUIRED',lane=lane,radius_m=r,straight_length_m=length,pose_samples=len(rows),
        target_speed_kmh=target,actual_first_lap_mean_kmh=actual,
        required_laps=required_laps,lane_error_limit_m=error_limit,straight_speed=straight,corner_speed=corner,straight_p95_target_kmh=straight_threshold if adaptive else None,corner_reference_kmh=corner_reference,corner_p95_limit_kmh=corner_threshold if adaptive else None,speed_status=speed_status,
        actual_trial_mean_kmh=distance/duration*3.6,first_lap_seconds=first_lap_seconds,
        progress_m=travel,lap_target_m=lap,completed_laps=max(0,int(travel/lap)),
        path_distance_m=distance,max_center_error_m=max_error,max_pose_step_m=max_step,
        max_pose_gap_s=max_gap,start_xy=start,end_xy=last,termination=run.get('end'),error=run.get('error'),
        processed_frames=run.get('processed'),tracking_frames=run.get('tracking'),
        criterion=f'{required_laps} forward laps, lane center error <= {error_limit}m, pose step <= .20m, gap <= .25s, time-limit termination',
        accuracy_note='Accuracy profile: 3 laps, global error <=8cm; straight max <=5cm, RMS <=2cm, heading p95 <=3deg, deadband center crossings <=2 per 10m; speed diagnostic only.' if accuracy else None,
        speed_note=f'Stage67/68/69/70/71: diagnostic straight p95 >={straight_threshold} and corner p95 <= radius-specific theoretical reference +0.5 km/h; not a geometry PASS criterion.' if stage67 else '10 profile: independent p95 straight >=9 and corner <=6.5 km/h (provisional tolerances); not a lane geometry PASS criterion. Pose-based speed and center error do not prove footprint clearance.')
if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('root',type=Path);a=p.parse_args()
    report=evaluate(a.root);(a.root/'lap_evaluation.json').write_text(json.dumps(report,indent=2));print(json.dumps(report,indent=2))
