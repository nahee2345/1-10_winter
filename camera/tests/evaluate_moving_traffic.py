"""Moving-target independent evidence; never feeds ego control."""
import csv,json,math,sys
from pathlib import Path
import numpy as np

def separation(x,y,h,tx,ty,th,front,rear,half):
    u=np.array([math.cos(h),math.sin(h)]);v=np.array([-u[1],u[0]])
    a=np.array([math.cos(th),math.sin(th)]);b=np.array([-a[1],a[0]])
    d=np.array([tx,ty])+a*(front-rear)/2-np.array([x,y])-u*.1285
    # Largest SAT axis gap is a conservative lower bound on rectangle distance.
    return max(abs(d@axis)-(.2485*abs(u@axis)+.0945*abs(v@axis)
                +(front+rear)/2*abs(a@axis)+half*abs(b@axis))
               for axis in (u,v,a,b))

def lap_progress(station,length):
    a=np.asarray(station,float)
    if len(a)<2 or not np.isfinite(a).all() or not math.isfinite(length) or length<=0:return np.zeros(len(a))
    return np.r_[0.,np.cumsum((np.diff(a)+length/2)%length-length/2)]

def measured_pace(times,progress):
    """Independent road-station pace including all stops, in simulation time.
    Extremes are rolling 0.5 s signed station speed, not motor/axle velocity.
    """
    t=np.asarray(times,float);s=np.asarray(progress,float)
    if len(t)<2 or t.shape!=s.shape or not np.isfinite(t).all() or not np.isfinite(s).all() or np.any(np.diff(t)<=0):
        return {}
    dt=float(t[-1]-t[0])
    avg=3.6*float(s[-1]-s[0])/dt
    result=dict(measured_average_kmh=avg,measured_elapsed_sim_s=dt)
    if dt>=.5 and np.max(np.diff(t))<=.25:
        end=t[t>=t[0]+.5]
        speeds=3.6*(np.interp(end,t,s)-np.interp(end-.5,t,s))/.5
        result.update(measured_min_rolling_kmh=float(speeds.min()),measured_max_rolling_kmh=float(speeds.max()),speed_window_s=.5)
    return result

def forward_pass_events(delta,alongside,threshold=.7):
    """An initially rearward target must first get ahead, then be passed.
    Require observed side-by-side geometry between positive and negative
    relative progress, not merely a wrapped station or a pre-existing lead.
    """
    armed=False;side=False;events=0;ever_ahead=False
    for d,near in zip(delta,alongside):
        if d>=threshold:
            armed=True;side=False;ever_ahead=True
        elif armed:
            side=side or bool(near)
            if d<=-threshold:
                events+=int(side);armed=False;side=False
    return events,ever_ahead

def fleet_forward_pass_events(delta,dx,dy,heading,times,lap):
    """Count locally observed ahead -> alongside -> behind encounters.

    Wrap only relative road station, then require actual nearby, aligned
    geometry at every step; a lap seam, initial rearward target, or a gap
    in evidence cannot manufacture a pass. Offline evaluation only.
    """
    d,x,y,h,t=(np.asarray(a,float) for a in (delta,dx,dy,heading,times))
    if (d.ndim!=1 or not len(d) or any(a.shape!=d.shape for a in (x,y,h,t))
            or not math.isfinite(lap) or lap<=12. or not np.isfinite(np.column_stack((d,x,y,h,t))).all()
            or np.any(np.diff(t)<=0.)):
        return 0,False,False
    d=(d+lap/2)%lap-lap/2
    local=(np.abs(d)<=6.)&(np.hypot(x,y)<=6.)&(np.cos(h)>.85)
    side=(np.abs(d)<=.65)&(np.abs(x)<=.70)&(np.abs(y)>=.25)&(np.abs(y)<=1.2)
    armed=False;alongside=False;count=0;ever_ahead=False
    for i in range(len(d)):
        if i and t[i]-t[i-1]>.25:armed=False;alongside=False
        if not local[i]:armed=False;alongside=False;continue
        if d[i]>=.7 and x[i]>.35:
            armed=True;alongside=False;ever_ahead=True
        elif armed:
            alongside=alongside or bool(side[i])
            if d[i]<=-.7 and x[i]<-.35:
                count+=int(alongside);armed=False;alongside=False
    return count,ever_ahead,bool(np.any(np.hypot(x,y)<=2.))

def fleet_performance_metrics(results,run,endurance_ok,completed_laps):
    """Keep endurance PASS separate from pace, return and real-time goals."""
    first=results[0] if results else {}
    pace={k:v for k,v in first.items() if k.startswith('measured_') or k=='speed_window_s'}
    average=pace.get('measured_average_kmh')
    elapsed=pace.get('measured_elapsed_sim_s')
    target=run.get('pace_target_kmh')
    target=6. if target is None else float(target)
    coverage=bool(results) and all(r.get('aligned_pose_coverage') for r in results)
    pace_status=('PASS' if average>=target else 'FAIL') if coverage and isinstance(average,(int,float)) and math.isfinite(average) else 'UNVERIFIED'
    input_status=run.get('input_fps_status','UNVERIFIED')
    output_status=run.get('fps_status','UNVERIFIED')
    independent=('PASS' if endurance_ok else 'FAIL',pace_status,input_status,output_status)
    goal_status='FAIL' if 'FAIL' in independent else 'PASS' if all(q=='PASS' for q in independent) else 'UNVERIFIED'
    return dict(endurance_status=independent[0],pace_target_kmh=target,pace_status=pace_status,
                performance_goal_status=goal_status,pace_status_scope='independent improvement goal; does not redefine endurance status',
                pace_evidence_target=first.get('target_name'),
                measured_average_lap_s=elapsed/completed_laps if endurance_ok and completed_laps>0 and isinstance(elapsed,(int,float)) else None,
                input_fps_wall=run.get('input_fps_wall'),input_fps_status=input_status,
                output_fps_wall=run.get('output_fps_wall'),output_fps_status=output_status,
                return_control_status='DISABLED_MULTI_TARGET' if run.get('return_progress_source')=='DISABLED_MULTI_TARGET' else 'UNVERIFIED',
                **pace)

def evaluate_target(root,target_name=None):
    required=('traffic_fixture.json','traffic_truth.csv','run_summary.json','poses.csv','perception.csv')
    if not all((root/f).is_file() for f in required):return dict(status='BLOCKED',reason='missing moving target evidence')
    fixture=json.loads((root/'traffic_fixture.json').read_text());run=json.loads((root/'run_summary.json').read_text())
    if fixture.get('target_static') is not False:return dict(status='FAIL',reason='target not configured to move')
    name=target_name or fixture['target_name']
    with (root/'traffic_truth.csv').open() as f:t=[r for r in csv.DictReader(f) if r['name']==name]
    with (root/'poses.csv').open() as f:p=list(csv.DictReader(f))
    with (root/'perception.csv').open() as f:cmd=list(csv.DictReader(f))
    if len(t)<2 or len(p)<2 or len(cmd)<2:return dict(status='BLOCKED',reason='insufficient moving evidence')
    ts=np.array([float(r['sim_s']) for r in t])
    x=np.array([float(r['x']) for r in t]);y=np.array([float(r['y']) for r in t])
    h=np.unwrap([float(r['yaw_rad']) for r in t])
    if not np.isfinite(np.column_stack((ts,x,y,h))).all() or np.any(np.diff(ts)<=0):
        return dict(status='FAIL',reason='invalid target truth')
    begin,end=int(cmd[0]['stamp_ns'])/1e9,int(cmd[-1]['stamp_ns'])/1e9
    gaps=[];longitudinal=[];times=[];relative=[];ego_xy=[];target_xy=[];ego_yaw=[];target_yaw=[]
    front,rear,half=(float(fixture[k]) for k in ('front_extent_m','rear_extent_m','half_width_m'))
    for r in p:
        s=int(r['stamp_ns'])/1e9
        if not max(begin,ts[0])<=s<=min(end,ts[-1]):continue
        ex,ey=float(r['x']),float(r['y'])
        qx,qy,qz,qw=(float(r[k]) for k in ('qx','qy','qz','qw'))
        eh=math.atan2(2*(qw*qz+qx*qy),1-2*(qy*qy+qz*qz))
        tx,ty,th=np.interp(s,ts,x),np.interp(s,ts,y),np.interp(s,ts,h)
        gaps.append(separation(ex,ey,eh,tx,ty,th,front,rear,half));times.append(s)
        ego_xy.append((ex,ey));target_xy.append((tx,ty));ego_yaw.append(eh);target_yaw.append(th)
        if math.cos(eh-th)>.85 and math.hypot(tx-ex,ty-ey)<6:
            longitudinal.append((tx-ex)*math.cos(th)+(ty-ey)*math.sin(th))
            relative.append((s,longitudinal[-1],-(tx-ex)*math.sin(th)+(ty-ey)*math.cos(th),math.atan2(math.sin(eh-th),math.cos(eh-th)),ex,ey))
    if len(gaps)<2 or not np.isfinite(gaps).all():return dict(status='BLOCKED',reason='missing aligned finite ego poses')
    distance=float(np.hypot(np.diff(x),np.diff(y)).sum())
    required_laps=int(run.get('required_laps',2) or 0)
    lap_verified=False;completed_laps=0;progress_m=None;lap_length=None;pace={}
    track=root/'road_center_reference.csv'
    if track.is_file():
        from evaluate_track100m import Reference
        ref=Reference(np.loadtxt(track,delimiter=',',skiprows=1));lap_length=ref.lap
        station=ref.project(ego_xy)[0];progress=lap_progress(station,ref.lap)
        pace=measured_pace(times,progress)
        progress_m=float(progress[-1]);steps=np.linalg.norm(np.diff(ego_xy,axis=0),axis=1)
        lap_verified=bool(run.get('end')==('TEN_LAPS' if required_laps==10 else 'TWO_LAPS') and run.get('supervisor_progress_m',0)>=required_laps*ref.lap-1e-6 and progress_m>=required_laps*ref.lap-.20 and steps.max()<=.20)
        completed_laps=required_laps if lap_verified else max(0,int(progress_m/ref.lap))
    encounter_profile=fixture.get('encounter_profile')=='close_front_and_fast_rear_v1'
    pass_events=0;ever_ahead=False;encountered=False
    fleet_pass_measured=False
    passed=any(z<-.7 for z in longitudinal[1:]) and longitudinal[0]>.7 if longitudinal else False
    # Independently verify return to the moving target's original guide after passing.
    # Require a sustained aligned relative pose, not the controller's state alone.
    returned=False;passed_at=None;return_since=None
    changed=False;change_since=None;change_pose=None;change_duration=0.;prev_s=None;change_side=0;return_pose=None;prev_return=None
    # For a long trial, reject unrelated passes across the closed-loop seam.
    if track.is_file():
        tp=lap_progress(ref.project(target_xy)[0],ref.lap)
        initial=(ref.project(target_xy[:1])[0][0]-station[0]+ref.lap/2)%ref.lap-ref.lap/2 if encounter_profile or fixture.get('target_count',1)==1 else (ref.project(target_xy[:1])[0][0]-station[0])%ref.lap
        delta_station=initial+tp-progress
        passed=bool(initial>.7 and np.any(delta_station<-.7))
        if encounter_profile:
            diff=np.asarray(target_xy)-np.asarray(ego_xy)
            th=np.asarray(target_yaw);eh=np.asarray(ego_yaw)
            dx=diff[:,0]*np.cos(th)+diff[:,1]*np.sin(th)
            dy=-diff[:,0]*np.sin(th)+diff[:,1]*np.cos(th)
            alongside=(np.abs(delta_station)<=.65)&(np.abs(dx)<=.70)&(np.abs(dy)>=.25)&(np.abs(dy)<=1.2)&(np.cos(eh-th)>.85)
            pass_events,ever_ahead=forward_pass_events(delta_station,alongside)
            encountered=bool(np.any(np.linalg.norm(diff,axis=1)<=2.))
            passed=pass_events>0
        elif fixture.get('target_count')==10:
            diff=np.asarray(target_xy)-np.asarray(ego_xy)
            th=np.asarray(target_yaw);eh=np.asarray(ego_yaw)
            dx=diff[:,0]*np.cos(th)+diff[:,1]*np.sin(th)
            dy=-diff[:,0]*np.sin(th)+diff[:,1]*np.cos(th)
            pass_events,ever_ahead,encountered=fleet_forward_pass_events(delta_station,dx,dy,eh-th,times,ref.lap)
            fleet_pass_measured=True
        station_by_time=dict(zip(times,station));delta_by_time=dict(zip(times,delta_station))
        meta=json.loads((root/'mount.json').read_text()) if (root/'mount.json').is_file() else {}
        transitions=meta.get('track',{}).get('transitions_m',[])
        bounds=np.loadtxt(root/'variable_reference.csv',delimiter=',',skiprows=1) if (root/'variable_reference.csv').is_file() else None
    else:station_by_time={};delta_by_time={};transitions=[];bounds=None
    for s,dx,dy,heading,ex,ey in relative:
        # Independent straight-road lateral displacement and heading gate.
        # Do not count stopped, isolated samples or a sign flip as completion.
        contiguous=prev_s is None or s-prev_s<=.15
        side=1 if dy>0 else -1
        station_here=station_by_time.get(s)
        parallel=True
        if station_here is not None:
            parallel=not any(a-.5<=station_here<=b+.5 for a,b in transitions)
            if bounds is not None:
                width=np.interp(station_here,ref.s,np.r_[bounds[:,3]-bounds[:,2],bounds[0,3]-bounds[0,2]])
                parallel=parallel and width>=.80
        if parallel and .32<=abs(dy)<=.58 and abs(heading)<=.075 and contiguous:
            if change_since is None or change_side!=side:change_since=s;change_pose=(ex,ey);change_side=side
            change_duration=max(change_duration,s-change_since)
            if s-change_since>=.35 and math.hypot(ex-change_pose[0],ey-change_pose[1])>=.10:changed=True
        else:change_since=None;change_pose=None
        prev_s=s
        longitudinal_ok=dx<-.7 and (not delta_by_time or delta_by_time[s]<-.7)
        if changed and longitudinal_ok and passed_at is None:passed_at=s
        if passed_at is not None and longitudinal_ok and parallel and abs(dy)<=.09 and abs(heading)<=.075:
            if return_since is None or prev_return is None or s-prev_return>.15:return_since=s;return_pose=(ex,ey)
            prev_return=s
            if s-return_since>=.35 and math.hypot(ex-return_pose[0],ey-return_pose[1])>=.10:returned=True
        else:return_since=None;prev_return=None
    coverage=times[0]-begin<=.25 and end-times[-1]<=.25 and max(np.diff(times))<=.25 and max(np.diff(ts))<=.25
    safe=min(gaps)>=.10
    # Retain the worst aligned geometry and nearby commands for offline diagnosis.
    j=int(np.argmin(gaps));t_min=times[j]
    detail=dict(sim_s=t_min,clearance_lower_bound_m=float(gaps[j]),rectangle_overlap=bool(gaps[j]<0.),
                ego_xy=list(ego_xy[j]),target_xy=list(target_xy[j]),ego_yaw_rad=ego_yaw[j],target_yaw_rad=target_yaw[j],
                road_station_m=float(station[j]) if track.is_file() else None,
                commands=[{k:r.get(k) for k in ('sequence','stamp_ns','state','speed','yaw_rate','branch_reason','merge_reseed_reason','overtake_phase','overtake_reason','lidar_reason','lidar_age_ms','pre_lidar_speed_mps')} for r in cmd if abs(int(r['stamp_ns'])/1e9-t_min)<=.5])
    (root/('minimum_clearance_diagnostic.json' if target_name is None else f'minimum_clearance_{name}.json')).write_text(json.dumps(detail,indent=2))
    # No PASS without actual overtaking and independently confirmed safety.
    required_two=required_laps in (2,10)
    termination_ok=lap_verified if required_two else run.get('end')=='TIME_LIMIT'
    ok=bool(coverage and safe and distance>1 and passed and termination_ok
            and not run.get('error') and run.get('lidar_scan_status')=='PASS'
            and changed and run.get('experimental_lane_change_completed',0)>0
            and returned and run.get('experimental_return_completed',0)>0
            and run.get('lidar_lane_change_allowed') and run.get('min_yellow_clearance_m',0)>0)
    fleet_fields={}
    if fixture.get('target_count')==10:
        per_target_ok=bool(coverage and safe and distance>1 and lap_verified and not run.get('error')
                           and run.get('lidar_scan_status')=='PASS' and run.get('min_yellow_clearance_m',0)>0)
        fleet_fields=dict(status_scope='legacy strict single-target completion, overtaking and return; not fleet endurance',
                          target_endurance_status='PASS' if per_target_ok else 'FAIL',
                          pass_events_scope='local ahead/alongside/behind encounters; independent of legacy station-pass flag',
                          pass_events_measured=fleet_pass_measured,
                          observed_forward_pass_status='PASS' if fleet_pass_measured and pass_events>0 and safe and coverage else 'UNVERIFIED',
                          actual_overtake_status_scope='legacy station progress and lateral-alignment gate',
                          actual_return_status_scope='alignment relative to target guide; not proof of ego original-guide return',
                          ego_original_guide_return_status='UNVERIFIED')
    return dict(status='PASS' if ok else 'FAIL',target_name=name,target_static=False,target_distance_m=distance,
        minimum_sampled_clearance_lower_bound_m=float(min(gaps)),required_safety_gap_m=.10,
        clearance_status='PASS' if safe and coverage else 'FAIL',aligned_pose_coverage=bool(coverage),
        required_laps=required_laps if required_two else None,completed_laps=completed_laps,lap_progress_m=progress_m,lap_length_m=lap_length,
        two_lap_status='PASS' if lap_verified else 'FAIL' if required_two else 'NOT_REQUIRED',
        passed_target=bool(passed),pass_events=pass_events,target_ever_ahead=ever_ahead,close_encounter=encountered,actual_lane_change_status='PASS' if changed else 'FAIL',
        lane_change_aligned_duration_s=change_duration,returned_to_original_guide=bool(returned),
        actual_return_status='PASS' if returned and safe and coverage else 'UNVERIFIED',actual_overtake_status='PASS' if passed and (encounter_profile or changed) and safe and coverage else 'UNVERIFIED',
        lane_change_allowed=bool(run.get('lidar_lane_change_allowed')),termination=run.get('end'),
        scope='scripted moving envelope; sampled geometry only, no continuous-time certification',**pace,**fleet_fields)

def fleet_evidence(root,names):
    """Check sampled target-target clearance and actual independent LiDAR data."""
    import itertools
    required=(root/'traffic_truth.csv',root/'traffic_truth.csv.lidar.csv')
    if not all(p.is_file() for p in required):return dict(status='BLOCKED',reason='missing fleet evidence')
    groups={}
    with required[0].open() as f:
        for r in csv.DictReader(f):
            groups.setdefault(float(r['sim_s']),{})[r['name']]=r
    lidar={n:[] for n in names}
    with required[1].open() as f:
        for r in csv.DictReader(f):
            if r['name'] in lidar:lidar[r['name']].append(r)
    minimum=float('inf')
    complete=bool(groups) and all(set(g)==set(names) for g in groups.values())
    for g in groups.values():
        for a,b in itertools.combinations(g.values(),2):
            ax,ay,ah=(float(a[k]) for k in ('x','y','yaw_rad'))
            bx,by,bh=(float(b[k]) for k in ('x','y','yaw_rad'))
            u=np.array([math.cos(ah),math.sin(ah)]);v=np.array([-u[1],u[0]])
            p=np.array([math.cos(bh),math.sin(bh)]);q=np.array([-p[1],p[0]])
            d=np.array([bx-ax,by-ay])+.1285*(p-u)
            gap=max(abs(d@axis)-(.25*(abs(u@axis)+abs(p@axis))+.125*(abs(v@axis)+abs(q@axis))) for axis in (u,v,p,q))
            minimum=min(minimum,gap)
    details={}
    for n,rows in lidar.items():
        valid=[r for r in rows if r['scan_valid']=='1']
        slowed=[r for r in valid if float(r['lidar_cap_mps'])<float(r['nominal_mps'])-1e-4]
        details[n]=dict(samples=len(rows),valid_samples=len(valid),lidar_slow_samples=len(slowed),
            scan_valid_fraction=len(valid)/max(1,len(rows)),
            moved=any(float(r['actual_mps'])>.05 for r in valid),
            invalid_scan_stopped=all(float(r['actual_mps'])<=1e-6 for r in rows if r['scan_valid']=='0'))
    healthy=all(d['scan_valid_fraction']>=.90 and d['moved'] and d['invalid_scan_stopped'] for d in details.values())
    return dict(status='PASS' if complete and healthy and minimum>=0. and len(groups)>1 else 'FAIL',
        sampled_target_pair_min_clearance_m=minimum if math.isfinite(minimum) else None,
        complete_samples=complete,all_target_lidars_healthy=healthy,per_target=details)

def fleet_overtake_evidence(root,names):
    path=root/'traffic_truth.csv.overtake.csv'
    if not path.is_file():return dict(status='MISSING')
    last={}
    with path.open() as f:
        for r in csv.DictReader(f):
            if r['name'] in names:last[r['name']]=r
    if set(last)!=set(names):return dict(status='INCOMPLETE')
    details={n:{k:int(r[k]) for k in ('changes','returns','passes')} for n,r in last.items()}
    return dict(status='RECORDED',lane_changes=sum(r['changes'] for r in details.values()),
        returns=sum(r['returns'] for r in details.values()),station_passes=sum(r['passes'] for r in details.values()),
        per_target=details)

def evaluate(root):
    p=root/'traffic_fixture.json'
    if not p.is_file():return dict(status='BLOCKED',reason='missing moving target fixture')
    fixture=json.loads(p.read_text())
    count=fixture.get('target_count',1)
    if count==1:return evaluate_target(root)
    names=[t['name'] for t in fixture.get('targets',[])]
    if count not in (2,3,10) or names!=[f'traffic_{i}' for i in range(1,count+1)]:
        return dict(status='BLOCKED',reason='invalid target manifest')
    results=[evaluate_target(root,n) for n in names]
    run=json.loads((root/'run_summary.json').read_text())
    completed=all(r.get('two_lap_status')=='PASS' for r in results)
    safe=all(r.get('clearance_status')=='PASS' for r in results)
    moving=all(r.get('target_distance_m',0)>1 for r in results)
    all_passed=all(r.get('actual_overtake_status')=='PASS' for r in results)
    ok=bool(completed and safe and moving and all_passed and run.get('lidar_scan_status')=='PASS'
            and not run.get('error') and run.get('min_yellow_clearance_m',0)>0)
    if count==10:
        fleet=fleet_evidence(root,names)
        maneuvers=fleet_overtake_evidence(root,names) if fixture.get('fleet_overtake') else dict(status='DISABLED')
        ok=bool(completed and safe and moving and fleet['status']=='PASS'
                and run.get('lidar_scan_status')=='PASS' and not run.get('error')
                and run.get('min_yellow_clearance_m',0)>0)
        laps=min(r.get('completed_laps',0) for r in results)
        metrics=fleet_performance_metrics(results,run,ok,laps)
        gaps=[r['minimum_sampled_clearance_lower_bound_m'] for r in results if 'minimum_sampled_clearance_lower_bound_m' in r]
        return dict(status='PASS' if ok else 'FAIL',target_count=count,required_laps=run.get('required_laps',2),scope='ten-target lidar-follow/overtake endurance; sampled clearance, not continuous certification',
            completed_laps=laps,clearance_status='PASS' if safe else 'FAIL',
            minimum_sampled_clearance_lower_bound_m=min(gaps) if gaps else None,
            legacy_overtake_pass_targets=[r.get('target_name') for r in results if r.get('actual_overtake_status')=='PASS'],
            observed_forward_pass_targets=[r.get('target_name') for r in results if r.get('observed_forward_pass_status')=='PASS'],
            observed_forward_pass_events=sum(r.get('pass_events',0) for r in results),
            ego_original_guide_return_status='UNVERIFIED',
            target_results=results,fleet=fleet,npc_maneuvers=maneuvers,all_targets_overtaken=all_passed,termination=run.get('end'),**metrics)
    pace={k:v for k,v in results[0].items() if k.startswith('measured_') or k=='speed_window_s'}
    target=run.get('pace_target_kmh')
    pace_ok=bool(completed and all(r.get('aligned_pose_coverage') for r in results) and pace.get('measured_average_kmh',0.)>=target) if target is not None else None
    if target is not None:ok=ok and pace_ok
    gaps=[r['minimum_sampled_clearance_lower_bound_m'] for r in results if 'minimum_sampled_clearance_lower_bound_m' in r]
    return dict(status='PASS' if ok else 'FAIL',scope='multi-target two-lap endurance and all-target passing; sampled ego-to-target clearance; intentional return not required',
        target_count=count,all_targets_overtaken=all_passed,required_laps=2,completed_laps=min(r.get('completed_laps',0) for r in results),
        two_lap_status='PASS' if completed else 'FAIL',clearance_status='PASS' if safe else 'FAIL',
        minimum_sampled_clearance_lower_bound_m=min(gaps) if gaps else None,required_safety_gap_m=.10,
        lidar_scan_status=run.get('lidar_scan_status'),fps_status=run.get('fps_status'),
        passed_targets=[r.get('target_name') for r in results if r.get('passed_target')],
        actual_overtake_targets=[r.get('target_name') for r in results if r.get('actual_overtake_status')=='PASS'],
        return_status='NOT_REQUIRED_MULTI_TARGET',termination=run.get('end'),target_results=results,
        pace_target_kmh=target,pace_status='PASS' if pace_ok else 'FAIL' if target is not None else 'NOT_REQUIRED',**pace)

if __name__=='__main__':
    root=Path(sys.argv[1]);r=evaluate(root)
    (root/'lap_evaluation.json').write_text(json.dumps(r,indent=2));print(json.dumps(r,indent=2))

