"""Offline lane-1 closed-loop evaluator; reference geometry is never control input."""
import argparse,csv,json,math
from pathlib import Path
import numpy as np
from scipy.spatial import cKDTree

class Reference:
    def __init__(self,points):
        self.p=np.asarray(points,float)
        self.d=np.roll(self.p,-1,axis=0)-self.p
        self.length=np.linalg.norm(self.d,axis=1)
        if len(self.p)<3 or not np.isfinite(self.p).all() or np.any(self.length<=0):raise ValueError('invalid reference')
        self.s=np.r_[0.,np.cumsum(self.length)]
        self.lap=float(self.s[-1]);self.tree=cKDTree(self.p)
    def project(self,xy):
        xy=np.asarray(xy,float);_,i=self.tree.query(xy)
        ix=(i[:,None]+np.arange(-3,3)[None,:])%len(self.p)
        d=self.d[ix];a=self.p[ix];t=np.clip(np.sum((xy[:,None,:]-a)*d,axis=2)/self.length[ix]**2,0,1)
        diff=xy[:,None,:]-a-t[:,:,None]*d
        k=np.argmin(np.sum(diff**2,axis=2),axis=1);j=np.arange(len(xy));seg=ix[j,k]
        err=np.linalg.norm(diff[j,k],axis=1);s=(self.s[seg]+t[j,k]*self.length[seg])%self.lap
        # Signed lateral error and heading from the selected reference segment.
        tangent=self.d[seg]/self.length[seg,None]
        signed=tangent[:,0]*diff[j,k,1]-tangent[:,1]*diff[j,k,0]
        heading=np.arctan2(tangent[:,1],tangent[:,0])
        return s,err,signed,heading,seg

def stats(v):
    v=np.asarray(v,float)
    return dict(samples=len(v),mean_kmh=float(v.mean()),peak_kmh=float(v.max()),p95_kmh=float(np.percentile(v,95))) if len(v) else None

def evaluate(root):
    required=('mount.json','lane_reference.csv','poses.csv','perception.csv','run_summary.json')
    if not all((root/f).is_file() for f in required):return dict(status='BLOCKED',reason='missing evidence')
    meta=json.loads((root/'mount.json').read_text());run=json.loads((root/'run_summary.json').read_text())
    if meta['track']['name']!='track_3lane_100m' or meta['lane']!=1:raise ValueError('wrong track or lane')
    lighting=meta['track']['lighting']
    if lighting not in ('normal','bright','dark','mixed'):raise ValueError('invalid lighting metadata')
    variable=meta['track'].get('model')=='track_variable_100m'
    ref=Reference(np.loadtxt(root/('road_center_reference.csv' if variable else 'lane_reference.csv'),delimiter=',',skiprows=1))
    if variable:
        data=np.loadtxt(root/'variable_reference.csv',delimiter=',',skiprows=1)
        guides=[Reference(data[:,i:i+2]) for i in (4,6,8)]
    if abs(ref.lap-meta['track']['lap_length_m'])>1e-6:raise ValueError('reference length mismatch')
    frames=list(csv.DictReader((root/'perception.csv').open()))
    if not frames:return dict(status='FAIL',reason='no processed frames')
    lo,hi=int(frames[0]['stamp_ns']),int(frames[-1]['stamp_ns'])
    poses=[p for p in csv.DictReader((root/'poses.csv').open()) if lo<=int(p['stamp_ns'])<=hi]
    if len(poses)<2:return dict(status='BLOCKED',reason='insufficient aligned poses')
    xy=np.array([[float(p['x']),float(p['y'])] for p in poses])
    ts=np.array([int(p['stamp_ns']) for p in poses],dtype=np.int64)
    dt=np.diff(ts)/1e9
    if not np.isfinite(xy).all() or np.any(dt<=0):return dict(status='FAIL',reason='invalid pose sequence')
    s,e,signed,heading,seg=ref.project(xy)
    if variable:
        projections=[g.project(xy) for g in guides]
        choice=np.argmin(np.stack([p[1] for p in projections]),axis=0);j=np.arange(len(xy))
        e,signed,heading=[np.stack([p[k] for p in projections])[choice,j] for k in (1,2,3)]
        right_error=projections[0][1]
    ds=(np.diff(s)+ref.lap/2)%ref.lap-ref.lap/2
    progress=np.r_[0.,np.cumsum(ds)];steps=np.linalg.norm(np.diff(xy,axis=0),axis=1)
    speed=steps/dt*3.6
    # Straight portions only, excluding 1m around each curve. Use reference
    # heading change over +/- 1m, not an oval-specific x-coordinate test.
    left=np.searchsorted(ref.s,(s-1)%ref.lap,side='right')-1
    right=np.searchsorted(ref.s,(s+1)%ref.lap,side='right')-1
    theta=np.arctan2(ref.d[:,1],ref.d[:,0])
    turn=np.arctan2(np.sin(theta[right]-theta[left]),np.cos(theta[right]-theta[left]))
    # Also check intermediate headings so an S-turn cannot cancel to zero.
    h1=np.arctan2(np.sin(heading-theta[left]),np.cos(heading-theta[left]))
    h2=np.arctan2(np.sin(theta[right]-heading),np.cos(theta[right]-heading))
    straight=(np.abs(turn)<.002)&(np.abs(h1)<.002)&(np.abs(h2)<.002)
    if variable:
        # Exclude taper zones and a 1m approach/exit from strict straight gate.
        for a,b in meta['track']['transitions_m']:straight &= ~((s>=a-1)&(s<=b+1))
    yaw=np.array([math.atan2(2*(float(p['qw'])*float(p['qz'])+float(p['qx'])*float(p['qy'])),1-2*(float(p['qy'])**2+float(p['qz'])**2)) for p in poses])
    herr=np.abs(np.degrees(np.arctan2(np.sin(yaw-heading),np.cos(yaw-heading))))
    mask=straight[:-1]&straight[1:]
    straight_distance=float(steps[mask].sum())
    crosses=0;side=0
    for active,value in zip(straight,signed):
        if not active:side=0;continue
        cur=1 if value>.01 else -1 if value<-.01 else 0
        if cur:
            if side and side!=cur:crosses+=1
            side=cur
    precision=dict(straight_max_m=float(e[straight].max()) if straight.any() else None,
                   straight_rms_m=float(np.sqrt(np.mean(e[straight]**2))) if straight.any() else None,
                   straight_heading_p95_deg=float(np.percentile(herr[straight],95)) if straight.any() else None,
                   straight_distance_m=straight_distance,crossings_per_10m=crosses*10/straight_distance if straight_distance>0 else None)
    precision_ok=straight_distance>10 and precision['straight_max_m']<=.05 and precision['straight_rms_m']<=.02 and precision['straight_heading_p95_deg']<=3 and precision['crossings_per_10m']<=2
    hits=np.flatnonzero(progress>=ref.lap)
    first_lap_seconds=None
    if len(hits):
        j=int(hits[0]);fraction=(ref.lap-progress[j-1])/ds[j-1];first_lap_seconds=float((ts[j-1]-ts[0])/1e9+dt[j-1]*fraction)
    # Initial 100m-map qualification is one lap, not the oval's 3-lap gate.
    two=bool(run.get('two_lap_trial'));required_laps=2 if two else 1
    # Supervisor terminates between camera frames; use its recorded progress for
    # the 2-lap crossing, while retaining aligned pose evidence and precision.
    complete=(run.get('end')=='TWO_LAPS' and run.get('supervisor_progress_m',0)>=2*ref.lap-1e-6 and progress[-1]>=2*ref.lap-.20 and run.get('min_yellow_clearance_m',0)>0) if two else (progress[-1]>=ref.lap and run['end']=='TIME_LIMIT')
    geometry_ok=bool(complete and e.max()<=.08 and steps.max()<=.20 and dt.max()<=.25 and np.linalg.norm(xy[0]-np.asarray(meta['spawn_pose'][:2]))<=.225 )
    straight_speed=stats(speed[mask]);corner_speed=stats(speed[~mask])
    transitions={}
    if variable:
        for name,(a,b) in zip(('3_to_2','2_to_1','1_to_3'),meta['track']['transitions_m']):
            active=(s[:-1]>=a)&(s[:-1]<=b)
            if active.any():
                transitions[name]=dict(samples=int(active.sum()),elapsed_s=float(dt[active].sum()),
                    mean_kmh=float(steps[active].sum()/dt[active].sum()*3.6),
                    rms_error_m=float(np.sqrt(np.mean(e[:-1][active]**2))),max_error_m=float(e[:-1][active].max()))
            else:transitions[name]=None
    # Offline evidence only: locate error peaks and preceding camera commands.
    # Camera stamp is the observation time, not measured actuator application.
    frame_ts=np.array([int(f['stamp_ns']) for f in frames],dtype=np.int64)
    def peak(active):
        ix=np.flatnonzero(active)
        if not len(ix):return None
        j=int(ix[np.argmax(e[ix])]);end=int(np.searchsorted(frame_ts,ts[j],side='right'))
        begin=int(np.searchsorted(frame_ts,ts[j]-500_000_000,side='left'))
        keys=('sequence','stamp_ns','state','control_mode','mode_reason','fit_offset_m',
              'fit_heading_rad','speed','yaw_rate','command_curvature','straight_blend',
              'yellow_predicted_clearance_m','yellow_guard_reason','straight_error_cap_mps','straight_predicted_offset_m','branch_reason','merge_reseed_reason','pre_yellow_speed_mps')
        return dict(stamp_ns=int(ts[j]),track_station_m=float(s[j]),progress_m=float(progress[j]),
                    center_error_m=float(e[j]),signed_error_m=float(signed[j]),heading_error_deg=float(herr[j]),
                    preceding_camera_observations=[{k:f.get(k) for k in keys} for f in frames[begin:end]])
    peaks={'straight':peak(straight),'overall':peak(np.ones(len(e),dtype=bool))}
    if variable:
        for name,(a,b) in zip(('3_to_2','2_to_1','1_to_3'),meta['track']['transitions_m']):
            peaks[name]=peak((s>=a)&(s<=b))
    (root/'error_peak_diagnostics.json').write_text(json.dumps(peaks,indent=2))
    transition_controls={}
    if variable:
        from collections import Counter
        # Evaluation-only association of camera observation with nearest pose.
        # These are observed command states, not actuator execution timestamps.
        fi=np.clip(np.searchsorted(ts,frame_ts,side='right')-1,0,len(ts)-1)
        fs=s[fi]
        for name,(a,b) in zip(('3_to_2','2_to_1','1_to_3'),meta['track']['transitions_m']):
            ff=[f for f,station in zip(frames,fs) if a<=station<=b]
            transition_controls[name]=dict(frames=len(ff),
                states=dict(Counter(f.get('state','') for f in ff)),
                modes=dict(Counter(f.get('control_mode','') for f in ff)),
                branch_reasons=dict(Counter(f.get('branch_reason','') for f in ff)),
                reseed_reasons=dict(Counter(f.get('merge_reseed_reason','') for f in ff)),
                yellow_reasons=dict(Counter(f.get('yellow_guard_reason','') for f in ff)),
                yellow_reduced_frames=sum(float(f['pre_yellow_speed_mps'])>float(f['speed'])+1e-6 for f in ff if f.get('pre_yellow_speed_mps') not in (None,'')))
    (root/'transition_controls.json').write_text(json.dumps(transition_controls,indent=2))
    age=np.array([float(f['age_ms']) for f in frames]);processing=np.array([float(f['processing_ms']) for f in frames])
    return dict(status='PASS' if geometry_ok and precision_ok else 'FAIL',geometry_status='PASS' if geometry_ok else 'FAIL',precision_status='PASS' if precision_ok else 'FAIL',
        track='track_3lane_100m',lighting=lighting,lane=1,profile=run['profile'],required_laps=required_laps,
        lap_target_m=ref.lap,completed_laps=2 if two and complete else max(0,int(progress[-1]/ref.lap)),progress_m=float(progress[-1]),
        first_lap_seconds=first_lap_seconds,observed_trial_seconds=float(dt.sum()),first_lap_under_60s=first_lap_seconds<60 if first_lap_seconds is not None else False,two_lap_under_120s=bool(two and complete and dt.sum()<120),path_distance_m=float(steps.sum()),max_center_error_m=float(e.max()),
        map_sha=meta.get('map_sha'),hardware_sha=meta.get('hardware_sha'),vehicle_profile=meta.get('vehicle_profile','legacy'),lidar_enabled=meta.get('lidar_enabled',False),lidar_control_enabled=run.get('lidar_control_enabled',False),lidar_topic=meta.get('lidar_topic'),lidar_nominal_ground_height_m=meta.get('lidar_nominal_ground_height_m'),**{k:run.get(k) for k in ('lidar_scan_status','lidar_scan_frames','lidar_invalid_frames','lidar_scan_hz_sim','lidar_scan_hz_wall','lidar_max_sim_gap_ms','lidar_last_age_ms','lidar_control_mode','lidar_algorithm_sha','lidar_scan_updates','lidar_slowed_frames','lidar_stopped_frames','lidar_stale_frames','lidar_unknown_frames','lidar_lane_change_allowed','lidar_visibility_verified')},track_model=meta['track'].get('model','track_3lane_100m'),
        error_basis='nearest white guide; branch choice not constrained' if variable else 'fixed lane1 guide',
        mean_center_error_m=float(e.mean()),rms_center_error_m=float(np.sqrt(np.mean(e**2))),p95_center_error_m=float(np.percentile(e,95)),
        right_guide_max_error_m=float(right_error.max()) if variable else None,
        max_pose_step_m=float(steps.max()),max_pose_gap_s=float(dt.max()),precision=precision,
        straight_speed=straight_speed,nonstraight_speed=corner_speed,
        straight_speed_status='PASS' if straight_speed and straight_speed['p95_kmh']>=10 else 'FAIL',
        transition_metrics=transitions,transition_controls=transition_controls,error_peak_summary={k:({x:y for x,y in v.items() if x!='preceding_camera_observations'} if v is not None else None) for k,v in peaks.items()},straight_error_limited_frames=run.get('straight_error_limited_frames'),straight_predictive_limited_frames=run.get('straight_predictive_limited_frames'),straight_r9_limited_frames=run.get('straight_r9_limited_frames'),straight_boost_planned_frames=run.get('straight_boost_planned_frames'),early_normal_entries=run.get('early_normal_entries'),early_fast_entries=run.get('early_fast_entries'),actual_trial_mean_kmh=float(steps.sum()/dt.sum()*3.6),processed_frames=run['processed'],tracking_frames=run['tracking'],
        **{k:run.get(k) for k in ('control_only','output_wall_seconds','accepted_frame_commands','moving_tracking_outputs','output_fps_wall','output_fps_rounded','processed_fps_wall','command_fps_wall','processed_fps_sim','fps_target','fps_status','input_target_fps','input_fps_wall','input_fps_rounded','input_fps_sim','input_fps_status','transport','perception_backend','package_commit','controller_revision','yellow_guard_target_m')},
        **{k:run.get(k) for k in ('branch_selected_frames','branch_recovery_frames','tight_guard_frames','yellow_guard_adjusted_frames','yellow_guard_slowed_frames','yellow_guard_stop_frames','yellow_unobserved_frames','merge_raster_confirmed_frames','merge_fast_branch_frames','merge_reseed_attempts','merge_reseed_frames','merge_common_prefix_frames','merge_near_only_attempts','merge_near_only_frames','merge_raw_attempts','merge_raw_frames')},
        direct_qualification_status=('PASS' if geometry_ok and precision_ok and run.get('input_fps_status')=='PASS' and run.get('fps_status')=='PASS' else 'FAIL') if run.get('transport')=='direct' else None,
        guard_branch_ms_p95=float(np.percentile([float(f['yellow_guard_ms']) for f in frames],95)) if 'yellow_guard_ms' in frames[0] else None,
        processing_ms_p50=float(np.median(processing)),processing_ms_p95=float(np.percentile(processing,95)),
        frame_age_ms_p95=float(np.percentile(age,95)),frame_age_ms_max=float(age.max()),
        termination=run['end'],error=run['error'],two_lap_trial=two,supervisor_progress_m=run.get('supervisor_progress_m'),min_yellow_clearance_m=run.get('min_yellow_clearance_m'),wide_recovery_frames=run.get('wide_recovery_frames'),yellow_invasion_test=run.get('yellow_invasion_test'),start_xy=xy[0].tolist(),end_xy=xy[-1].tolist(),
        criterion=f'{required_laps}-lap trial; 8cm lane error, 5cm straight max, 2cm RMS, 3deg heading p95, <=2 crossings/10m. Speed reported separately.')

if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('root',type=Path);a=p.parse_args()
    r=evaluate(a.root);(a.root/'lap_evaluation.json').write_text(json.dumps(r,indent=2));print(json.dumps(r,indent=2))
