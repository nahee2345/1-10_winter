"""Summarize only the four fresh results in this batch."""
import csv,json,sys
from pathlib import Path
root=Path(sys.argv[1])
rows=[]
for lighting in ('normal','bright','dark','mixed'):
    paths=list(root.glob(f'track100m_{lighting}_*/summary.json'))
    r=json.loads(paths[0].read_text())['results'][0] if len(paths)==1 else {}
    if r.get('map_sha')!='987e6d248183a027b4b1267a65dcabbfa9ce3a00':
        r={'status':'BLOCKED','reason':r.get('reason','missing or wrong map evidence')}
    p=r.get('precision') or {};tr=r.get('transition_metrics') or {}
    rows.append(dict(lighting=lighting,status=r.get('status'),geometry_status=r.get('geometry_status'),
        precision_status=r.get('precision_status'),laps=r.get('completed_laps'),progress_m=r.get('progress_m'),
        max_error_cm=r['max_center_error_m']*100 if r.get('max_center_error_m') is not None else None,
        rms_error_cm=r['rms_center_error_m']*100 if r.get('rms_center_error_m') is not None else None,
        straight_max_cm=p['straight_max_m']*100 if p.get('straight_max_m') is not None else None,
        fps=r.get('output_fps_wall'),fps_status=r.get('fps_status'),mean_kmh=r.get('actual_trial_mean_kmh'),
        input_fps=r.get('input_fps_wall'),input_fps_status=r.get('input_fps_status'),
        processed_fps=r.get('processed_fps_wall'),direct_qualification_status=r.get('direct_qualification_status'),
        nonmoving_outputs=(r['accepted_frame_commands']-r['moving_tracking_outputs']) if r.get('accepted_frame_commands') is not None and r.get('moving_tracking_outputs') is not None else None,
        straight_p95_kmh=(r.get('straight_speed') or {}).get('p95_kmh'),straight_speed_status=r.get('straight_speed_status'),
        crossings_per_10m=p.get('crossings_per_10m'),package_commit=r.get('package_commit'),controller_revision=r.get('controller_revision'),
        merge_raw_frames=r.get('merge_raw_frames'),merge_near_only_frames=r.get('merge_near_only_frames'),
        merge_3_to_2_uncertain=(((r.get('transition_controls') or {}).get('3_to_2') or {}).get('states') or {}).get('CENTRAL_PATH_UNCERTAIN',0) if r.get('transition_controls') is not None else None,
        merge_2_to_1_uncertain=(((r.get('transition_controls') or {}).get('2_to_1') or {}).get('states') or {}).get('CENTRAL_PATH_UNCERTAIN',0) if r.get('transition_controls') is not None else None,
        hardware_sha=r.get('hardware_sha'),vehicle_profile=r.get('vehicle_profile'),
        lidar_enabled=r.get('lidar_enabled'),lidar_control_enabled=r.get('lidar_control_enabled'),
        lidar_algorithm_sha=r.get('lidar_algorithm_sha'),lidar_control_mode=r.get('lidar_control_mode'),
        lidar_slowed_frames=r.get('lidar_slowed_frames'),lidar_stopped_frames=r.get('lidar_stopped_frames'),lidar_stale_frames=r.get('lidar_stale_frames'),lidar_unknown_frames=r.get('lidar_unknown_frames'),
        lidar_scan_status=r.get('lidar_scan_status'),lidar_scan_frames=r.get('lidar_scan_frames'),
        lidar_scan_hz_sim=r.get('lidar_scan_hz_sim'),lidar_scan_hz_wall=r.get('lidar_scan_hz_wall'),
        lidar_invalid_frames=r.get('lidar_invalid_frames'),lidar_max_sim_gap_ms=r.get('lidar_max_sim_gap_ms'),
        first_lap_seconds=r.get('first_lap_seconds'),observed_trial_seconds=r.get('observed_trial_seconds'),first_lap_under_60s=r.get('first_lap_under_60s'),two_lap_under_120s=r.get('two_lap_under_120s'),straight_boost_planned_frames=r.get('straight_boost_planned_frames'),early_normal_entries=r.get('early_normal_entries'),early_fast_entries=r.get('early_fast_entries'),yellow_clearance_mm=r['min_yellow_clearance_m']*1000 if r.get('min_yellow_clearance_m') is not None else None,
        merge_3_to_2_kmh=(tr.get('3_to_2') or {}).get('mean_kmh'),merge_2_to_1_kmh=(tr.get('2_to_1') or {}).get('mean_kmh'),
        split_1_to_3_kmh=(tr.get('1_to_3') or {}).get('mean_kmh'),
        termination=r.get('termination'),reason=r.get('reason')))
with (root/'four_map_summary.csv').open('w') as f:
    w=csv.DictWriter(f,fieldnames=list(rows[0]));w.writeheader();w.writerows(rows)
(root/'four_map_summary.json').write_text(json.dumps(rows,indent=2))
print(json.dumps(rows,indent=2));print('Four-map evidence:',root)
