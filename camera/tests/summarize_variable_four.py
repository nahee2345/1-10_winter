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
        ros_transport_status=r.get('ros_transport_status'),ros_guard_acceptance_ratio=r.get('ros_guard_acceptance_ratio'),publisher_fps=r.get('publisher_output_fps_wall'),
        peak_kmh=r.get('actual_peak_kmh'),mean_speed_goal_kmh=10.,mean_speed_status=r.get('mean_speed_status'),
        corridor_frames=r.get('corridor_frames'),corridor_fallback_frames=r.get('corridor_fallback_frames'),
        current_pair_recovery_frames=r.get('current_pair_recovery_frames'),long_preview_fast_frames=r.get('long_preview_fast_frames'),wide_range_m=r.get('wide_range_m'),
        first_lap_seconds=r.get('first_lap_seconds'),yellow_clearance_mm=r['min_yellow_clearance_m']*1000 if r.get('min_yellow_clearance_m') is not None else None,
        merge_3_to_2_kmh=(tr.get('3_to_2') or {}).get('mean_kmh'),merge_2_to_1_kmh=(tr.get('2_to_1') or {}).get('mean_kmh'),
        split_1_to_3_kmh=(tr.get('1_to_3') or {}).get('mean_kmh'),
        termination=r.get('termination'),reason=r.get('reason')))
with (root/'four_map_summary.csv').open('w') as f:
    w=csv.DictWriter(f,fieldnames=list(rows[0]));w.writeheader();w.writerows(rows)
(root/'four_map_summary.json').write_text(json.dumps(rows,indent=2))
print(json.dumps(rows,indent=2));print('Four-map evidence:',root)
