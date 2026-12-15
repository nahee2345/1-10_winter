"""CPU integration gate: never qualifies CUDA throughput or mean speed."""
import json,sys
from pathlib import Path
root=Path(sys.argv[1]);lighting=sys.argv[2]
paths=list(root.glob(f'track100m_{lighting}_stage71_lane1_*/summary.json'))
assert len(paths)==1,paths
r=json.loads(paths[0].read_text())['results'][0]
print(json.dumps(r,indent=2))
criteria={
    'cpu_backend':r.get('perception_backend')=='cpu_ci',
    'ros2_transport':r.get('transport')=='ros2',
    'complete_two_laps':r.get('completed_laps')==2 and r.get('termination')=='TWO_LAPS',
    'geometry':r.get('geometry_status')=='PASS',
    'precision':r.get('precision_status')=='PASS',
    'positive_boundary_margin':(r.get('min_yellow_clearance_m') or 0)>0,
    'moving_command_delivery':(r.get('ros_guard_acceptance_ratio') or 0)>=.99,
    'actual_moving_commands':(r.get('ros_guard_accepted_moving') or 0)>0,
    'cpu_sim_fps':r.get('fps_basis')=='simulation_seconds' and r.get('fps_target')==40. and r.get('fps_status')=='PASS',
}
result=dict(lighting=lighting,criteria=criteria,pass_cpu_integration=all(criteria.values()),
            cuda_fps_status='NOT_TESTED',mean_speed_goal_status=r.get('mean_speed_status'),
            actual_cpu_moving_fps_wall=r.get('ros_guard_output_fps_wall'),
            actual_cpu_moving_fps_sim=r.get('ros_guard_output_fps_sim'),cpu_sim_fps_target=40.)
(root/f'ci_gate_{lighting}.json').write_text(json.dumps(result,indent=2))
print(json.dumps(result,indent=2))
if not result['pass_cpu_integration']:sys.exit(1)
