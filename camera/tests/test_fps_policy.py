import sys
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'scripts'))
from fps_policy import fps_policy
p=fps_policy('cpu_ci',400,50.,10.)
assert p['fps_status']=='PASS' and p['moving_fps_wall']==8 and p['moving_fps_sim']==40 and p['cuda_fps_status']=='NOT_TESTED'
assert fps_policy('cpu_ci',399,50.,10.)['fps_status']=='FAIL'
assert fps_policy('cuda',400,50.,10.)['fps_status']=='FAIL'
assert fps_policy('cuda',500,10.,10.)['fps_status']=='PASS'
assert fps_policy('cpu_ci',400,50.,0.)['fps_status']=='FAIL'
print('CPU simulation-time and GPU wall-time FPS policy PASS')
