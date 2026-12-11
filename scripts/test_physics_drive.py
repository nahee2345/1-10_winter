import csv,json,math,time,subprocess
from pathlib import Path
p=Path('results/integration')
def read(name):
    with (p/name).open() as f:return list(csv.DictReader(f))
def stamp(r):return int(r['sec'])+int(r['nsec'])*1e-9
def command(v,w):
    subprocess.run(['gz','topic','-t','/hardware/cmd_vel','-m','gz.msgs.Twist','-p',f'linear: {{x: {v}}} angular: {{z: {w}}}'],check=True,timeout=5)
def phase(name,v,w,seconds=6):
    start=stamp(read('physical_pose.csv')[-1]);end=time.monotonic()+seconds
    while time.monotonic()<end:
        command(v,w);time.sleep(.1)
    pose=[r for r in read('physical_pose.csv') if stamp(r)>start]
    j=[r for r in read('physical_joints.csv') if stamp(r)>start]
    assert len(pose)>20 and len(j)>20,(name,len(pose),len(j))
    xyz=[tuple(float(r[k]) for k in ('x','y','z')) for r in pose]
    assert all(math.isfinite(x) for a in xyz for x in a)
    angles={}
    for n in ('front_left_steer','front_right_steer','front_left_spin','front_right_spin','rear_left_spin','rear_right_spin'):
        a=[float(r['position']) for r in j if r['name'].endswith(n)]
        assert a and all(map(math.isfinite,a)),n
        angles[n]={'last':a[-1],'delta':a[-1]-a[0]}
    return {'name':name,'distance':math.dist(xyz[0][:2],xyz[-1][:2]),'min_z':min(a[2] for a in xyz),'sim_seconds':stamp(pose[-1])-start,'angles':angles}
results=[]
try:
    for n,v,w in [('forward',.3,0),('left',.3,.3),('right',.3,-.3),('reverse',-.3,0),('stop',0,0)]:
        results.append(phase(n,v,w))
finally:
    command(0,0)
    (p/'physics_drive_report.json').write_text(json.dumps(results,indent=2))
print(json.dumps(results,indent=2))
for r in results:
    assert r['min_z']>-.03,r
    if r['name']!='stop':
        assert r['distance']>.03,r
        assert all(abs(r['angles'][n]['delta'])>.1 for n in r['angles'] if n.endswith('_spin')),r
    if r['name'] in ('left','right'):
        sign=1 if r['name']=='left' else -1
        assert all(sign*r['angles'][n]['last']>.08 for n in ('front_left_steer','front_right_steer')),r
