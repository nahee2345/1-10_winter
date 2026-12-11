import csv,json,math,time,subprocess,os
from pathlib import Path
p=Path('results/integration')
def read(name):
    with (p/name).open() as f:return list(csv.DictReader(f))
def stamp(r):return int(r['sec'])+int(r['nsec'])*1e-9
def command(v,w):
    subprocess.run(['gz','topic','-t','/hardware/cmd_vel','-m','gz.msgs.Twist','-p',f'linear: {{x: {v}}} angular: {{z: {w}}}'],check=True,timeout=5)
def phase(name,v,w,seconds=6):
    start=stamp(read('physical_pose.csv')[-1]);end=time.monotonic()+seconds
    sender=os.environ.get('TT02_CMD_SENDER')
    if sender:
        subprocess.run([sender,str(v),str(w),str(seconds)],check=True,timeout=seconds+8)
    else:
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
    first,last=pose[0],pose[-1]
    qx,qy,qz,qw=(float(first[k]) for k in ('qx','qy','qz','qw'))
    heading=math.atan2(2*(qw*qz+qx*qy),1-2*(qy*qy+qz*qz))
    projected=(xyz[-1][0]-xyz[0][0])*math.cos(heading)+(xyz[-1][1]-xyz[0][1])*math.sin(heading)
    tail=[r for r in pose if stamp(r)>=stamp(last)-.5]
    assert len(tail)>2
    dt=stamp(tail[-1])-stamp(tail[0])
    assert dt>.1
    tail_distance=sum(math.hypot(float(b['x'])-float(a['x']),float(b['y'])-float(a['y'])) for a,b in zip(tail,tail[1:]))
    return {'projected_displacement_m':projected,'final_speed_mps':tail_distance/dt,'name':name,'distance':math.dist(xyz[0][:2],xyz[-1][:2]),'min_z':min(a[2] for a in xyz),'sim_seconds':stamp(pose[-1])-start,'angles':angles}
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
    if r['name']=='forward': assert r['projected_displacement_m']>.03,r
    if r['name']=='reverse': assert r['projected_displacement_m']<-.03,r
    if r['name']=='stop': assert r['final_speed_mps']<.05,r
    if r['name'] in ('left','right'):
        sign=1 if r['name']=='left' else -1
        assert all(sign*r['angles'][n]['last']>.08 for n in ('front_left_steer','front_right_steer')),r
