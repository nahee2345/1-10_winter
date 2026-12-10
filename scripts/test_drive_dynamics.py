import csv,math,time,subprocess,json,statistics
from pathlib import Path
p=Path('results/integration')
def samples():
    with (p/'physical_pose.csv').open() as f:
        return [(int(r['sec'])+int(r['nsec'])*1e-9,float(r['x']),float(r['y'])) for r in csv.DictReader(f) if r.get('qw')]
def command(v):
    subprocess.run(['gz','topic','-t','/hardware/cmd_vel','-m','gz.msgs.Twist','-p',f'linear: {{x: {v}}} angular: {{z: 0}}'],check=True,timeout=5)
report={}
try:
    for name,v in [('forward',.3),('accelerate',.6),('decelerate',.2),('stop',0),('reverse',-.3),('final_stop',0)]:
        start=samples()[-1][0]
        end=time.monotonic()+7
        while time.monotonic()<end:
            command(v)
            time.sleep(.3)
        a=[r for r in samples() if r[0]>start]
        assert len(a)>10 and a[-1][0]-a[0][0]>.2,name
        tail=[r for r in a if r[0]>=a[-1][0]-.5]
        assert len(tail)>2,name
        speed=(tail[-1][1]-tail[0][1])/(tail[-1][0]-tail[0][0])
        report[name]={'command_mps':v,'signed_world_x_speed_mps':speed,'displacement_x_m':a[-1][1]-a[0][1],'lateral_displacement_m':a[-1][2]-a[0][2],'sim_duration_s':a[-1][0]-a[0][0],'samples':len(a)}
        print(name,report[name],flush=True)
    s=lambda k:report[k]['signed_world_x_speed_mps']
    assert s('forward')>.05
    assert s('accelerate')>s('forward')+.05
    assert .02<s('decelerate')<s('accelerate')-.05
    assert abs(s('stop'))<.05
    assert s('reverse')<-.05
    assert abs(s('final_stop'))<.05
    report['status']='PASS'
finally:
    command(0)
    report.setdefault('status','FAIL')
    (p/'drive_report.json').write_text(json.dumps(report,indent=2))
