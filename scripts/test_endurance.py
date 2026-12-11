import subprocess,time,csv,math,json,os
from pathlib import Path
p=Path('results/integration')
def cmd(v,w):
    subprocess.run(['gz','topic','-t','/hardware/cmd_vel','-m','gz.msgs.Twist','-p',f'linear: {{x: {v}}} angular: {{z: {w}}}'],check=True,timeout=5)
start=time.monotonic()
try:
    sender=os.environ.get('TT02_CMD_SENDER')
    if sender:
        subprocess.run([sender,'.3','.3','180'],check=True,timeout=188)
    else:
        while time.monotonic()-start<180:
            cmd(.3,.3);time.sleep(float(os.environ.get('TT02_COMMAND_PERIOD','.5')))
finally:
    cmd(0,0)
with (p/'physical_pose.csv').open() as f: rows=list(csv.DictReader(f))
assert len(rows)>100
xyz=[tuple(float(r[k]) for k in ('x','y','z')) for r in rows]
assert all(math.isfinite(v) for a in xyz for v in a)
assert min(a[2] for a in xyz)>-.03
duration=int(rows[-1]['sec'])-int(rows[0]['sec'])+(int(rows[-1]['nsec'])-int(rows[0]['nsec']))/1e9
distance=sum(math.dist(a,b) for a,b in zip(xyz,xyz[1:]))
report={'sim_seconds':duration,'distance_m':distance,'samples':len(rows)}
(p/'endurance_report.json').write_text(json.dumps(report,indent=2))
assert duration>=120 and distance>10,report
