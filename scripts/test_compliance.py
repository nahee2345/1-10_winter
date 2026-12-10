import csv,math,json,statistics
from pathlib import Path
p=Path('results/integration')
with (p/'physical_joints.csv').open() as f:
    j=list(csv.DictReader(f))
with (p/'physical_pose.csv').open() as f:
    a=list(csv.DictReader(f))
report={}
for axle in ('front','rear'):
    for side in ('left','right'):
        name=f'{axle}_{side}_arm_fixed'
        v=[float(r['position']) for r in j if r['name'].split('::')[-1]==name]
        assert len(v)>20,f'missing suspension telemetry {name}'
        assert all(math.isfinite(x) for x in v),name
        report[name]={'samples':len(v),'min_m':min(v),'max_m':max(v),'mean_m':statistics.mean(v)}
z=[float(r['z']) for r in a]
assert len(z)>20 and all(math.isfinite(v) for v in z)
report['chassis_z_m']={'min':min(z),'max':max(z)}
(p/'compliance_report.json').write_text(json.dumps(report,indent=2))
print(json.dumps(report,indent=2))
for name,v in report.items():
    if name!='chassis_z_m':
        assert v['min_m']>=-.013 and v['max_m']<=.013,name
assert min(z)>-.03,'chassis fell through ground'
