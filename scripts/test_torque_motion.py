import csv,math,json
from pathlib import Path
p=Path('results/integration')
with (p/'physical_pose.csv').open() as f: rows=list(csv.DictReader(f))
assert len(rows)>20
xyz=[tuple(float(r[k]) for k in ('x','y','z')) for r in rows]
assert all(math.isfinite(v) for a in xyz for v in a)
distance=xyz[-1][0]-xyz[0][0]
(p/'torque_report.json').write_text(json.dumps({'forward_displacement_m':distance,'samples':len(rows)},indent=2))
print(json.dumps({'forward_displacement_m':distance,'min_z_m':min(a[2] for a in xyz),'samples':len(rows)},indent=2))
assert distance>.03 and min(a[2] for a in xyz)>-.03, 'physical displacement or chassis height failed'

# Independent wheel sanity checks in addition to original motion criteria.
with (p/'physical_joints.csv').open() as f: joints=list(csv.DictReader(f))
wheel={}
for row in joints:
    n=row['name'].split('::')[-1]
    if n.endswith('_spin'):
        t=int(row['sec'])+int(row['nsec'])*1e-9
        wheel.setdefault(n,[]).append((t,float(row['position'])))
assert len(wheel)==4
metrics={}
for n,series in wheel.items():
    assert len(series)>20 and all(math.isfinite(a) for _,a in series),n
    rates=[abs((b[1]-a[1])/(b[0]-a[0])) for a,b in zip(series,series[1:]) if b[0]-a[0]>=.001]
    assert rates,n
    metrics[n]={'rotation_rad':series[-1][1]-series[0][1],'peak_rad_s':max(rates)}
(p/'direct_duty_wheel_report.json').write_text(json.dumps(metrics,indent=2))
print(json.dumps(metrics,indent=2))
assert all(v['rotation_rad']>.1 and v['peak_rad_s']<=250 for v in metrics.values()),metrics
