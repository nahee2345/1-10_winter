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
