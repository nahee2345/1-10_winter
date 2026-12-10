import csv, math, statistics, json
from pathlib import Path
p=Path('results/integration')
def rows(name):
    with (p/name).open() as f: return list(csv.DictReader(f))
j=rows('physical_joints.csv')
a=rows('physical_pose.csv')
assert len(a)>20 and len(j)>20, 'insufficient independent telemetry'
def t(r): return int(r['sec'])+int(r['nsec'])*1e-9
by={}
for r in j:
    by.setdefault(r['name'],[]).append((t(r),float(r['position'])))
left=next(v for k,v in by.items() if 'front_left_steer' in k)
right=next(v for k,v in by.items() if 'front_right_steer' in k)
peak=max(abs(v) for _,v in left+right)
# Use simultaneous samples only, excluding near-zero steering.
rd=dict(right)
eq=[]
for ts,l in left:
    r=rd.get(ts)
    if r is not None and abs(l)>.1 and abs(r)>.1 and l*r>0:
        eq.append((ts,math.atan(2/(1/math.tan(l)+1/math.tan(r)))))
assert len(eq)>10,'no simultaneous steering samples'
active=[ts for ts,v in eq if abs(v)>math.radians(20)]
assert len(active)>10,'no sustained turn'
pts=[(float(r['x']),float(r['y'])) for r in a if min(active)<=t(r)<=max(active)]
assert len(pts)>10,'no physical pose during turn'
# Algebraic circle fit, centered for numerical stability.
mx=statistics.mean(x for x,y in pts);my=statistics.mean(y for x,y in pts)
u=[(x-mx,y-my) for x,y in pts]
xx=sum(x*x for x,y in u); yy=sum(y*y for x,y in u); xy=sum(x*y for x,y in u)
b=sum(x*(x*x+y*y) for x,y in u)/2;c=sum(y*(x*x+y*y) for x,y in u)/2
d=xx*yy-xy*xy
assert d>1e-10,'degenerate trajectory'
cx=(b*yy-c*xy)/d;cy=(c*xx-b*xy)/d
rr=[math.hypot(x-cx,y-cy) for x,y in u]
report={'scope':'diagnostic only; model pose origin and steady-state window require confirmation','samples':len(pts),'peak_individual_deg':math.degrees(peak),'peak_equivalent_deg':max(abs(math.degrees(v)) for _,v in eq),'fitted_radius_m':statistics.mean(rr),'radius_std_m':statistics.pstdev(rr),'theoretical_rear_radius_m':.257/math.tan(math.radians(28))}
(p/'steering_report.json').write_text(json.dumps(report,indent=2))
print(json.dumps(report,indent=2))
assert report['peak_equivalent_deg']<=28.5,'equivalent steering limit exceeded (diagnostic tolerance 0.5 deg)'
