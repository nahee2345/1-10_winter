"""Maximum steering on the 3 kg torque-driven wishbone vehicle."""
import csv,json,math,os,statistics,subprocess,sys
from pathlib import Path
from turn_radius_diagnostics import evaluate
p=Path('results/integration')
L,T=.257,.162
MAX=28.
R=L/math.tan(math.radians(MAX))
INNER=math.degrees(math.atan(L/(R-T/2)))
OUTER=math.degrees(math.atan(L/(R+T/2)))
def read(name):
    # Snapshot complete records; the collector can append while reading.
    lines=(p/name).read_text().splitlines()
    return list(csv.DictReader(lines[:-1]))
def t(r):return int(r['sec'])+int(r['nsec'])*1e-9
def eq(a,b):
    # Recover equivalent angle from measured left/right curvature, including zero.
    a,b=math.tan(a),math.tan(b)
    return math.degrees(math.atan(L*.5*(a/(L+T*a/2)+b/(L-T*b/2))))
def fit(points):
    mx=statistics.mean(x for x,y in points);my=statistics.mean(y for x,y in points)
    u=[(x-mx,y-my) for x,y in points]
    xx=sum(x*x for x,y in u);yy=sum(y*y for x,y in u);xy=sum(x*y for x,y in u)
    b=sum(x*(x*x+y*y) for x,y in u)/2;c=sum(y*(x*x+y*y) for x,y in u)/2
    d=xx*yy-xy*xy
    if d<=1e-10:raise ValueError('degenerate trajectory')
    cx=(b*yy-c*xy)/d;cy=(c*xx-b*xy)/d
    r=[math.hypot(x-cx,y-cy) for x,y in u]
    return statistics.mean(r),statistics.pstdev(r)
def analyze(start,end,sign):
    j={}
    for r in read('physical_joints.csv'):
        n=r['name'].split('::')[-1];stamp=t(r)
        if start<=stamp<=end and n in ('front_left_steer','front_right_steer'):
            j.setdefault(stamp,{})[n]=float(r['position'])
    pairs=[(ts,d['front_left_steer'],d['front_right_steer']) for ts,d in sorted(j.items()) if len(d)==2]
    assert len(pairs)>20 and all(math.isfinite(v) for _,a,b in pairs for v in (a,b)),'missing or invalid steering telemetry'
    # Last four simulation seconds; exclude transient without selecting favorable samples.
    tail=[(ts,a,b) for ts,a,b in pairs if ts>=max(start+2,end-4)]
    assert len(tail)>20 and tail[-1][0]-tail[0][0]>=2,'insufficient sustained steering'
    left=[math.degrees(a)*sign for _,a,b in tail]
    right=[math.degrees(b)*sign for _,a,b in tail]
    equivalent=[sign*eq(a,b) for _,a,b in tail]
    peak=max(abs(eq(a,b)) for _,a,b in pairs)
    all_joint_peak=max(abs(math.degrees(v)) for _,a,b in pairs for v in (a,b))
    pose=[r for r in read('physical_pose.csv') if tail[0][0]<=t(r)<=tail[-1][0]]
    assert len(pose)>20
    xyz=[tuple(float(r[k]) for k in ('x','y','z')) for r in pose]
    assert all(math.isfinite(v) for a in xyz for v in a)
    path=sum(math.hypot(b[0]-a[0],b[1]-a[1]) for a,b in zip(xyz,xyz[1:]))
    rad,std=fit([a[:2] for a in xyz])
    inner,outer=(left,right) if sign>0 else (right,left)
    report=dict(samples=len(tail),sim_window_s=tail[-1][0]-tail[0][0],expected_equivalent_deg=MAX,
        expected_inner_deg=INNER,expected_outer_deg=OUTER,median_equivalent_deg=statistics.median(equivalent),
        min_equivalent_deg=min(equivalent),max_equivalent_deg=max(equivalent),peak_absolute_equivalent_deg=peak,
        peak_absolute_individual_deg=all_joint_peak,median_inner_deg=statistics.median(inner),median_outer_deg=statistics.median(outer),
        measured_model_origin_radius_m=rad,radius_std_m=std,theoretical_rear_axle_radius_m=R,
        radius_error_pct=100*(rad/R-1),path_m=path,min_z_m=min(a[2] for a in xyz))
    report['turn_radius_diagnostics']=evaluate(read('physical_pose.csv'),read('physical_joints.csv'),tail[0][0],tail[-1][0])
    # Provisional dynamic tracking band, separate from fixed command definition.
    report['checks']={'sustained_equivalent':27<=report['median_equivalent_deg']<=28.5,
        'equivalent_peak':peak<=28.5,'individual_peak':all_joint_peak<=INNER+.5,
        'inner_tracking':abs(report['median_inner_deg']-INNER)<=1.5,
        'outer_tracking':abs(report['median_outer_deg']-OUTER)<=1.5,
        'correct_direction':min(left)>0 and min(right)>0,
        'physical_motion':path>.1 and report['min_z_m']>-.03}
    return report
def run(sign):
    sender=os.environ['TT02_CMD_SENDER']
    reports={}
    try:
        # Exact 28-degree command, followed by deliberate over-command to test clamp.
        for name,w in [('limit',.3/R),('over_limit',.9)]:
            start=t(read('physical_pose.csv')[-1])
            subprocess.run([sender,'.3',str(sign*w),'12'],check=True,timeout=20)
            end=t(read('physical_pose.csv')[-1])
            reports[name]=analyze(start,end,sign)
    finally:
        subprocess.run([sender,'0','0','1'],check=True,timeout=9)
        (p/'max_steering_report.json').write_text(json.dumps(reports,indent=2))
        print(json.dumps(reports,indent=2),flush=True)
    assert len(reports)==2 and all(all(r['checks'].values()) for r in reports.values()),reports
if __name__=='__main__':run(1 if sys.argv[1]=='left' else -1)
