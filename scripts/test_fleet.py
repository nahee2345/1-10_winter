import subprocess,time,re,math,json
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
p=Path('results/integration')
names=[f'/car_{i:02d}' for i in range(15)]
def run(*args,timeout=30):
    return subprocess.check_output(['gz','topic',*args],text=True,timeout=timeout)
required={n+s for n in names for s in ['/camera/image','/scan','/wheel_odometry','/cmd_vel']}
for _ in range(90):
    topics=set(run('-l').splitlines())
    if required<=topics: break
    time.sleep(1)
else: raise RuntimeError(f'missing topics {required-topics}')
def pose(n):
    s=run('-e','-n','1','-t',n+'/wheel_odometry',timeout=60)
    m=re.search(r'position\s*\{([^}]+)\}',s)
    assert m,n
    return tuple(float(v[1]) if (v:=re.search(r'\b'+a+r':\s*([-+\deE.]+)',m[1])) else 0 for a in ('x','y'))
def cmd(n,v):
    run('-t',n+'/cmd_vel','-m','gz.msgs.Twist','-p',f'linear: {{x: {v}}}')
with ThreadPoolExecutor(max_workers=15) as ex:
    before=list(ex.map(pose,names))
    try:
        for _ in range(12):
            list(ex.map(lambda n:cmd(n,.15),names));time.sleep(.5)
        after=list(ex.map(pose,names))
    finally:
        list(ex.map(lambda n:cmd(n,0),names))
dist=dict(zip(names,[math.dist(a,b) for a,b in zip(before,after)]))
(p/'fleet_report.json').write_text(json.dumps(dist,indent=2))
assert all(v>.03 for v in dist.values()),dist
