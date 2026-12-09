#!/usr/bin/env python3
"""Conservative evidence gate, not independent physical acceptance."""
import json,re,math
from pathlib import Path
import xml.etree.ElementTree as ET
root=Path("results/topics")
errors=[]
summary={}
# gz topic echo uses protobuf text format. Preserve repeated fields and message nesting.
token=re.compile(r'"(?:\\.|[^"\\])*"|[{}:]|[^\s{}:]+')
def parse(text):
    tokens=token.findall(text); stack=[{}]; i=0
    while i<len(tokens):
        key=tokens[i];i+=1
        if key=='}':
            if len(stack)==1: raise ValueError("unexpected closing brace")
            stack.pop();continue
        if i>=len(tokens): raise ValueError("truncated field")
        if tokens[i]==':':i+=1
        if i>=len(tokens):raise ValueError("missing value")
        val=tokens[i];i+=1
        if val=='{':
            obj={};stack[-1].setdefault(key,[]).append(obj);stack.append(obj)
        else:
            stack[-1].setdefault(key,[]).append(val.strip('"'))
    if len(stack)!=1:raise ValueError("truncated message")
    return stack[0]
def read(topic):
    p=root/(topic.replace('/','_')+'.log')
    try:
        if not p.is_file() or not p.stat().st_size:raise ValueError("missing or empty")
        return parse(p.read_text())
    except Exception as e:errors.append(f"{topic}: {e}");return {}
def walk(obj):
    for key,values in obj.items():
        for v in values:
            if isinstance(v,dict):yield from walk(v)
            else:yield key,v
def finite(obj,topic):
    for key,v in walk(obj):
        try:n=float(v)
        except ValueError:continue
        if math.isfinite(n):continue
        if key in ('limit_lower','limit_upper') and topic=='/evaluation/joints' and not math.isnan(n):
            if (key=='limit_lower' and n<0) or (key=='limit_upper' and n>0):continue
        errors.append(f"{topic}: nonfinite {key}={v}");break
def num(obj,key,default=None):
    v=obj.get(key,[])
    if not v:return default
    n=float(v[0])
    if not math.isfinite(n):raise ValueError("nonfinite "+key)
    return n
def vector(obj,key):
    # Proto3 text may omit components whose value is exactly zero.
    vs=obj.get(key,[])
    if not vs or not isinstance(vs[0],dict):return False
    try:return all(math.isfinite(num(vs[0],k,0.)) for k in ('x','y','z'))
    except Exception:return False
def stamps(items):
    return [num(x,'sec',0)+num(x,'nsec',0)*1e-9 for x in items if isinstance(x,dict)]
def coverage(ts,label,min_samples=100):
    if len(set(ts))<min_samples or not ts or max(ts)-min(ts)<10 or any(b<a for a,b in zip(ts,ts[1:])):
        errors.append(label+": insufficient or reversed timestamp coverage")
    summary[label]={'samples':len(ts),'duration_s':max(ts)-min(ts) if ts else 0}
def headers(obj):return stamps([s for h in obj.get('header',[]) if isinstance(h,dict) for s in h.get('stamp',[])])
stats=read('/world/bench/stats');finite(stats,'stats');coverage(stamps(stats.get('sim_time',[])),'clock',20)
pose=read('/world/bench/pose/info');finite(pose,'pose');coverage(headers(pose),'pose')
ego=[p for p in pose.get('pose',[]) if 'tt02_bumperless' in p.get('name',[]) ]
if len(ego)<100 or any(not vector(p,'position') or not p.get('orientation') for p in ego):errors.append('missing actual ego pose samples')
odom=read('/evaluation/odometry');finite(odom,'odometry');coverage(headers(odom),'odometry')
twists=odom.get('twist',[])
if len(twists)<100 or any(not vector(t,'linear') or not vector(t,'angular') for t in twists):errors.append('missing numeric twist vectors')
imu=read('/evaluation/imu');finite(imu,'imu');coverage(headers(imu),'imu')
for k in ('linear_acceleration','angular_velocity'):
    if len(imu.get(k,[]))<100:errors.append('missing IMU '+k)
joint=read('/evaluation/joints');finite(joint,'/evaluation/joints');coverage(headers(joint),'joints')
names=[a+'_'+s+'_spin' for a in ('front','rear') for s in ('left','right')]+['front_'+s+'_steer' for s in ('left','right')]
for name in names:
    samples=[j for j in joint.get('joint',[]) if name in j.get('name',[])]
    # Gazebo joint state places measured position / velocity under axis1.
    valid=0
    for j in samples:
        for axis in j.get('axis1',[]):
            try:
                if num(axis,'position') is not None and num(axis,'velocity') is not None:valid+=1
            except Exception:pass
    if valid<100:errors.append('insufficient actual joint samples '+name)
manifest=json.loads(Path('results/contact_manifest.json').read_text())
model=ET.parse('models/tt02_bumperless/model.sdf').getroot().find('model')
expected={(l.get('name'),c.get('name')) for l in model.findall('link') for c in l.findall('collision')}
if {(x['link'],x['collision']) for x in manifest}!=expected or len(manifest)!=len(expected):errors.append('contact manifest does not match SDF')
if sum(x['wheel'] for x in manifest)!=4:errors.append('not four wheel contact sensors')
for entry in manifest:
    t=entry['topic'];data=read(t);finite(data,t)
    times=headers(data);coverage(times,t)
    contacts=data.get('contact',[])
    if entry['wheel']:
        valid=0
        for c in contacts:
            # Require collision pair and actual force vector; names alone are insufficient.
            if not c.get('collision1') or not c.get('collision2'):continue
            if not any('ground' in str(v) for k in ('collision1','collision2') for v in c[k]):continue
            for w in c.get('wrench',[]):
                for key in ('body_1_wrench','body_2_wrench'):
                    for bw in w.get(key,[]):
                        if vector(bw,'force'):valid+=1
        if valid<100:errors.append('insufficient measured wheel-ground force '+t)
    # For chassis streams an empty contact list is acceptable ONLY with timestamped heartbeat.
    else:
        if any('ground' in str(v) for c in contacts for k in ('collision1','collision2') for v in c.get(k,[])):
            errors.append('chassis ground contact '+t)
report={'summary':summary,'errors':errors,'scope':'conservative evidence gate, not independent PASS'}
Path('results/evidence_summary.json').write_text(json.dumps(report,indent=2))
print(json.dumps(report,indent=2))
raise SystemExit(bool(errors))
