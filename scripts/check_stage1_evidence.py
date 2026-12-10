#!/usr/bin/env python3
"""Conservative evidence gate, not independent physical acceptance."""
import json,re,math,os,csv,statistics
from pathlib import Path
import xml.etree.ElementTree as ET
root=Path("results/topics")
errors=[]
summary={}
MAX_SAMPLE_GAP=.25 # diagnostic allowance, not independent acceptance
MODEL_PATH=Path('models/tt02_bumperless/model.sdf')
model=ET.parse(MODEL_PATH).getroot().find('model')
steering_limits={j.get('name'):(float(j.findtext('axis/limit/lower')),float(j.findtext('axis/limit/upper'))) for j in model.findall('joint') if j.get('name').endswith('_steer')}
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
def messages(topic, boundary='header'):
    # Split at top-level message boundary, not nested contact headers.
    p=root/(topic.replace('/','_')+'.log')
    if not p.exists():return
    def chunks():
        current=[]
        with p.open() as stream:
            for line in stream:
                if re.match(r'^'+boundary+r'\s*\{',line) and current:
                    yield ''.join(current);current=[]
                if line.strip():current.append(line)
        if current:yield ''.join(current)
    for chunk in chunks():
        try:
            data=parse(chunk)
            if len(data.get(boundary,[]))!=1:raise ValueError('missing/duplicate message boundary')
            yield data
        except Exception as e:errors.append(f'{topic}: invalid message {e}')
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
    if len(v)!=1:raise ValueError('duplicate scalar '+key)
    n=float(v[0])
    if not math.isfinite(n):raise ValueError("nonfinite "+key)
    return n
def vector(obj,key):
    # Proto3 text may omit components whose value is exactly zero.
    vs=obj.get(key,[])
    if len(vs)!=1 or not isinstance(vs[0],dict):return False
    try:return all(math.isfinite(num(vs[0],k,0.)) for k in ('x','y','z'))
    except Exception:return False
def quaternion(obj,key):
    q=obj.get(key,[])
    if len(q)!=1 or not isinstance(q[0],dict):return False
    try:return abs(sum(num(q[0],k,0.)**2 for k in ('x','y','z','w'))-1)<.01
    except Exception:return False
def stamps(items):
    out=[]
    for x in items:
        try:
            if not isinstance(x,dict):raise ValueError('invalid timestamp object')
            sec=x.get('sec',['0']);ns=x.get('nsec',['0'])
            if len(sec)!=1 or len(ns)!=1 or not re.fullmatch(r'\d+',str(sec[0])) or not re.fullmatch(r'\d+',str(ns[0])):raise ValueError('invalid timestamp integer')
            a,b=int(sec[0]),int(ns[0])
            if b>=1000000000:raise ValueError('invalid nanosecond range')
            out.append((a*1000000000+b)/1e9)
        except Exception as e:errors.append(str(e))
    return out
def coverage(ts,label,min_samples=100):
    if len(set(ts))<min_samples or not ts or max(ts)-min(ts)<10 or any(b<a for a,b in zip(ts,ts[1:])):
        errors.append(label+": insufficient or reversed timestamp coverage")
    gaps=[b-a for a,b in zip(ts,ts[1:])]
    if gaps and max(gaps)>MAX_SAMPLE_GAP:errors.append(label+': excessive sample gap')
    summary[label]={'samples':len(ts),'duration_s':max(ts)-min(ts) if ts else 0,'max_gap_s':max(gaps,default=0)}
def headers(obj):return stamps([s for h in obj.get('header',[]) if isinstance(h,dict) for s in h.get('stamp',[])])
stats=read('/world/bench/stats');finite(stats,'stats');coverage(stamps(stats.get('sim_time',[])),'clock',20)
pose=read('/world/bench/pose/info');finite(pose,'pose');coverage(headers(pose),'pose')
ego=[p for p in pose.get('pose',[]) if 'tt02_bumperless' in p.get('name',[]) ]
if len(ego)<100 or any(not vector(p,'position') or not quaternion(p,'orientation') for p in ego):errors.append('missing actual ego pose samples')
odom=read('/evaluation/odometry');finite(odom,'odometry');coverage(headers(odom),'odometry')
twists=odom.get('twist',[])
if len(twists)<100 or any(not vector(t,'linear') or not vector(t,'angular') for t in twists):errors.append('missing numeric twist vectors')
imu=read('/evaluation/imu');finite(imu,'imu');coverage(headers(imu),'imu')
for k in ('linear_acceleration','angular_velocity'):
    if len(imu.get(k,[]))<100:errors.append('missing IMU '+k)
joint=read('/evaluation/joints');finite(joint,'/evaluation/joints');coverage(headers(joint),'joints')
joint_types={j.get('name'):j.get('type') for j in model.findall('joint')}
joint_connections={j.get('name'):(j.findtext('parent'),j.findtext('child')) for j in model.findall('joint')}
names=list(joint_types)
rotating=[n for n in names if joint_types[n]=='revolute']
for name in rotating:
    samples=[j for j in joint.get('joint',[]) if name in j.get('name',[])]
    # Gazebo joint state places measured position / velocity under axis1.
    valid=0
    for j in samples:
        for axis in j.get('axis1',[]):
            try:
                if isinstance(axis,dict):
                    num(axis,'position',0.);num(axis,'velocity',0.)
                    if name.endswith('_steer'):
                        lo=num(axis,'limit_lower');hi=num(axis,'limit_upper')
                        if lo is None or hi is None or lo>=hi:raise ValueError('invalid steering limits')
                        elo,ehi=steering_limits[name]
                        if not math.isclose(lo,elo,abs_tol=1e-5) or not math.isclose(hi,ehi,abs_tol=1e-5):raise ValueError('steering limit differs from SDF')
                        if not lo-1e-6<=num(axis,'position',0.)<=hi+1e-6:raise ValueError('steering position outside limit')
                    valid+=1
            except Exception as e:errors.append('invalid joint sample '+name+': '+str(e));break
    if valid<100:errors.append('insufficient actual joint samples '+name)
manifest=json.loads(Path('results/contact_manifest.json').read_text())
expected={(l.get('name'),c.get('name')) for l in model.findall('link') for c in l.findall('collision')}
if {(x['link'],x['collision']) for x in manifest}!=expected or len(manifest)!=len(expected):errors.append('contact manifest does not match SDF')
if len({x['link'] for x in manifest if x['wheel']})!=4:errors.append('not four wheel contact groups')
if len({x['topic'] for x in manifest})!=len(manifest):errors.append('duplicate contact topics')
direct_required=os.environ.get('WINTER_REQUIRE_DIRECT')=='1'
clock_check=stamps(stats.get('sim_time',[]))
for entry in manifest:
    t=entry['topic']
    if entry['wheel'] and entry['collision'].startswith('tire_segment_'):continue
    if direct_required:
        if not (root/(t.replace('/','_')+'.log')).is_file():errors.append('missing transport log '+t)
        continue
    data=read(t);finite(data,t)
    times=headers(data)
    if times and clock_check and (min(times)<min(clock_check)-.25 or max(times)>max(clock_check)+.25 or min(max(times),max(clock_check))-max(min(times),min(clock_check))<10):errors.append('contact clock mismatch '+t)
    if not entry['wheel'] or not entry['collision'].startswith('tire_segment_'):coverage(times,t)
    contacts=data.get('contact',[])
    expected_contact='tt02_bumperless::'+entry['link']+'::'+entry['collision']
    for c in contacts:
        ids=[]
        for k in ('collision1','collision2'):
            for obj in c.get(k,[]):
                if isinstance(obj,dict):ids.extend(obj.get('name',[]))
                elif isinstance(obj,str):ids.append(obj)
        if expected_contact not in [x.removeprefix('bench::') for x in ids]:errors.append('unrelated collision '+t);break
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
# Cross-stream validation at individual message level; event-driven chassis streams
# are not promoted to PASS on empty files. A physics-system heartbeat is still required.
clock_ts=stamps(stats.get('sim_time',[]))
ranges=[(min(clock_ts),max(clock_ts))] if clock_ts else []
for topic,kind in [('/world/bench/pose/info','pose'),('/evaluation/odometry','odom'),('/evaluation/imu','imu'),('/evaluation/joints','joint')]:
    ts=[]
    for msg in messages(topic):
        stamp=headers(msg)
        if len(stamp)!=1:errors.append(topic+': missing message timestamp');continue
        ts+=stamp
        ok=True
        if kind=='pose':
            ego_msg=[p for p in msg.get('pose',[]) if 'tt02_bumperless' in p.get('name',[])]
            ok=len(ego_msg)==1 and vector(ego_msg[0],'position') and quaternion(ego_msg[0],'orientation')
        elif kind=='odom':
            t=msg.get('twist',[]);ok=len(t)==1 and isinstance(t[0],dict) and vector(t[0],'linear') and vector(t[0],'angular')
            if ok and stamp[0]>=1:
                speed=math.hypot(*(num(t[0]['linear'][0],k,0.) for k in ('x','y','z')))
                if speed>.01:errors.append('static diagnostic speed exceeds 0.01 m/s at '+str(stamp[0]))
        elif kind=='imu':
            ok=vector(msg,'linear_acceleration') and vector(msg,'angular_velocity') and quaternion(msg,'orientation')
        else:
            js=msg.get('joint',[]);ok=all(sum(n in j.get('name',[]) for j in js)==1 for n in names)
            for j in js:
                for n in j.get('name',[]):
                    if n in joint_connections:
                        for key,expected_link in zip(('parent','child'),joint_connections[n]):
                            if key in j and (len(j[key])!=1 or j[key][0] not in (expected_link,'tt02_bumperless::'+expected_link)):ok=False
                if any(n in j.get('name',[]) for n in rotating):
                    ax=j.get('axis1',[])
                    if len(ax)!=1 or not isinstance(ax[0],dict):ok=False
        if not ok:errors.append(topic+': invalid payload at '+str(stamp[0]));break
    if ts:ranges.append((min(ts),max(ts)))
if len(ranges)!=5 or min(b for a,b in ranges)-max(a for a,b in ranges)<10:errors.append('insufficient common sensor time window')
# Exact tire-ground pair and actual nonzero vertical force. Retain independent
# load summation requirement; no fabricated contact or heartbeat data.
wheel_forces={}
compound=any(x['collision'].startswith('tire_segment_') for x in manifest)
for entry in manifest:
    t=entry['topic']
    expected_name='tt02_bumperless::'+entry['link']+'::'+entry['collision']
    if t!='/world/bench/model/tt02_bumperless/link/'+entry['link']+'/sensor/'+entry['collision']+'_contact/contact':
        errors.append('wrong manifest topic '+t)
    if not entry['wheel']:continue
    if compound or direct_required:continue
    good=0
    samples={}
    contact_times=[]
    for msg in messages(t):
        stamp=headers(msg)
        if len(stamp)!=1:continue
        force=0.
        seen_contacts=set()
        contact_times.append(stamp[0])
        for c in msg.get('contact',[]):
            a=c.get('collision1',[]);b=c.get('collision2',[])
            if len(a)!=1 or len(b)!=1:continue
            def collision_name(value):
                if isinstance(value,dict):
                    names=value.get('name',[])
                    if len(names)!=1 or not isinstance(names[0],str):return None
                    value=names[0]
                return value.removeprefix('bench::') if isinstance(value,str) else None
            a=collision_name(a[0]);b=collision_name(b[0])
            if a is None or b is None:
                errors.append('invalid collision identity '+t);continue
            ground='ground::ground_link::floor_collision'
            if {a,b}!={expected_name,ground}:continue
            key='body_1_wrench' if a==expected_name else 'body_2_wrench'
            positions=c.get('position',[])
            normals=c.get('normal',[])
            wrenches=c.get('wrench',[])
            if not len(positions)==len(normals)==len(wrenches) or not wrenches:
                errors.append('contact array mismatch '+t);continue
            for idx,w in enumerate(wrenches):
                if not vector({'p':[positions[idx]]},'p') or not vector({'n':[normals[idx]]},'n'):
                    errors.append('invalid contact position or normal '+t);continue
                length=math.sqrt(sum(num(normals[idx],k,0.)**2 for k in ('x','y','z')))
                if abs(length-1)>.02:errors.append('invalid contact normal length '+t);continue
                if not isinstance(w,dict) or len(w.get(key,[]))!=1 or any(len(w.get(k,[]))>1 for k in ('body_1_wrench','body_2_wrench')):
                    errors.append('invalid or duplicate body wrench '+t);continue
                if idx<len(positions):
                    point=positions[idx]
                    normal=normals[idx] if idx<len(normals) else {}
                    sig=(tuple(sorted([a,b])),tuple(num(point,k,0.) for k in ('x','y','z')),tuple(num(normal,k,0.) for k in ('x','y','z')))
                    if sig in seen_contacts:errors.append('duplicate physical contact point '+t);continue
                    seen_contacts.add(sig)
                for bw in w.get(key,[]):
                    if vector(bw,'force'):
                        z=num(bw['force'][0],'z',0.)
                        if stamp[0]>=1 and z<0:errors.append('negative support force '+t)
                        force+=z
                    else:errors.append('invalid force vector '+t)
        if stamp[0]>=1:
            if force>1e-6:good+=1
            else:errors.append('settled wheel lost support '+t)
            k=round(stamp[0],6)
            if k in samples:
                if not math.isclose(samples[k],force,rel_tol=1e-7,abs_tol=1e-7):errors.append('conflicting duplicate timestamp '+t)
                # Preserve first measurement; never overwrite.
            else:samples[k]=force
    wheel_forces[t]=samples
    coverage(contact_times,t+' message times')
    if samples:ranges.append((min(samples),max(samples)))
    if good<100:errors.append('missing exact tire-ground nonzero force '+t)
if compound and not direct_required:
    errors.append('compound tread aggregation requires validated per-wheel event collector; no physical acceptance')
if len(wheel_forces)==4:
    common=set.intersection(*(set(v) for v in wheel_forces.values()))
    if len(common)<100 or max(common,default=0)-min(common,default=0)<10:
        errors.append('insufficient common settled wheel contact window')
    else:
        mass=sum(float(l.findtext('inertial/mass')) for l in model.findall('link'))
        gravity=ET.parse('worlds/bench.sdf').getroot().findtext('world/gravity')
        if gravity is None:
            errors.append('explicit world gravity missing');gravity='0 0 0'
        try:
            gx,gy,gz=map(float,gravity.split())
            if not all(map(math.isfinite,(gx,gy,gz))) or gx!=0 or gy!=0 or gz>=0:raise ValueError('invalid gravity vector')
            weight=mass*abs(gz)
        except (ValueError,TypeError) as e:
            errors.append('invalid gravity: '+str(e));weight=0.
        totals=[sum(v[t] for v in wheel_forces.values()) for t in common]
        # Production diagnostic tolerance, not a change to independent acceptance.
        if any(abs(v-weight)>weight*.05 for v in totals):errors.append('settled wheel forces inconsistent with weight')
        summary['weight_check']={'expected_N':weight,'mean_N':sum(totals)/len(totals),'max_abs_error_N':max(abs(v-weight) for v in totals),'samples':len(common)}
if direct_required:
    try:
        d=json.loads(Path('results/wheel_force_direct.json').read_text())
        if d['errors'] or d['run_id']!=os.environ.get('WINTER_RUN_ID'):raise ValueError('invalid producer report')
        wheels=d['wheels']
        if len(wheels)!=4 or len(ranges)!=5:raise ValueError('missing wheel or state coverage')
        lo=max(1.,*(a for a,b in ranges));hi=min(b for a,b in ranges)
        rows=list(csv.DictReader(Path('results/wheel_force_direct.csv').open()))
        times=[int(r['sim_time_ns']) for r in rows]
        if len(rows)!=d['samples'] or any(b-a!=1000000 for a,b in zip(times,times[1:])):raise ValueError('producer timestamp discontinuity')
        selected=[r for r in rows if lo<=int(r['sim_time_ns'])/1e9<=hi]
        duration=(int(selected[-1]['sim_time_ns'])-int(selected[0]['sim_time_ns']))/1e9 if selected else 0
        if duration<10:raise ValueError('insufficient common settled producer window')
        mass=sum(float(l.findtext('inertial/mass')) for l in model.findall('link'))
        gx,gy,gz=map(float,ET.parse('worlds/bench.sdf').getroot().findtext('world/gravity').split())
        if not all(map(math.isfinite,(gx,gy,gz,mass))) or gx!=0 or gy!=0 or gz>=0 or mass<=0:raise ValueError('invalid mass or gravity')
        weight=mass*abs(gz)
        values={k:[float(r[k]) for r in selected] for k in wheels}
        totals=[sum(v[i] for v in values.values()) for i in range(len(selected))]
        if any(not math.isfinite(x) or x<=1e-6 for v in values.values() for x in v) or any(int(r['contacted_wheels'])!=4 for r in selected):errors.append('settled wheel lost support')
        if any(not math.isfinite(x) or abs(x-weight)>weight*.05 for x in totals):errors.append('settled wheel forces inconsistent with weight')
        summary['direct_weight_check']={'expected_N':weight,'duration_s':duration,'samples':len(selected),'mean_N':statistics.mean(totals),'min_N':min(totals),'max_N':max(totals),'wheel_N':{k:{'mean':statistics.mean(v),'min':min(v),'max':max(v),'std':statistics.pstdev(v)} for k,v in values.items()}}
        cross=d.get('crosscheck',{})
        if cross.get('status')!='PASS' or not cross.get('ecm_snapshots') or not cross.get('transport_messages') or any(cross.get(k,1) for k in ('ecm_mismatch','transport_mismatch','missing_transport_events')):errors.append('quantitative ECM/Transport cross-check failed or missing')
        summary['contact_crosscheck']=cross
    except (OSError,ValueError,KeyError,TypeError) as e:errors.append('direct evidence: '+str(e))
elif len(ranges)!=9 or min(b for a,b in ranges)-max(a for a,b in ranges)<10:
    errors.append('clock, state and four wheel streams have insufficient common time')
report={'summary':summary,'errors':errors,'scope':'conservative evidence gate, not independent PASS'}
Path('results/evidence_summary.json').write_text(json.dumps(report,indent=2))
print(json.dumps(report,indent=2))
raise SystemExit(bool(errors))
