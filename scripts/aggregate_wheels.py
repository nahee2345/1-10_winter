#!/usr/bin/env python3
"""Diagnostic only: asynchronous event streams cannot prove absence of contact."""
import ast, csv, json, math, re, hashlib, os, statistics
import xml.etree.ElementTree as ET
from collections import defaultdict
from pathlib import Path
def match_points(actual, expected, limits):
    """Unique bijection within the official componentwise comparison limits."""
    if len(actual)!=len(expected):return None
    if len({r[:4] for r in actual})!=len(actual) or len({r[:4] for r in expected})!=len(expected):return None
    edges=[]
    for u in actual:
        candidates=[j for j,v in enumerate(expected) if u[0]==v[0] and all(abs(x-y)<=lim for x,y,lim in zip(u[1:4],v[1:4],limits[:3]))]
        if len(candidates)!=1:return None
        edges.append(candidates[0])
    if len(set(edges))!=len(edges):return None
    delta=[0.]*10
    for u,j in zip(actual,edges):
        v=expected[j]
        for k,(x,y) in enumerate(zip(u[1:],v[1:])):
            d=abs(x-y)
            if not math.isfinite(d) or d>limits[k]:return None
            delta[k]=max(delta[k],d)
    return delta

def contact_match_regression():
    a=(7,0.,-.0135,0.,0.,0.,1.,0.,0.,.3,0.)
    b=(7,0.,.0135,0.,0.,0.,1.,0.,0.,.4,0.)
    limits=[1e-6]*9+[1e-9]
    def change(r,i,value):
        x=list(r);x[i]=value;return tuple(x)
    tests=[
        ("reordered", [a,b],[b,a],True),
        ("retained within official limits",[a,b],[change(a,9,.3000005),b],True),
        ("duplicate",[a,a],[a,b],False),
        ("missing",[a],[a,b],False),
        ("force corruption",[a,b],[change(a,9,.301),b],False),
        ("wrong id",[a,b],[change(a,0,8),b],False),
        ("depth corruption",[a,b],[change(a,10,1e-8),b],False),
        ("ambiguous",[a,b],[a,change(a,1,1e-8)],False),
        ("nan",[a,b],[change(a,9,float('nan')),b],False)]
    results={n:(match_points(x,y,limits) is not None)==ok for n,x,y,ok in tests}
    print("contact match regression",json.dumps(results))
    return all(results.values())

if os.environ.get('WINTER_MATCH_SELFTEST')=='1':
    raise SystemExit(not contact_match_regression())

# Reuse the existing parser definitions without executing the evidence checker.
source=ast.parse(Path('scripts/check_stage1_evidence.py').read_text())
parser_nodes=[n for n in source.body if isinstance(n,ast.FunctionDef) and n.name in ('parse','messages','num','vector')]
ns={'re':re,'math':math,'root':Path('results/topics'),'errors':[],'token':re.compile(r'"(?:\\.|[^"\\])*"|[{}:]|[^\s{}:]+')}
exec(compile(ast.Module(body=parser_nodes,type_ignores=[]),'<parser>','exec'),ns)
errors=ns['errors']
error_counts=defaultdict(int)
def record_error(message):
    error_counts[message]+=1
    if error_counts[message]==1:errors.append(message)
manifest=json.loads(Path('results/contact_manifest.json').read_text())
wheel_entries=[x for x in manifest if x['wheel']]
forces=defaultdict(lambda:defaultdict(float))
seen={} # one latest signature per topic; older timestamps are rejected
invalid=set()
invalid_reasons=defaultdict(list)
last={}
other_contacts=0
sensor_status={}
model=ET.parse('models/tt02_bumperless/model.sdf').getroot().find('model')
expected_pairs={(l.get('name'),c.get('name')) for l in model.findall('link') for c in l.findall('collision')}
pairs=[(e['link'],e['collision']) for e in manifest]
if set(pairs)!=expected_pairs or len(pairs)!=len(set(pairs)) or len({e['topic'] for e in manifest})!=len(manifest):errors.append('invalid manifest inventory')
counts=defaultdict(int)
ground='ground::ground_link::floor_collision'
def single(obj,k):
    v=obj.get(k,[])
    if len(v)!=1:raise ValueError('expected one '+k)
    return v[0]
def time_ns(t):
    def integer(k):
        v=t.get(k,['0'])
        if len(v)!=1 or not re.fullmatch(r'\d+',v[0]):raise ValueError('invalid timestamp')
        return int(v[0])
    sec,nsec=integer('sec'),integer('nsec')
    if nsec>=1000000000:raise ValueError('invalid nsec')
    return sec*1000000000+nsec
def stamp(msg):
    return time_ns(single(single(msg,'header'),'stamp'))
identity={}
try:
    rows=json.loads(Path('results/collision_identity.json').read_text())
    used=set()
    for row in rows:
        k=row['name'].removeprefix('bench::');v=row['id']
        if type(v)!=int or v<=0 or k in identity or v in used:raise ValueError('duplicate or invalid collision identity mapping')
        identity[k]=v;used.add(v)
    required={'tt02_bumperless::'+l+'::'+c for l,c in expected_pairs}|{ground}
    if not required.issubset(identity):raise ValueError('incomplete collision identity mapping')
    if Path('results/collision_identity_error.txt').exists():raise ValueError('ECM inventory reported an error')
except (OSError,ValueError,KeyError,TypeError,AttributeError) as exc:
    errors.append('collision identity mapping: '+str(exc))
    identity={}
def name(obj):
    if not isinstance(obj,dict):raise ValueError('missing collision entity ID')
    n=single(obj,'name').removeprefix('bench::')
    raw=single(obj,'id')
    if not re.fullmatch(r'[0-9]+',raw) or identity.get(n)!=int(raw):raise ValueError('collision entity ID mismatch '+n)
    return n
def vec(obj):
    return tuple(ns['num'](obj,k,0.) for k in ('x','y','z'))
for entry in wheel_entries:
    topic=entry['topic']; link=entry['link']
    expected='tt02_bumperless::'+link+'::'+entry['collision']
    path=Path('results/topics')/(topic.replace('/','_')+'.log')
    sensor_status[topic]='MISSING' if not path.exists() else 'NO_EVENT_OBSERVED' if not path.stat().st_size else 'EVENT_OBSERVED'
    if not path.exists():errors.append('missing sensor file '+topic)
    for msg in ns['messages'](topic):
        t=None
        try:
            t=stamp(msg)
            if t<last.get(topic,0):raise ValueError('timestamp reversal')
            last[topic]=t
            signature=hashlib.sha256(json.dumps(msg,sort_keys=True).encode()).digest()
            key=topic
            if key in seen and seen[key][0]==t:
                if seen[key][1]!=signature:raise ValueError('conflicting repeated message')
                counts['duplicate_messages']+=1;continue
            seen[key]=(t,signature)
            counts['messages']+=1
            local=set()
            pending=0.
            for c in msg.get('contact',[]):
                a,b=name(single(c,'collision1')),name(single(c,'collision2'))
                if expected not in (a,b):raise ValueError('unrelated collision pair')
                if 'header' in c and stamp(c)!=t:raise ValueError('inner contact header mismatch')
                if 'time' in c and time_ns(single(c,'time'))!=t:raise ValueError('inner contact time mismatch')
                if {a,b}!={expected,ground}:
                    other_contacts+=1;continue
                ps,ns_,ws=(c.get(k,[]) for k in ('position','normal','wrench'))
                if not len(ps)==len(ns_)==len(ws) or not ws:raise ValueError('contact array mismatch')
                for p,n,w in zip(ps,ns_,ws):
                    point,normal=vec(p),vec(n)
                    if abs(math.hypot(*normal)-1)>.02:raise ValueError('invalid normal')
                    bw=single(w,'body_1_wrench' if a==expected else 'body_2_wrench')
                    force=vec(single(bw,'force'))
                    sig=(tuple(sorted((a,b))),point,normal)
                    if sig in local:raise ValueError('duplicate contact point within collision pair')
                    local.add(sig)
                    if t>=1000000000 and force[2]<0:raise ValueError('negative vertical support')
                    pending+=force[2]
                    counts['points']+=1
            if pending or local:forces[t][link]+=pending
        except (ValueError,TypeError,KeyError,AttributeError) as e:
            if t is not None:
                invalid.add(t);invalid_reasons[t].append(topic+': '+str(e))
            record_error(topic+': '+str(e))
wheels=sorted({e['link'] for e in wheel_entries})
with open('results/wheel_force_observed.csv','w',newline='') as f:
    writer=csv.writer(f);writer.writerow(['sim_time_ns',*wheels,'observed_total_N','observed_wheels','validity','invalid_reason'])
    for t in sorted(set(forces)|invalid):
        values=forces.get(t,{})
        writer.writerow([t,*[values.get(w,'') for w in wheels],sum(values.values()) if values else '',len(values),'INVALID' if t in invalid else 'OBSERVED_ONLY','; '.join(invalid_reasons[t]) if t in invalid else ''])
complete=[(t,v) for t,v in sorted(forces.items()) if t>=1000000000 and len(v)==4 and t not in invalid]
report={'scope':'observed event forces only; missing events are not zero; not acceptance','counts':dict(counts),'wheels':wheels,'four_wheel_observed_samples':len(complete),'errors':errors,'error_counts':dict(error_counts),'invalid_timestamps':sorted(invalid),'sensor_status':sensor_status,'other_contacts':other_contacts,'status':'BLOCKED: no per-step sensor liveness / no-contact heartbeat'}
if complete:
    report['observed_common_duration_s']=(complete[-1][0]-complete[0][0])/1e9
    report['mean_observed_force_N']={w:sum(v[w] for t,v in complete)/len(complete) for w in wheels}
Path('results/wheel_force_observed.json').write_text(json.dumps(report,indent=2))
# Preserve the legacy diagnostic and synthetic regression path. Actual producer
# evidence is mandatory when requested by the physical workflow.
if os.environ.get('WINTER_REQUIRE_DIRECT')=='1':
    direct_errors=[]
    direct_rows={}
    producer_points={}
    producer_world=None
    run=os.environ.get('WINTER_RUN_ID')
    inverse={v:k for k,v in identity.items()}
    wheel_ids={identity.get('tt02_bumperless::'+e['link']+'::'+e['collision']):e['link'] for e in wheel_entries}
    gid=identity.get(ground)
    active=None
    prev=None
    def require(ok,reason):
        if not ok:raise ValueError(reason)
    try:
        require(run and gid and None not in wheel_ids and not errors,'invalid identity or event evidence')
        with Path('results/physics_steps.log').open() as stream:
            for line in stream:
                p=line.split()
                if not p:raise ValueError('blank producer row')
                if p[0]=='STEP':
                    require(active is None and len(p)==14 and p[1]==run,'invalid producer frame')
                    i,t,world,nworld,stepped,supported,acquired,completed,raw,mapped,processed=map(int,p[2:13])
                    require(i>0 and t>0 and world>0 and nworld==1 and world==stepped and (supported,acquired,completed)==(1,1,1) and raw==mapped and processed>=len(manifest) and p[13]=='COMPLETE','incomplete producer step')
                    require(prev is None or (i==prev[0]+1 and t==prev[1]+1000000),'producer gap or duplicate')
                    require(t not in direct_rows,'duplicate producer time')
                    require(producer_world is None or producer_world==world,'world changed')
                    producer_world=world
                    require(t==i*1000000,'iteration/time mismatch')
                    active=[i,t,raw,0,set(),dict.fromkeys(wheels,0.),set(),defaultdict(list)]
                elif p[0]=='POINT':
                    require(active is not None and len(p)==13,'invalid producer point')
                    x,y=map(int,p[1:3]);v=list(map(float,p[3:]))
                    require(x!=y and x in inverse and y in inverse and all(map(math.isfinite,v)) and abs(math.hypot(*v[3:6])-1)<=.02,'invalid point values or IDs')
                    sig=(min(x,y),max(x,y),*v[:3])
                    require(sig not in active[4],'duplicate physical point')
                    active[4].add(sig);active[3]+=1
                    for owner,other,sign in [(x,y,1),(y,x,-1)]:
                        active[7][owner].append((other,*v[:3],*(sign*k for k in v[3:9]),v[9]))
                    if gid in (x,y):
                        other=y if x==gid else x
                        require(other in wheel_ids,'non-tread ground contact: '+inverse[other])
                        z=v[8]*(1 if x==other else -1)
                        require(active[1]<1000000000 or z>=0,'negative settled support')
                        active[5][wheel_ids[other]]+=z
                        active[6].add(wheel_ids[other])
                elif p==['END_STEP']:
                    require(active is not None and active[2]==active[3],'incomplete point count')
                    i,t,_,_,_,values,contacted,points=active
                    producer_points[t]=points
                    direct_rows[t]=(values,contacted)
                    prev=(i,t);active=None
                else:raise ValueError('unknown producer record')
        require(active is None and bool(direct_rows),'missing or incomplete producer evidence')
    except (OSError,ValueError,TypeError,KeyError) as e:direct_errors.append(str(e))
    # A zero is a measured absence only in a complete producer frame.
    with open('results/wheel_force_direct.csv','w',newline='') as f:
        out=csv.writer(f);out.writerow(['sim_time_ns',*wheels,'total_N','contacted_wheels'])
        for t,(v,contacted) in direct_rows.items():out.writerow([t,*[v[k] for k in wheels],sum(v.values()),len(contacted)])
    # Compare every ECM snapshot, then each asynchronous Transport event to
    # the ECM snapshot at its exact timestamp. Absence of an event is not zero.
    cross={'ecm_snapshots':0,'ecm_points':0,'transport_messages':0,'transport_points':0,'ecm_exact':0,'ecm_retained':0,'ecm_mismatch':0,'transport_mismatch':0,'max_abs_delta':[0.]*10,'examples':[]}
    def mismatch(kind,t,e,reason):
        cross[kind+'_mismatch']+=1
        if len(cross['examples'])<20:cross['examples'].append([kind,t,e,reason])
    def point_rows(msg,owner,t=None):
        rows=[]
        for contact in msg.get('contact',[]):
            x=identity[name(single(contact,'collision1'))];y=identity[name(single(contact,'collision2'))]
            require(owner in (x,y),'unrelated contact owner')
            if t is not None:
                if 'header' in contact:require(stamp(contact)==t,'inner stamp mismatch')
                if 'time' in contact:require(time_ns(single(contact,'time'))==t,'inner time mismatch')
            ps,ns_,ws,ds=(contact.get(k,[]) for k in ('position','normal','wrench','depth'))
            require(len(ps)==len(ns_)==len(ws)==len(ds)>0,'point array mismatch')
            sign=1 if x==owner else -1
            for p,n,w,d in zip(ps,ns_,ws,ds):
                normal=vec(n);force1=vec(single(single(w,'body_1_wrench'),'force'));force2=vec(single(single(w,'body_2_wrench'),'force'))
                require(all(a==-b for a,b in zip(force1,force2)),'nonopposite force')
                depth=float(d)
                require(math.isfinite(depth) and abs(math.hypot(*normal)-1)<=.02,'invalid depth or normal')
                rows.append((y if sign==1 else x,*vec(p),*(sign*k for k in normal),*(force1 if sign==1 else force2),depth))
        require(len({r[:4] for r in rows})==len(rows),'duplicate point')
        return sorted(rows)
    sensor_ids={identity.get('tt02_bumperless::'+e['link']+'::'+e['collision']) for e in manifest}
    ecm_nonempty={}
    previous_ecm={}
    limits=[1e-6]*9+[1e-9] # gz-sim8_8.16.0 PhysicsPrivate::contactsEql
    try:
        require(not direct_errors,'producer invalid')
        current_t=None;owners=set();body=None;owner=None;declared=0
        with Path('results/ecs_contacts.log').open() as f:
            for line in f:
                if line.startswith('STEP '):
                    require(body is None,'truncated ECM snapshot')
                    m=re.fullmatch(r'STEP (\d+) (\d+) (\d+) (\d+) "(.*)" (MISSING_COMPONENT|ECS_SNAPSHOT (\d+))\n',line)
                    require(m is not None,'invalid ECM header')
                    i,t,owner,parent=map(int,m.group(1,2,3,4))
                    require(t in producer_points and t==i*1000000,'ECM time outside producer')
                    require(owner in inverse and inverse[owner].split('::')[-1]==m[5],'ECM owner mismatch')
                    if t!=current_t:
                        if current_t is not None:require(owners==set(inverse),'incomplete ECM inventory')
                        require(current_t is None or t==current_t+1000000,'ECM step gap')
                        if current_t is None:require(t==next(iter(producer_points)),'ECM start mismatch')
                        current_t=t;owners=set()
                    require(owner not in owners,'duplicate ECM snapshot');owners.add(owner)
                    if m[6]=='MISSING_COMPONENT':
                        require(owner not in sensor_ids,'missing sensor component')
                    else:
                        require(owner in sensor_ids,'unexpected sensor component')
                        declared=int(m[7]);body=[]
                elif line=='END_SNAPSHOT\n':
                    require(body is not None,'orphan snapshot end')
                    msg=ns['parse'](''.join(body)) if body else {}
                    require(len(msg.get('contact',[]))==declared,'ECM contact count mismatch')
                    actual=point_rows(msg,owner)
                    expected=sorted(producer_points[current_t].get(owner,[]))
                    cross['ecm_snapshots']+=1;cross['ecm_points']+=len(actual)
                    if actual:ecm_nonempty[(current_t,owner)]=actual
                    if actual==expected:cross['ecm_exact']+=1
                    else:
                        delta=match_points(actual,expected,limits)
                        # Nonexact snapshots must demonstrably retain the prior ECM payload.
                        if delta is not None and owner in previous_ecm and actual==previous_ecm[owner]:
                            cross['ecm_retained']+=1
                            cross['max_abs_delta']=[max(a,b) for a,b in zip(cross['max_abs_delta'],delta)]
                        else:
                            mismatch('ecm',current_t,owner,'not an exact update or permitted retained snapshot')
                    previous_ecm[owner]=actual
                    body=None
                else:
                    require(body is not None,'unexpected ECM line');body.append(line)
        require(body is None and owners==set(inverse) and current_t==next(reversed(producer_points)),'ECM end mismatch')
        observed=set()
        for entry in manifest:
            owner=identity['tt02_bumperless::'+entry['link']+'::'+entry['collision']]
            topic=entry['topic'];path=Path('results/topics')/(topic.replace('/','_')+'.log')
            require(path.is_file(),'missing transport file')
            previous=-1
            for msg in ns['messages'](topic):
                t=stamp(msg);require(t>=previous and t in producer_points,'transport time mismatch');previous=t
                actual=point_rows(msg,owner,t)
                expected=ecm_nonempty.get((t,owner),[])
                cross['transport_messages']+=1;cross['transport_points']+=len(actual)
                if actual!=expected:mismatch('transport',t,owner,'transport differs from ECM')
                if actual:observed.add((t,owner))
        cross['missing_transport_events']=len(set(ecm_nonempty)-observed)
        cross['expected_nonempty_ecm']=len(ecm_nonempty)
        require(cross['transport_messages']>0,'no transport evidence')
        require(cross['ecm_mismatch']==0 and cross['transport_mismatch']==0,'quantitative cross-check mismatch')
        require(cross['missing_transport_events']==0,'transport events missing')
    except (OSError,ValueError,TypeError,KeyError,AttributeError) as e:direct_errors.append('cross-check: '+str(e))
    cross['status']='PASS' if not direct_errors else 'FAIL'
    Path('results/contact_crosscheck.json').write_text(json.dumps(cross,indent=2))
    print(json.dumps(cross,indent=2))
    report_direct={'crosscheck':cross,'scope':'producer contact evidence; not independent acceptance','errors':direct_errors,'samples':len(direct_rows),'run_id':run,'wheels':wheels}
    Path('results/wheel_force_direct.json').write_text(json.dumps(report_direct,indent=2))
    errors.extend(direct_errors)
print(json.dumps(report,indent=2))
# Diagnostics are retained even when validation fails.
raise SystemExit(bool(errors))
