#!/usr/bin/env python3
"""Diagnostic only: asynchronous event streams cannot prove absence of contact."""
import ast, csv, json, math, re, hashlib
import xml.etree.ElementTree as ET
from collections import defaultdict
from pathlib import Path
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
print(json.dumps(report,indent=2))
# Diagnostics are retained even when validation fails.
raise SystemExit(bool(errors))
