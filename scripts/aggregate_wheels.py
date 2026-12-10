#!/usr/bin/env python3
"""Diagnostic only: asynchronous event streams cannot prove absence of contact."""
import ast, csv, json, math, re
from collections import defaultdict
from pathlib import Path
# Reuse the existing parser definitions without executing the evidence checker.
source=ast.parse(Path('scripts/check_stage1_evidence.py').read_text())
parser_nodes=[n for n in source.body if isinstance(n,ast.FunctionDef) and n.name in ('parse','messages','num','vector')]
ns={'re':re,'math':math,'root':Path('results/topics'),'errors':[],'token':re.compile(r'"(?:\\.|[^"\\])*"|[{}:]|[^\s{}:]+')}
exec(compile(ast.Module(body=parser_nodes,type_ignores=[]),'<parser>','exec'),ns)
errors=ns['errors']
manifest=json.loads(Path('results/contact_manifest.json').read_text())
wheel_entries=[x for x in manifest if x['wheel']]
forces=defaultdict(lambda:defaultdict(float))
seen={}
counts=defaultdict(int)
ground='ground::ground_link::floor_collision'
def single(obj,k):
    v=obj.get(k,[])
    if len(v)!=1:raise ValueError('expected one '+k)
    return v[0]
def stamp(msg):
    t=single(single(msg,'header'),'stamp')
    def integer(k):
        v=t.get(k,['0'])
        if len(v)!=1 or not re.fullmatch(r'\d+',v[0]):raise ValueError('invalid timestamp')
        return int(v[0])
    sec,nsec=integer('sec'),integer('nsec')
    if nsec>=1000000000:raise ValueError('invalid nsec')
    return sec*1000000000+nsec
def name(obj):
    if isinstance(obj,dict):obj=single(obj,'name')
    return obj.removeprefix('bench::')
def vec(obj):
    return tuple(ns['num'](obj,k,0.) for k in ('x','y','z'))
for entry in wheel_entries:
    topic=entry['topic']; link=entry['link']
    expected='tt02_bumperless::'+link+'::'+entry['collision']
    for msg in ns['messages'](topic):
        try:
            t=stamp(msg)
            signature=json.dumps(msg,sort_keys=True)
            key=(topic,t)
            if key in seen:
                if seen[key]!=signature:raise ValueError('conflicting repeated message')
                counts['duplicate_messages']+=1;continue
            seen[key]=signature
            counts['messages']+=1
            for c in msg.get('contact',[]):
                a,b=name(single(c,'collision1')),name(single(c,'collision2'))
                if {a,b}!={expected,ground}:continue
                ps,ns_,ws=(c.get(k,[]) for k in ('position','normal','wrench'))
                if not len(ps)==len(ns_)==len(ws) or not ws:raise ValueError('contact array mismatch')
                local=set()
                for p,n,w in zip(ps,ns_,ws):
                    point,normal=vec(p),vec(n)
                    if abs(math.hypot(*normal)-1)>.02:raise ValueError('invalid normal')
                    bw=single(w,'body_1_wrench' if a==expected else 'body_2_wrench')
                    force=vec(single(bw,'force'))
                    sig=(point,normal,force)
                    if sig in local:raise ValueError('duplicate contact point within collision pair')
                    local.add(sig)
                    if t>=1000000000 and force[2]<0:raise ValueError('negative vertical support')
                    forces[t][link]+=force[2]
                    counts['points']+=1
        except (ValueError,TypeError,KeyError,AttributeError) as e:
            errors.append(topic+': '+str(e))
wheels=sorted({e['link'] for e in wheel_entries})
with open('results/wheel_force_observed.csv','w',newline='') as f:
    writer=csv.writer(f);writer.writerow(['sim_time_ns',*wheels,'observed_total_N','observed_wheels'])
    for t,values in sorted(forces.items()):
        writer.writerow([t,*[values.get(w,'') for w in wheels],sum(values.values()),len(values)])
complete=[(t,v) for t,v in sorted(forces.items()) if t>=1000000000 and len(v)==4]
report={'scope':'observed event forces only; missing events are not zero; not acceptance','counts':dict(counts),'wheels':wheels,'four_wheel_observed_samples':len(complete),'errors':errors,'status':'BLOCKED: no per-step sensor liveness / no-contact heartbeat'}
if complete:
    report['observed_common_duration_s']=(complete[-1][0]-complete[0][0])/1e9
    report['mean_observed_force_N']={w:sum(v[w] for t,v in complete)/len(complete) for w in wheels}
Path('results/wheel_force_observed.json').write_text(json.dumps(report,indent=2))
print(json.dumps(report,indent=2))
# Preserve diagnostics; authoritative checker still rejects unvalidated compound data.
