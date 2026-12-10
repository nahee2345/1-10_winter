#!/usr/bin/env python3
"""Reconstructed synthetic regression inputs, never Gazebo measurements."""
import csv, hashlib, json, shutil, subprocess, sys, tempfile, time
from pathlib import Path
import xml.etree.ElementTree as E
ROOT=Path(__file__).resolve().parents[1]
OUT=ROOT/'results/regression'
OUT.mkdir(parents=True,exist_ok=True)
def header(i):return 'header {\n stamp { sec: %d nsec: %d }\n}\n'%(i//10,i%10*100000000)
def write(p,s):p.parent.mkdir(parents=True,exist_ok=True);p.write_text(s)
def log(d,t):return d/'results/topics'/(t.replace('/','_')+'.log')
def contact(a,b,f=2.793,x='.01',nested=False,reverse=False,extra='',ids=None):
    if reverse:a,b=b,a
    def obj(k,n):
        return k+' { name: "'+n+'"'+(' id: '+str(ids[n]) if ids else '')+' }\n' if nested or ids else k+': "'+n+'"\n'
    return 'contact {\n'+obj('collision1',a)+obj('collision2',b)+extra+'position { x: '+x+' }\nnormal { z: 1 }\nwrench { '+('body_2_wrench' if reverse else 'body_1_wrench')+' { force { z: '+str(f)+' } } }\n}\n'
GROUND='ground::ground_link::floor_collision'
def name(e):return 'tt02_bumperless::'+e['link']+'::'+e['collision']
def setup(d,mode):
    for f in ('generate_model.py','check_stage1_evidence.py','aggregate_wheels.py'):
        p=d/'scripts'/f;p.parent.mkdir(exist_ok=True);shutil.copy(ROOT/'scripts'/f,p)
    subprocess.run([sys.executable,'scripts/generate_model.py','--mass','bare','--collision',mode],cwd=d,check=True,stdout=subprocess.DEVNULL)
    m=json.loads((d/'results/contact_manifest.json').read_text())
    joints=E.parse(d/'models/tt02_bumperless/model.sdf').getroot().findall('model/joint')
    return m,joints
def fixture(d,m,joints):
    T=range(141)
    write(log(d,'/world/bench/stats'),''.join('sim_time { sec: %d nsec: %d }\n'%(i//10,i%10*100000000) for i in T))
    def stream(t,fn):write(log(d,t),''.join(header(i)+fn(i) for i in T))
    stream('/world/bench/pose/info',lambda i:'pose { name: "tt02_bumperless" position { z: .0335 } orientation { w: 1 } }\n')
    stream('/evaluation/odometry',lambda i:'twist { linear { x: 0 } angular {} }\n')
    stream('/evaluation/imu',lambda i:'linear_acceleration { z: 9.8 }\nangular_velocity {}\norientation { w: 1 }\n')
    def jointstr(j):
        s='joint { name: "'+j.get('name')+'" parent: "'+j.findtext('parent')+'" child: "'+j.findtext('child')+'"'
        if j.get('type')=='revolute':
            s+=' axis1 { position: 0 velocity: 0 limit_lower: '+j.findtext('axis/limit/lower','-inf')+' limit_upper: '+j.findtext('axis/limit/upper','inf')+' }'
        return s+' }\n'
    stream('/evaluation/joints',lambda i:''.join(map(jointstr,joints)))
    for e in m:stream(e['topic'],lambda i:contact(name(e),GROUND) if e['wheel'] else '')
def edit(p,old,new,once=False):
    s=p.read_text()
    if old not in s:raise ValueError('missing mutation target '+old)
    p.write_text(s.replace(old,new,1 if once else -1))
def shift(p):
    import re
    p.write_text(re.sub(r'sec: (\d+)',lambda m:'sec: '+str(int(m[1])+100) if not m.string[max(0,m.start()-1):m.start()]=='n' else m[0],p.read_text()))
def mutate(n,d,m,joints):
    pose=log(d,'/world/bench/pose/info');odom=log(d,'/evaluation/odometry');imu=log(d,'/evaluation/imu');clock=log(d,'/world/bench/stats');joint=log(d,'/evaluation/joints')
    wheels=[e for e in m if e['wheel']];others=[e for e in m if not e['wheel']];w=log(d,wheels[0]['topic']);o=log(d,others[0]['topic'])
    mp=d/'results/contact_manifest.json';world=d/'worlds/bench.sdf'
    import re
    def chunks(p):return re.split(r'(?=^header \{)',p.read_text(),flags=re.M)[1:]
    def change(p,i,fn):
        a=chunks(p);a[i]=fn(a[i]);p.write_text(''.join(a))
    def force(p,z):edit(p,'z: 2.793','z: '+str(z))
    def jline(s,fn,which='steer'):
        return re.sub(r'^joint \{[^\n]*'+which+r'[^\n]*\n',lambda match:fn(match.group(0)),s,count=1,flags=re.M)
    if n==1:
        for p in (d/'results/topics').glob('*.log'):
            p.write_text(''.join(chunks(p)[:91]) if p!=clock else ''.join(p.read_text().splitlines(True)[:91]))
    elif n in (2,3,5,9,15):{2:pose,3:w,5:odom,9:imu,15:o}[n].unlink()
    elif n==4:joint.write_text(re.sub(r'^joint \{ name: "'+re.escape(joints[0].get('name'))+r'"[^\n]*\n','',joint.read_text(),flags=re.M))
    elif n==6:clock.write_text(''.join(reversed(clock.read_text().splitlines(True))))
    elif n==7:edit(odom,'x: 0','x: nan',True)
    elif n==8:pass # baseline spin limits already use +/-inf
    elif n==10:edit(odom,'linear { x: 0 } angular {}','')
    elif n==11:joint.write_text(re.sub(r' axis1 \{[^}]*\}','',joint.read_text()))
    elif n==12:w.write_text(''.join(header(i)+'contact { collision1: "'+name(wheels[0])+'" collision2: "'+GROUND+'" }\n' for i in range(141)))
    elif n==13:edit(imu,'z: 9.8','z: inf',True)
    elif n==14:clock.write_text(''.join(clock.read_text().splitlines(True)[::10]))
    elif n==16:change(imu,50,lambda s:'garbage\n')
    elif n==17:change(pose,50,lambda s:header(50)+'pose { name: "wrong" }\n')
    elif n==18:edit(pose,'orientation { w: 1 }','orientation { x: 0 y: 0 z: 0 w: 0 }',True)
    elif n==19:w.write_text(''.join(header(i)+contact(name(wheels[0]),'other::wall',0) for i in range(141)))
    elif n==20:change(odom,50,lambda s:s.replace(header(50),'header {}\n'))
    elif n in (21,28,33,34,37):
        def alter(s):
            if n in (21,28):return re.sub(r'limit_upper: [^ }]+','limit_upper: inf',s)
            if n==33:return re.sub(r'limit_lower: [^ }]+ limit_upper: [^ }]+','limit_lower: -10 limit_upper: 10',s)
            if n==34:return s.replace('position: 0','position: 2')
            return re.sub(r' axis1 \{[^}]*\}','',s)
        if n==21:
            joint.write_text(''.join(jline(chunk,alter) for chunk in chunks(joint)))
        else:change(joint,50,lambda s:jline(s,alter))
    elif n==22:edit(odom,'linear { x: 0 }','linear {}')
    elif n==23:shift(odom)
    elif n==24:mp.write_text(json.dumps(m+[m[0]]))
    elif n==25:w.write_text(''.join(header(i)+contact(name(wheels[0]),GROUND,nested=True) for i in range(141)))
    elif n==26:force(w,-2.793)
    elif n==27:
        for e in wheels:force(log(d,e['topic']),250)
    elif n==29:w.write_text(''.join(header(i)+contact(name(wheels[0]),GROUND,reverse=True) for i in range(141)))
    elif n==30:
        for e in wheels:shift(log(d,e['topic']))
    elif n==31:force(w,0);force(log(d,wheels[1]['topic']),5.586)
    elif n==32:change(w,50,lambda s:s.replace('2.793','1000')+s)
    elif n==35:w.write_text(''.join(chunks(w)[:20]+chunks(w)[120:]))
    elif n in (36,50):change(w,50,lambda s:s+contact(name(wheels[0]),GROUND,x='.010' if n==50 else '.01'))
    elif n==38:change(w,50,lambda s:s.replace('normal { z: 1 }','normal { z: 1 }\nnormal { z: 1 }'))
    elif n==39:edit(world,'0 0 -9.8','0 0 -5')
    elif n==40:edit(odom,'x: 0','x: 0 x: 50',True)
    elif n==41:edit(clock,'nsec: 0','nsec: 1000000000',True)
    elif n==42:w.write_text(''.join(header(i)+contact(name(wheels[0]),GROUND,1.0)+contact(name(wheels[0]),GROUND,1.793,x='.02') for i in range(141)))
    elif n==43:
        for j in joints:
            if j.get('type')=='fixed':joint.write_text(re.sub(r'^joint \{ name: "'+re.escape(j.get('name'))+r'"[^\n]*\n','',joint.read_text(),flags=re.M))
    elif n==44:edit(w,'x: .01','x: junk',True)
    elif n==45:edit(w,'normal { z: 1 }','normal {}',True)
    elif n==46:edit(odom,'linear { x: 0 }','linear { x: 0 } linear {}',True)
    elif n==47:edit(w,'body_1_wrench { force { z: 2.793 } }','body_1_wrench { force { z: 2.793 } } body_1_wrench { force { z: 2.793 } }',True)
    elif n==48:edit(world,'0 0 -9.8','0 -9.8')
    elif n==49:
        for e in others:shift(log(d,e['topic']))
    elif n==51:change(w,50,lambda s:s+contact(name(wheels[0]),GROUND,'junk',x='.02'))
    elif n==52:
        fixed=next(j for j in joints if j.get('type')=='fixed')
        change(joint,50,lambda s:s.replace('name: "'+fixed.get('name')+'" parent: "'+fixed.findtext('parent')+'" child: "'+fixed.findtext('child')+'"','name: "'+fixed.get('name')+'" parent: "wrong_parent" child: "wrong_child"'))
    elif n==53:change(o,50,lambda s:s+contact('other_robot','wall',0))
    elif n==54:change(odom,50,lambda s:s.replace('x: 0','x: 50'))
    else:raise ValueError(n)
def aggregate_fixture(d,m,n):
    wheels=[e for e in m if e['wheel']]
    selected=[]
    for link in sorted({e['link'] for e in wheels}):selected+= [e for e in wheels if e['link']==link][:2]
    ids={name(e):i+100 for i,e in enumerate(m)};ids[GROUND]=1
    write(d/'results/collision_identity.json',json.dumps([{'name':k,'id':v} for k,v in ids.items()]))
    for e in wheels:write(log(d,e['topic']),'')
    e=selected[0];p=log(d,e['topic']);a=name(e)
    def msg(i=20,f=1,x='.01',extra='',mapping=ids):return header(i)+contact(a,GROUND,f,x,ids=mapping,extra=extra)
    for e in selected:write(log(d,e['topic']),header(20)+contact(name(e),GROUND,1,ids=ids))
    if n==56:p.write_text(msg()+msg())
    elif n==57:p.unlink()
    elif n==58:p.write_text(msg()+contact(a,GROUND,1,ids=ids))
    elif n==59:p.write_text(msg()+contact(a,GROUND,2,ids=ids))
    elif n==60:p.write_text(msg()+contact(a,GROUND,'junk',x='.02',ids=ids))
    elif n==61:p.write_text(msg(30)+msg(20))
    elif n==68:p.write_text(''.join(msg(i) for i in range(20,3020))+msg(20))
    elif n==62:p.write_text(msg(mapping=dict(ids,**{a:99999})))
    elif n==63:p.write_text(msg(extra='time { sec: 3 }\n'))
    elif n==64:p.write_text(msg()+msg(f=2))
    elif n==65:p.write_text(header(20)+contact('unrelated','wall',1))
    elif n==66:(d/'results/contact_manifest.json').write_text(json.dumps(m+[m[0]]))
    elif n==67:p.write_text(msg(30,'junk'))
    elif n==69:(d/'results/collision_identity.json').unlink()
    elif n==70:
        path=d/'results/collision_identity.json';data=json.loads(path.read_text());data.append({'name':a,'id':99999});path.write_text(json.dumps(data))
    elif n==71:p.write_text(msg(extra='time { sec: 2 nsec: 1000000000 }\n'))
    elif n==72:
        for e in selected:write(log(d,e['topic']),''.join(header(i)+contact(name(e),GROUND,1,ids=ids) for i in range(20,20020)))
    elif n!=55:raise ValueError(n)
def run(d,n,kind):
    script='check_stage1_evidence.py' if kind=='checker' else 'aggregate_wheels.py'
    report='evidence_summary.json' if kind=='checker' else 'wheel_force_observed.json'
    start=time.monotonic()
    p=subprocess.run(['/usr/bin/time','-f','%M','-o','rss.txt',sys.executable,'scripts/'+script],cwd=d,capture_output=True,text=True,timeout=180)
    data=json.loads((d/'results'/report).read_text()) if (d/'results'/report).exists() else {}
    errors=data.get('errors',[])
    allow=n in (0,8,22,25,29,42,55,56,72)
    expected='ALLOW' if allow else 'REJECT'
    normal=p.returncode==0 and not errors and bool(data)
    rejected=p.returncode==1 and bool(errors) and bool(data) and 'Traceback' not in p.stderr
    ok=normal if allow else rejected
    if kind=='aggregate':
        rows=list(csv.DictReader((d/'results/wheel_force_observed.csv').open())) if (d/'results/wheel_force_observed.csv').exists() else []
        if n in (55,56):ok=ok and len(rows)==1 and float(rows[0]['observed_total_N'])==8 and data.get('status','').startswith('BLOCKED')
        if n in (59,60,64,67):ok=ok and any(r['validity']=='INVALID' for r in rows)
        if n==67:ok=ok and any(r['sim_time_ns']=='3000000000' and r['validity']=='INVALID' for r in rows)
    return dict(number=n,kind=kind,expected=expected,actual='ALLOW' if normal else 'REJECT' if rejected else 'ERROR',passed=ok,returncode=p.returncode,errors=errors,stderr=p.stderr,seconds=time.monotonic()-start,rss_kib=int((d/'rss.txt').read_text().splitlines()[-1]),script_sha256=hashlib.sha256((d/'scripts'/script).read_bytes()).hexdigest())
def main():
    rows=[]
    with tempfile.TemporaryDirectory() as tmp:
        base=Path(tmp)
        for mode,nums in [('solid',range(55)),('compound16',range(55,73))]:
            template=base/mode;template.mkdir()
            m,joints=setup(template,mode)
            if mode=='solid':fixture(template,m,joints)
            for n in nums:
                if len(sys.argv)==3 and sys.argv[1]=='--case' and n!=int(sys.argv[2]):continue
                d=base/'case';shutil.copytree(template,d)
                try:
                    if mode=='solid' and n:mutate(n,d,m,joints)
                    elif mode!='solid':aggregate_fixture(d,m,n)
                    inputs={str(p.relative_to(d)):hashlib.sha256(p.read_bytes()).hexdigest() for p in sorted(d.rglob('*')) if p.is_file()}
                    r=run(d,n,'checker' if mode=='solid' else 'aggregate')
                    r['input_sha256']=inputs
                    r['reproduce']='python3 scripts/regression_stage1.py --case '+str(n)
                except Exception as exc:r=dict(number=n,passed=False,actual='HARNESS_ERROR',errors=[repr(exc)])
                rows.append(r);print(n,r.get('actual'),r['passed'],flush=True)
                shutil.rmtree(d)
                if n==0 and not r['passed']:break
            if rows and rows[-1]['number']==0 and not rows[-1]['passed']:break
    write(OUT/'results.json',json.dumps(rows,indent=2))
    keys=sorted(set().union(*(r.keys() for r in rows)))
    with (OUT/'results.csv').open('w',newline='') as f:
        w=csv.DictWriter(f,fieldnames=keys);w.writeheader();w.writerows(rows)
    return int(len(rows)!=(1 if len(sys.argv)==3 else 73) or not all(r['passed'] for r in rows))
if __name__=='__main__':sys.exit(main())
