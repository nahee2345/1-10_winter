"""Evaluation of direct physics contacts and true wheel link geometry; no controller inputs."""
import csv,json,math,statistics,os
from pathlib import Path
P=Path('results/integration')
W=('front_left_wheel','front_right_wheel','rear_left_wheel','rear_right_wheel')
def rows(name):
    with (P/name).open() as f:return list(csv.DictReader(f))
def mul(a,b):
    x,y,z,w=a;u,v,s,t=b
    return (w*u+x*t+y*s-z*v,w*v-x*s+y*t+z*u,w*s+x*v-y*u+z*t,w*t-x*u-y*v-z*s)
def conj(q):return (-q[0],-q[1],-q[2],q[3])
def rot(q,v):return mul(mul(q,(*v,0.)),conj(q))[:3]
def xyz(r):return tuple(float(r[k]) for k in ('x','y','z'))
def quat(r):return tuple(float(r[k]) for k in ('qx','qy','qz','qw'))
def summary(v):
    return dict(mean=statistics.mean(v),min=min(v),max=max(v),samples=len(v))
def anchor(d,name,local):
    a,q=d[name];return tuple(x+y for x,y in zip(a,rot(q,local)))
def geometry():
    by={}
    for r in rows('wheel_geometry.csv'):
        try:
            ts=int(r['ns']);a=xyz(r);q=quat(r)
            assert all(map(math.isfinite,(*a,*q))) and abs(math.hypot(*q)-1)<1e-5
        except (ValueError,TypeError,AssertionError):raise ValueError('invalid wheel pose')
        by.setdefault(ts,{})[r['name']]=(a,q)
    full=[(t,d) for t,d in sorted(by.items()) if all(n in d for n in ('base_link',*W))]
    assert len(full)>300,'insufficient simultaneous wheel geometry'
    end=full[-1][0];start=end-3_000_000_000
    assert start>2_000_000_000,'insufficient simulation duration'
    windows={'rest':(1_000_000_000,2_000_000_000),'turn':(start,end)}
    out={}
    wishbone=os.environ.get('MODEL')=='wishbone'
    for name,(lo,hi) in windows.items():
        samples={n:{k:[] for k in ('x_m','y_m','z_m','heading_deg','camber_deg')} for n in W}
        dims={k:[] for k in ('front_track_m','rear_track_m','wheelbase_m')}
        closure=[];travel=[]
        for t,d in full:
            if not lo<=t<=hi:continue
            a,q=d['base_link'];inverse=conj(q)
            positions={}
            for n in W:
                b,r=d[n]
                v=rot(inverse,tuple(y-x for x,y in zip(a,b)));positions[n]=v
                axis=rot(mul(inverse,r),(0.,1.,0.))
                values=(*v,math.degrees(math.atan2(-axis[0],axis[1])),math.degrees(math.asin(max(-1.,min(1.,axis[2])))))
                for k,value in zip(samples[n],values):samples[n][k].append(value)
            if wishbone:
                for n in W:
                    prefix=n.removesuffix('_wheel');s=1 if 'left' in n else -1
                    x=.257 if n.startswith('front') else 0.
                    travel.append(abs(positions[n][2]))
                    support=prefix+'_arm_support'
                    for level,h in (('lower',-.012),('upper',.015)):
                        arm=prefix+'_'+level+'_wishbone'
                        closure.append(math.dist(anchor(d,arm,(0.,-s*.014,0.)),anchor(d,'base_link',(x,s*.023,h))))
                        closure.append(math.dist(anchor(d,arm,(0.,s*.014,0.)),anchor(d,support,(0.,s*.014,h))))
            fl,fr,rl,rr=(positions[n] for n in W)
            dims['front_track_m'].append(fl[1]-fr[1]);dims['rear_track_m'].append(rl[1]-rr[1])
            dims['wheelbase_m'].append((fl[0]+fr[0]-rl[0]-rr[0])/2)
        assert len(dims['wheelbase_m'])>50,name
        out[name]={'wheel_geometry':{n:{k:summary(v) for k,v in d.items()} for n,d in samples.items()},
            'dimensions':{k:summary(v) for k,v in dims.items()}}
        if wishbone:
            out[name]['hinge_anchor_separation_m']=summary(closure)
            out[name]['wheel_vertical_travel_abs_m']=summary(travel)
    return windows,out
def contacts(windows):
    identity={int(r['id']):(r['model'],r['link'],r['collision']) for r in rows('contact_ids.csv')}
    assert len(identity)>100
    ground=[k for k,v in identity.items() if v==('ground','ground_link','floor_collision')]
    assert len(ground)==1;ground=ground[0]
    data={name:{'loads':{n:[] for n in W},'points':{n:0 for n in W},'non_tire_ground_points':0,'other_ground_links':{},'total':[]} for name in windows}
    active=None;last=None;complete=0;first_ns=None
    with (P/'physics_steps.log').open() as f:
        for line in f:
            p=line.split()
            if not p:raise ValueError('empty producer line')
            if p[0]=='STEP':
                assert active is None and len(p)==14 and p[1]==os.environ['WINTER_RUN_ID'] and p[-1]=='COMPLETE',p
                i,t,world,nworld,stepped,supported,acquired,done,raw,mapped,processed=map(int,p[2:13])
                assert world==stepped and nworld==1 and supported==acquired==done==1 and raw==mapped and processed>0
                assert t==i*1000000 and (last is None or (i==last[0]+1 and t==last[1]+1000000))
                active=[i,t,raw,0,{n:0. for n in W},{n:0 for n in W},{}]
            elif p[0]=='POINT':
                assert active is not None and len(p)==13,p
                a,b=map(int,p[1:3]);v=list(map(float,p[3:]))
                assert a in identity and b in identity and all(map(math.isfinite,v))
                active[3]+=1
                if ground in (a,b):
                    other=b if a==ground else a
                    model,link,collision=identity[other]
                    if model=='tt02_bumperless' and link in W and collision.startswith('tire_segment_'):
                        active[4][link]+=v[8]*(1 if a==other else -1);active[5][link]+=1
                    else:
                        key=model+'::'+link+'::'+collision;active[6][key]=active[6].get(key,0)+1
            elif p==['END_STEP']:
                assert active is not None and active[2]==active[3]
                i,t,_,_,loads,counts,other=active
                for name,(lo,hi) in windows.items():
                    if lo<=t<=hi:
                        d=data[name]
                        for n in W:d['loads'][n].append(loads[n]);d['points'][n]+=counts[n]
                        d['total'].append(sum(loads.values()))
                        d['non_tire_ground_points']+=sum(other.values())
                        for k,v in other.items():d['other_ground_links'][k]=d['other_ground_links'].get(k,0)+v
                if first_ns is None:first_ns=t
                last=(i,t);active=None;complete+=1
            else:raise ValueError('unknown producer record')
    assert active is None,'incomplete final producer frame'
    assert first_ns is not None and last is not None,'no complete producer frames'
    assert first_ns<=min(lo for lo,hi in windows.values()) and last[1]>=max(hi for lo,hi in windows.values()),'producer does not cover geometry windows'
    out={}
    for name,d in data.items():
        lo,hi=windows[name]
        expected=hi//1000000-(lo+999999)//1000000+1
        assert len(d['total'])==expected and expected>=800 and all(d['points'][n]>0 for n in W),(name,len(d['total']),expected)
        out[name]={'wheel_vertical_force_N':{n:summary(v) for n,v in d['loads'].items()},
            'total_tire_support_N':summary(d['total']),'wheel_contact_points':d['points'],
            'non_tire_ground_points':d['non_tire_ground_points'],'other_ground_links':d['other_ground_links']}
    return {'complete_physics_steps':complete,'windows':out}
windows,g=geometry()
c=contacts(windows)
report={'windows_ns':windows,'geometry':g,'direct_contacts':c,'scope':'actual physics producer forces and wheel link poses; heading/camber relative to chassis; no claim of contact-point velocity or independent ECM/transport cross-check'}
# Physical design gates (provisional, not official verification document changes).
checks={}
if os.environ.get('MODEL')=='wishbone':
    for phase in ('rest','turn'):
        a=g[phase];loads=c['windows'][phase]
        checks[phase]={
            'no_non_tire_ground_contact':loads['non_tire_ground_points']==0,
            'closed_loop_anchors':a['hinge_anchor_separation_m']['max']<=.0005,
            'bounded_compression':a['wheel_vertical_travel_abs_m']['max']<=.0055,
            'camber_stable':all(max(abs(v['camber_deg']['min']),abs(v['camber_deg']['max']))<=3 for v in a['wheel_geometry'].values()),
            'track_stable':all(max(abs(a['dimensions'][n]['min']-.162),abs(a['dimensions'][n]['max']-.162))<=.002 for n in ('front_track_m','rear_track_m')),
            'wheelbase_stable':max(abs(a['dimensions']['wheelbase_m']['min']-.257),abs(a['dimensions']['wheelbase_m']['max']-.257))<=.001,
            'mean_tire_support':abs(loads['total_tire_support_N']['mean']-29.4)<=1.47}
    # Wheel-plane heading, not just the relative steering joint.
    direction=int(os.environ.get('TURN_SIGN','1'))
    w=g['turn']['wheel_geometry']
    inner='front_left_wheel' if direction>0 else 'front_right_wheel'
    outer='front_right_wheel' if direction>0 else 'front_left_wheel'
    checks['turn']['true_inner_heading']=abs(direction*w[inner]['heading_deg']['mean']-32.5685)<=1.5
    checks['turn']['true_outer_heading']=abs(direction*w[outer]['heading_deg']['mean']-24.4842)<=1.5
report['physical_checks']=checks
(P/'wheel_geometry_load_report.json').write_text(json.dumps(report,indent=2))
print(json.dumps(report,indent=2),flush=True)

assert all(all(v.values()) for v in checks.values()),checks
