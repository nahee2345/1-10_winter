"""Opt-in scripted obstacles; never feed route/truth to ego control."""
import argparse,bisect,csv,json,math
from pathlib import Path
import xml.etree.ElementTree as E

TARGETS=(("traffic_1",6.,3.,".8 .15 .1 1"),("traffic_2",35.,5.,".1 .35 .8 1"),("traffic_3",65.,7.,".9 .6 .1 1"))

def add(parent,tag,text=None,**attrs):
    e=E.SubElement(parent,tag,attrs)
    if text is not None:e.text=str(text)
    return e

def route(points):
    clean=[]
    for p in points:
        if not clean or math.dist(clean[-1],p)>1e-8:clean.append(p)
    if len(clean)<3:raise ValueError("short route")
    i=min(range(len(clean)),key=lambda i:math.hypot(*clean[i]))
    clean=clean[i:]+clean[:i]
    if math.hypot(*clean[0])>.01:raise ValueError("route does not start at ego spawn")
    if math.dist(clean[0],clean[-1])<1e-8:clean.pop()
    clean.append(clean[0]);s=[0.]
    for a,b in zip(clean,clean[1:]):s.append(s[-1]+math.dist(a,b))
    if not 90<s[-1]<110:raise ValueError("unexpected route length")
    return s,clean

def sample(s,p,d):
    d%=s[-1];i=bisect.bisect_right(s,d)-1
    a,b=p[i],p[i+1];f=(d-s[i])/(s[i+1]-s[i])
    return a[0]+f*(b[0]-a[0]),a[1]+f*(b[1]-a[1]),math.atan2(b[1]-a[1],b[0]-a[0])

def box(parent,name,pose,size,color=None):
    e=add(parent,"visual" if color else "collision",name=name)
    add(e,"pose",pose);g=add(e,"geometry");add(add(g,"box"),"size",size)
    if color:
        m=add(e,"material");add(m,"ambient",color);add(m,"diffuse",color)

def target(world,name,pose,color):
    model=add(world,"model",name=name)
    add(model,"static","true")
    x,y,yaw=pose;add(model,"pose",f"{x} {y} 0 0 0 {yaw}")
    l=add(model,"link",name="body")
    # Simplified obstacle envelope, rear-axle guide origin. Scan plane crosses body.
    # Regulation Article 23: conservative maximum external envelope.
    box(l,"body_collision",".1285 0 .15 0 0 0",".500 .250 .300")
    box(l,"body_visual",".1285 0 .15 0 0 0",".500 .250 .300",color)
    for x in (0.,.257):
        for y in (-.081,.081):
            v=add(l,"visual",name=f"wheel_{x}_{y}")
            add(v,"pose",f"{x} {y} .0335 1.57079632679 0 0")
            c=add(add(v,"geometry"),"cylinder");add(c,"radius",".0335");add(c,"length",".027")
            m=add(v,"material");add(m,"ambient",".08 .08 .08 1");add(m,"diffuse",".08 .08 .08 1")

def configure(out,plugin):
    with (out/"lane_reference.csv").open() as f:
        p=[(float(r["x"]),float(r["y"])) for r in csv.DictReader(f)]
    s,p=route(p)
    routefile=(out/"traffic_route.csv").resolve()
    with routefile.open("w") as f:
        csv.writer(f).writerows((d,*xy) for d,xy in zip(s,p))
    worldfile=out/"moving_oval.sdf";tree=E.parse(worldfile);w=tree.find("world")
    ego=w.find("model[@name='tt02_bumperless']")
    l=ego.find("link[@name='base_link']")
    if l.find("sensor[@name='c1_test']") is not None:raise ValueError("already configured")
    sensor=add(l,"sensor",name="c1_test",type="gpu_lidar")
    # Rear axle origin, nominal spawn z=.0355; C1 plane 104.8mm above ground.
    add(sensor,"pose",".225 0 .0693 0 0 0")
    add(sensor,"always_on","true");add(sensor,"update_rate","10");add(sensor,"topic","/lidar/c1/scan")
    add(sensor,"visualize","false")
    ray=add(sensor,"lidar");h=add(add(ray,"scan"),"horizontal")
    add(h,"samples","500");add(h,"resolution","1");add(h,"min_angle",str(-math.pi));add(h,"max_angle",str(math.pi-2*math.pi/500))
    r=add(ray,"range");add(r,"min",".05");add(r,"max","12");add(r,"resolution",".001")
    for name,d,kmh,color in TARGETS:target(w,name,sample(s,p,d),color)
    system=add(w,"plugin",filename=str(plugin.resolve()),name="tt02::ScriptedTraffic")
    add(system,"route",str(routefile));add(system,"truth",str((out/"traffic_truth.csv").resolve()))
    for name,d,kmh,_ in TARGETS:
        a=add(system,"target");add(a,"name",name);add(a,"offset",d);add(a,"speed",kmh/3.6)
    E.indent(tree);tree.write(worldfile,encoding="utf-8",xml_declaration=True)
    meta=dict(mode="scripted_traffic",route_length_m=s[-1],guide="right",targets=[dict(name=n,offset_m=d,target_kmh=v) for n,d,v,_ in TARGETS],
        minimum_station_gap_m=1.2,target_envelope_m=[.500,.250,.300],c1_topic="/lidar/c1/scan",c1_mount_m=[.225,0,.1048],c1_ideal=True,traffic_truth_evaluation_only=True)
    (out/"traffic_manifest.json").write_text(json.dumps(meta,indent=2))
    print(json.dumps(meta,indent=2))

if __name__=="__main__":
    a=argparse.ArgumentParser();a.add_argument("out",type=Path);a.add_argument("plugin",type=Path);args=a.parse_args()
    configure(args.out,args.plugin)
