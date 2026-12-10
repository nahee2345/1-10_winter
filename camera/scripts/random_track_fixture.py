"""Seeded camera-only closed-loop fixture; evaluation truth is never a perception input."""
import argparse,json,math
from pathlib import Path
import numpy as np
from scipy.interpolate import CubicSpline
from scipy.spatial import cKDTree
from shapely.geometry import LineString, Polygon
import xml.etree.ElementTree as ET

def build(seed):
    rng=np.random.default_rng(seed)
    for attempt in range(80):
        t=np.linspace(0,2*np.pi,1201)
        a=rng.uniform(3.5,6.0);b=rng.uniform(2.6,4.5)
        phase=rng.uniform(0,2*np.pi)
        p=np.c_[a*np.cos(t)+rng.uniform(.2,.65)*np.cos(3*t+phase),b*np.sin(t)+rng.uniform(.15,.55)*np.sin(4*t+phase)]
        p[-1]=p[0]
        fit=CubicSpline(t,p,bc_type="periodic")
        d=fit(t,1);dd=fit(t,2);speed=np.linalg.norm(d,axis=1)
        if speed.min()<.1:continue
        k=np.cross(d,dd)/speed**3
        normal=np.column_stack((-d[:,1],d[:,0]))/speed[:,None]
        s=np.r_[0,np.cumsum(np.linalg.norm(np.diff(p,axis=0),axis=1))]
        # Central stripe always continuous. Side stripes branch and merge at zero offset.
        # Windows may occur on curved portions; taper is smooth.
        def side(start,end):
            u=(s/s[-1]-start)/(end-start)
            return np.where((u>=0)&(u<=1),np.minimum(1,np.maximum(0,np.minimum(u,1-u)*5)),0.)
        f1=side(.10+rng.uniform(0,.07),.66+rng.uniform(0,.07))
        f2=side(.30+rng.uniform(0,.07),.92+rng.uniform(0,.05))
        f1=f1*f1*(3-2*f1);f2=f2*f2*(3-2*f2)
        left=.45*f1;right=-.45*f2
        if np.min(1-(left+.225)*k)<.15 or np.min(1-(right-.225)*k)<.15:continue
        l=p+(left+.225)[:,None]*normal;r=p+(right-.225)[:,None]*normal
        road=Polygon(l[:-1], [r[:-1]]) if Polygon(l[:-1]).area>Polygon(r[:-1]).area else Polygon(r[:-1],[l[:-1]])
        if not road.is_valid or not LineString(p).is_simple:continue
        tracks=[p,p+left[:,None]*normal,p+right[:,None]*normal]
        active=[np.ones(len(p),bool),f1>0,f2>0]
        radii=[]
        for q,m in zip(tracks,active):
            v=np.gradient(q,t,axis=0);acc=np.gradient(v,t,axis=0)
            kk=np.abs(np.cross(v,acc))/np.maximum(np.linalg.norm(v,axis=1),1e-9)**3
            # exclude numerical seam; taper curvature remains included.
            sel=m.copy();sel[:3]=False;sel[-3:]=False
            radii.append(float(1/max(kk[sel].max(),1e-9)))
        if min(radii)<.5:continue
        return dict(seed=seed,attempt=attempt,center=p,normal=normal,s=s,left=left,right=right,
                    tracks=tracks,active=active,boundaries=[l,r],min_sampled_radius_m=radii)
    raise RuntimeError("no geometry accepted for seed "+str(seed))

def child(parent,tag,value=None,**attr):
    x=ET.SubElement(parent,tag,attr)
    if value is not None:x.text=str(value)
    return x

def mesh(path,lines,widths,color):
    # Joined strip triangles, one mesh per marking class. No segment-box gaps.
    vertices=[];faces=[]
    for q,width in zip(lines,widths):
        d=np.gradient(q,axis=0);n=np.c_[-d[:,1],d[:,0]]
        n/=np.maximum(np.linalg.norm(n,axis=1)[:,None],1e-12)
        base=len(vertices)
        for x,y in zip(q+n*width/2,q-n*width/2):
            vertices.extend([(x[0],x[1],.003),(y[0],y[1],.003)])
        for i in range(len(q)-1):
            j=base+2*i+1;faces.extend([(j,j+1,j+2),(j+1,j+3,j+2)])
    # Embed explicit material in OBJ; SDF visual material alone was ignored
    # for the original generated meshes in the recorded Gazebo run.
    rgb=" ".join(color.split()[:3])
    path.with_suffix(".mtl").write_text("newmtl stripe\nKa "+rgb+"\nKd "+rgb+"\nKs 0 0 0\nillum 1\nd 1\n")
    path.write_text("mtllib "+path.with_suffix(".mtl").name+"\n"+"".join("v %.7f %.7f %.7f\n"%v for v in vertices)+"vn 0 0 1\nusemtl stripe\n"+"".join("f %d//1 %d//1 %d//1\n"%f for f in faces))

def generate(seed,out,lighting="normal",obstacles=0,reverse=False,station=0.,polarity="bright"):
    out=Path(out).resolve();out.mkdir(parents=True,exist_ok=True)
    if not 0<=obstacles<=14 or not 0<=station<1:raise ValueError("invalid fixture settings")
    g=build(seed);rng=np.random.default_rng(seed+8102)
    template=Path(__file__).resolve().parents[1]/"worlds/camera_fixture.sdf"
    tree=ET.parse(template);world=tree.find("world")
    for m in list(world.findall("model")):
        if m.get("name")=="stripes":world.remove(m)
    floor=world.find("model[@name='floor']/link/visual")
    floor.find("pose").text="0 0 -0.015 0 0 0";floor.find("geometry/box/size").text="30 30 0.03"
    if polarity=="dark":
        for tag in ("ambient","diffuse"):floor.find("material/"+tag).text=".85 .85 .85 1"
    level={"dark":.12,"normal":.65,"bright":1.,"shadow":.45}[lighting]
    world.find("scene/ambient").text=f"{level/2} {level/2} {level/2} 1"
    world.find("light/diffuse").text=f"{level} {level} {level} 1"
    model=child(world,"model",name="random_markings");child(model,"static","true");link=child(model,"link",name="markings")
    def visual(name,lines,width,color):
        path=out/(name+".obj");mesh(path,lines,[width]*len(lines),color)
        v=child(link,"visual",name=name);geo=child(v,"geometry");m=child(geo,"mesh");child(m,"uri",path.as_uri())
        mat=child(v,"material");child(mat,"ambient",color);child(mat,"diffuse",color)
    white=[q[m] for q,m in zip(g["tracks"],g["active"])]
    visual("center",white,.03,"1 1 1 1" if polarity=="bright" else ".02 .02 .02 1")
    # Stripe centers 25 mm inward from nominal road edges.
    visual("yellow",[g["center"]+(g["left"]+.20)[:,None]*g["normal"],g["center"]+(g["right"]-.20)[:,None]*g["normal"]],.05,"1 .8 0 1")
    p=g["center"];idx=int(station*(len(p)-1));d=p[(idx+1)%(len(p)-1)]-p[idx];yaw=math.atan2(d[1],d[0])+ (math.pi if reverse else 0)
    world.find("model[@name='camera_fixture']/link/pose").text=f"{p[idx,0]} {p[idx,1]} .28 0 .6108652382 {yaw}"
    objects=[]
    candidates=np.linspace(0,len(p)-2,max(15,obstacles+2),dtype=int)
    candidates=[i for i in candidates if np.linalg.norm(p[i]-p[idx])>.65]
    for j,i in enumerate(rng.choice(candidates,size=min(obstacles,len(candidates)),replace=False)):
        q=p[i];angle=math.atan2(*(p[i+1]-q)[::-1])
        m=child(world,"model",name=f"occluder_{j}");child(m,"static","true");child(m,"pose",f"{q[0]} {q[1]} .09 0 0 {angle}")
        l=child(m,"link",name="body");v=child(l,"visual",name="body");child(child(child(v,"geometry"),"box"),"size",".40 .19 .18")
        mat=child(v,"material");color=["1 1 1 1","1 .8 0 1",".1 .1 .1 1"][j%3];child(mat,"ambient",color);child(mat,"diffuse",color)
        objects.append(dict(xy=q.tolist(),yaw=angle,color=color))
    if lighting=="shadow":
        # Elevated opaque panel casts a shadow; renderer effect must be measured.
        m=child(world,"model",name="shadow_panel");child(m,"static","true")
        child(m,"pose",f"{p[idx,0]+.6*math.cos(yaw)} {p[idx,1]+.6*math.sin(yaw)} 1.2 0 0 {yaw}")
        v=child(child(m,"link",name="panel"),"visual",name="panel");child(child(child(v,"geometry"),"box"),"size","1.2 1.2 .03")
    tree.write(out/"world.sdf",encoding="utf-8",xml_declaration=True)
    truth={k:(v.tolist() if isinstance(v,np.ndarray) else [a.tolist() for a in v] if isinstance(v,list) and v and isinstance(v[0],np.ndarray) else v) for k,v in g.items()}
    truth.update(lighting=lighting,polarity=polarity,station=station,reverse=reverse,objects=objects,requested_obstacles=obstacles,actual_obstacles=len(objects),camera_xy=p[idx].tolist(),camera_yaw=yaw,evaluation_only=True)
    (out/"evaluation_truth.json").write_text(json.dumps(truth,indent=2))
    return truth

if __name__=="__main__":
    p=argparse.ArgumentParser();p.add_argument("--seed",type=int,required=True);p.add_argument("--out",required=True)
    p.add_argument("--lighting",choices=["dark","normal","bright","shadow"],default="normal")
    p.add_argument("--obstacles",type=int,default=0);p.add_argument("--station",type=float,default=0.)
    p.add_argument("--reverse",action="store_true");p.add_argument("--polarity",choices=["bright","dark"],default="bright")
    a=p.parse_args();g=generate(**vars(a));print(json.dumps({k:g[k] for k in ("seed","attempt","min_sampled_radius_m","actual_obstacles")}))
