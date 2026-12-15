"""Static geometry checks. No Gazebo physics or scan claims."""
import csv,math,sys,tempfile
from pathlib import Path
import xml.etree.ElementTree as E
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/"scripts"))
from add_lidar_traffic import route,sample,configure,TARGETS
r=100/(2*math.pi)
p=[(r*math.sin(i*2*math.pi/2000),r*(1-math.cos(i*2*math.pi/2000))) for i in range(2000)]
s,p=route(p)
assert abs(s[-1]-100)<.001
assert math.dist(sample(s,p,0)[:2],sample(s,p,s[-1])[:2])<1e-8
with tempfile.TemporaryDirectory() as d:
    out=Path(d)
    with (out/"lane_reference.csv").open("w") as f:
        w=csv.writer(f);w.writerow(("x","y"));w.writerows(p)
    with (out/"variable_reference.csv").open("w") as f:
        w=csv.writer(f);w.writerow(("x","y","right_x","right_y","mid_x","mid_y","left_x","left_y"))
        for i,(x,y) in enumerate(p):
            a=i*2*math.pi/len(p);w.writerow((x,y,x,y,x-.45*math.sin(a),y+.45*math.cos(a),x-.9*math.sin(a),y+.9*math.cos(a)))
    (out/"moving_oval.sdf").write_text('<sdf version="1.9"><world name="bench"><model name="tt02_bumperless"><link name="base_link"/></model></world></sdf>')
    configure(out,out/"dummy.so")
    w=E.parse(out/"moving_oval.sdf").find("world")
    assert len(w.findall("model"))==4
    assert len(w.findall("plugin/target"))==3
    assert len({t.findtext("route") for t in w.findall("plugin/target")})==3
    assert [float(t.findtext("speed")) for t in w.findall("plugin/target")]==[v/3.6 for _,_,v,_ in TARGETS]
    assert all(m.find("link/collision") is not None for m in w.findall("model") if m.get("name").startswith("traffic"))
    for m in w.findall("model"):
        if not m.get("name").startswith("traffic"):continue
        for element in ("collision","visual"):
            body=m.find(f"link/{element}[@name='body_{element}']")
            assert body is not None
            assert tuple(map(float,body.findtext("geometry/box/size").split()))==(.5,.25,.3)
            assert float(body.findtext("pose").split()[2])==.15
    assert w.findtext(".//sensor/lidar/scan/horizontal/samples")=="500"
print("Scripted traffic route and sensor SDF structure PASS (static only)")
