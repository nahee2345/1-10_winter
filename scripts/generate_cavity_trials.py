#!/usr/bin/env python3
"""Diagnostic fixtures using the exact generated tread collisions, not a substitute for vehicle validation."""
import copy
import json
import math
from pathlib import Path
import xml.etree.ElementTree as E

root=Path("results/cavity")
root.mkdir(parents=True,exist_ok=True)
source=E.parse("models/tt02_bumperless/model.sdf").getroot().find("model")
wheel=source.find("link[@name='rear_right_wheel']")
tread=[c for c in wheel.findall("collision") if c.get("name").startswith("tire_segment_")]
if not tread:
    raise SystemExit("compound model required")
def add(p,t,v=None,**kw):
    e=E.SubElement(p,t,kw)
    if v is not None:e.text=str(v)
    return e
# 1mm-radius sphere, no gravity; positive cases overlap the middle of a segment.
# All cases are independent, so prior collision impulses cannot affect later tests.
cases=[("center",0,0,0,False),("inside",.020,0,0,False),
       ("inner_boundary",.0225,0,0,True),("tread",.027,0,0,True),
       ("outer_boundary",.033,0,0,True),("outside",.036,0,0,False),
       ("axial_inside",.027,.012,0,True),("axial_outside",.027,.016,0,False)]
manifest=[]
for name,x,y,z,expected in cases:
    s=E.Element("sdf",version="1.9")
    world=add(s,"world",name="cavity")
    add(world,"gravity","0 0 0")
    p=add(world,"physics",name="test",type="ignored")
    add(p,"max_step_size",.001);add(p,"real_time_factor",1)
    for filename,system in [("gz-sim-physics-system","Physics"),("gz-sim-contact-system","Contact"),("gz-sim-user-commands-system","UserCommands")]:
        add(world,"plugin",filename=filename,name="gz::sim::systems::"+system)
    ring=add(world,"model",name="ring");add(ring,"static","true")
    l=add(ring,"link",name="tread")
    for c in tread:l.append(copy.deepcopy(c))
    probe=add(world,"model",name="probe");add(probe,"pose",f"{x} {y} {z} 0 0 0")
    l=add(probe,"link",name="body")
    inert=add(l,"inertial");add(inert,"mass",.001)
    i=add(inert,"inertia")
    for k in ("ixx","iyy","izz"):add(i,k,4e-10)
    c=add(l,"collision",name="sphere")
    add(add(add(c,"geometry"),"sphere"),"radius",.001)
    sensor=add(l,"sensor",name="probe_contact",type="contact")
    add(sensor,"always_on","true");add(sensor,"update_rate",1000)
    add(add(sensor,"contact"),"collision","sphere")
    path=root/(name+".sdf")
    E.indent(s);E.ElementTree(s).write(path,encoding="utf-8",xml_declaration=True)
    manifest.append({"case":name,"center_m":[x,y,z],"radius_m":.001,"expected_contact":expected,"world":str(path)})
(root/"manifest.json").write_text(json.dumps(manifest,indent=2))
