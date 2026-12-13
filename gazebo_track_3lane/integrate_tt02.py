#!/usr/bin/env python3
"""Replace floor of existing TT-02 bench; retain world name and vehicle."""
import argparse, copy, xml.etree.ElementTree as E
from pathlib import Path
ROOT=Path(__file__).resolve().parent
p=argparse.ArgumentParser();p.add_argument('bench',type=Path);p.add_argument('output',type=Path);p.add_argument('--model',choices=['track_3lane_100m','track_variable_100m'],default='track_variable_100m');a=p.parse_args()
t=E.parse(a.bench);w=t.find('world');assert w is not None
old=w.findall("model[@name='ground']");cars=w.findall("model[@name='tt02_bumperless']")
assert len(old)==len(cars)==1,'Expected exactly one ground and one TT-02 in source world.'
road=E.parse(ROOT/'models'/a.model/'model.sdf').find('model');road.set('name','ground')
source_surface=old[0].find('link/collision/surface');dest=road.find('link/collision')
if source_surface is not None:
    existing=dest.find('surface')
    if existing is not None:dest.remove(existing)
    dest.append(copy.deepcopy(source_surface))
w.remove(old[0]);w.append(road)
pose=cars[0].find('pose');assert pose is not None
pose.text='0 0 0.0355 0 0 0';pose.attrib.clear()
assert a.output.resolve()!=a.bench.resolve(),'Refusing to overwrite original world'
a.output.parent.mkdir(parents=True,exist_ok=True);E.indent(t);t.write(a.output,encoding='utf-8',xml_declaration=True)
print(f'Created {a.output}; spawn: 0 0 0.0355 0 0 0; world: {w.get("name")}')
