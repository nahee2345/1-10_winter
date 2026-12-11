#!/usr/bin/env python3
"""Copy only scene illumination and world lights to an existing TT02 world."""
import argparse, copy, xml.etree.ElementTree as ET
from pathlib import Path
ROOT=Path(__file__).resolve().parent
p=argparse.ArgumentParser()
p.add_argument('profile',choices=['normal','bright','backlight','dark','mixed'])
p.add_argument('source',type=Path)
p.add_argument('output',type=Path)
a=p.parse_args()
assert a.source.resolve()!=a.output.resolve()
suffix='' if a.profile=='normal' else '_'+a.profile
profile=ET.parse(ROOT/'worlds'/('track_3lane_100m'+suffix+'.sdf')).find('world')
tree=ET.parse(a.source); world=tree.find('world')
assert world is not None and profile is not None
old=world.find('scene')
if old is None:
    old=ET.SubElement(world,'scene')
for tag in ('ambient','background','shadows'):
    for e in old.findall(tag): old.remove(e)
    old.append(copy.deepcopy(profile.find('scene/'+tag)))
for e in world.findall('light'): world.remove(e)
for e in profile.findall('light'): world.append(copy.deepcopy(e))
ET.indent(tree); a.output.parent.mkdir(parents=True,exist_ok=True)
tree.write(a.output,encoding='utf-8',xml_declaration=True)
