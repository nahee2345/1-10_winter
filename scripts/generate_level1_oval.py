#!/usr/bin/env python3
"""Regulation-based oval PNG texture + existing single-vehicle SDF.
2026 자율주행 1.10.pdf, Art.10 and Fig.1, pp.6–7.
No extra Python packages. Geometry is in metres.
"""
import argparse, json, math, struct, zlib, xml.etree.ElementTree as E
from pathlib import Path
ROOT=Path(__file__).resolve().parents[1]
LANE=.450
WHITE=.030
YELLOW=.050
STRAIGHT=4.
MID=1.
WIDTH,HEIGHT=12.,8.
PPM=200 # 5 mm per texel; exact 6px white and 10px yellow across straight.
CENTERS=(MID-LANE,MID,MID+LANE)
INNER=MID-1.5*LANE
OUTER=MID+1.5*LANE
BANDS=[(INNER-YELLOW,INNER,(255,225,0)), *((r-WHITE/2,r+WHITE/2,(255,255,255)) for r in CENTERS), (OUTER,OUTER+YELLOW,(255,225,0))]
def png_chunk(name,data):
    return struct.pack('>I',len(data))+name+data+struct.pack('>I',zlib.crc32(name+data)&0xffffffff)
def pixel(x,y):
    r=math.hypot(max(abs(x)-STRAIGHT/2,0.),y)
    for lo,hi,color in BANDS:
        if lo<=r<hi:return color
    return (0,0,0)
def make_texture(path):
    w,h=round(WIDTH*PPM),round(HEIGHT*PPM)
    xs=[(i+.5)/PPM-WIDTH/2 for i in range(w)]
    raw=bytearray()
    for j in range(h):
        y=HEIGHT/2-(j+.5)/PPM
        raw.append(0)
        for x in xs:raw.extend(pixel(x,y))
    # Verify actual raster on central straight, not only design constants.
    column=[tuple(raw[j*(1+w*3)+1+(w//2)*3:j*(1+w*3)+1+(w//2)*3+3]) for j in range(h)]
    runs=[]
    for c in column:
        if runs and runs[-1][0]==c:runs[-1][1]+=1
        else:runs.append([c,1])
    marks=[(c,n) for c,n in runs if c!=(0,0,0)]
    expected=[((255,225,0),10),*(( (255,255,255),6) for _ in range(3)),((255,225,0),10)]
    assert marks==expected*2,(marks,expected)
    path.write_bytes(b'\x89PNG\r\n\x1a\n'+png_chunk(b'IHDR',struct.pack('>IIBBBBB',w,h,8,2,0,0,0))+png_chunk(b'IDAT',zlib.compress(raw,9))+png_chunk(b'IEND',b''))
    return w,h
def add(parent,tag,value=None,**attrs):
    e=E.SubElement(parent,tag,attrs)
    if value is not None:e.text=str(value)
    return e
def write(tree,path):
    E.indent(tree);E.ElementTree(tree).write(path,encoding='utf-8',xml_declaration=True)
def generate(variant):
    model=ROOT/'models/level1_oval_3lane'
    tex=model/'materials/textures/oval.png'
    tex.parent.mkdir(parents=True,exist_ok=True)
    mesh=model/'meshes/road.obj';mesh.parent.mkdir(exist_ok=True)
    w,h=make_texture(tex)
    # Explicit UV coordinates ensure no repetition, stretching or texture/physical scale mismatch.
    mesh.write_text(f'v {-WIDTH/2} {-HEIGHT/2} 0\nv {WIDTH/2} {-HEIGHT/2} 0\nv {WIDTH/2} {HEIGHT/2} 0\nv {-WIDTH/2} {HEIGHT/2} 0\nvt 0 0\nvt 1 0\nvt 1 1\nvt 0 1\nvn 0 0 1\nf 1/1/1 2/2/1 3/3/1\nf 1/1/1 3/3/1 4/4/1\n')
    sdf=E.Element('sdf',version='1.9');m=add(sdf,'model',name='level1_oval_3lane');add(m,'static','true')
    link=add(m,'link',name='ground_link')
    c=add(link,'collision',name='floor_collision');add(c,'pose','0 0 -0.025 0 0 0')
    add(add(add(c,'geometry'),'box'),'size',f'{WIDTH} {HEIGHT} .05')
    v=add(link,'visual',name='track_texture');add(v,'pose','0 0 0.0001 0 0 0')
    add(add(add(v,'geometry'),'mesh'),'uri','model://level1_oval_3lane/meshes/road.obj')
    material=add(v,'material');add(material,'ambient','1 1 1 1');add(material,'diffuse','1 1 1 1');add(material,'specular','0 0 0 1')
    metal=add(add(material,'pbr'),'metal');add(metal,'albedo_map','model://level1_oval_3lane/materials/textures/oval.png');add(metal,'metalness',0);add(metal,'roughness',1)
    write(sdf,model/'model.sdf')
    config=E.Element('model');add(config,'name','Level 1 regulation oval');add(config,'version','1.0');add(config,'sdf','model.sdf',version='1.9');write(config,model/'model.config')
    src={'fixed':'physics_fixed_arm_bench','wishbone':'physics_drive_bench','native':'integrated_bench'}[variant]
    tree=E.parse(ROOT/'worlds'/f'{src}.sdf');world=tree.find('world')
    # Keep bench world name for existing evaluation topics; vehicle dynamics untouched.
    ground=world.find("model[@name='ground']");assert ground is not None
    old=ground.find("link/collision")
    # Preserve collision surface/friction exactly, replace only dimensions and render geometry.
    if old is not None and old.find('surface') is not None:c.append(old.find('surface'))
    world.remove(ground)
    import copy
    road=copy.deepcopy(m);road.set('name','ground');world.append(road)
    car=world.find("model[@name='tt02_bumperless']")
    assert car is not None and abs(sum(float(l.findtext('inertial/mass')) for l in car.findall('link'))-3)<1e-6
    car.find('pose').text='0 -1 0.0355 0 0 0'
    assert len([x for x in world.findall('model') if x.get('name')=='tt02_bumperless'])==1
    dest=ROOT/'worlds'/f'level1_oval_3lane_{variant}.sdf';write(tree.getroot(),dest)
    report={'source':'2026 자율주행 1.10.pdf, pp.6–7 Art.10 Fig.1 and Art.11',
      'lane_width_m':LANE,'three_lane_road_width_m':3*LANE,'white_width_m':WHITE,'yellow_width_m':YELLOW,
      'total_including_yellow_m':3*LANE+2*YELLOW,'straight_length_m':STRAIGHT,'lane_center_radii_m':CENTERS,
      'lap_lengths_m':[2*STRAIGHT+2*math.pi*r for r in CENTERS],
      'floor_m':[WIDTH,HEIGHT],'texture_px':[w,h],'white_texels':6,'yellow_texels':10,'spawn':[0,-1,.0355,0,0,0],
      'variant':variant,'world':str(dest.relative_to(ROOT)),'scope':'design geometry and raster check only; rendering and driving require runtime evidence'}
    out=ROOT/'results/track_level1';out.mkdir(parents=True,exist_ok=True)
    (out/'track_report.json').write_text(json.dumps(report,indent=2,ensure_ascii=False))
    print(json.dumps(report,indent=2,ensure_ascii=False))
if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--variant',choices=['fixed','wishbone','native'],default='fixed');generate(p.parse_args().variant)
