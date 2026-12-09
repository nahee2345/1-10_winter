#!/usr/bin/env python3
"""Prototype only: all dimensions except L, D, W and steering input are assumptions."""
from pathlib import Path
import xml.etree.ElementTree as E
import math
ROOT=Path(__file__).resolve().parents[1]
L,D,W=0.257,0.067,0.027
TRACK=0.162 # provisional, not inferred from body width
LIMIT=math.radians(28)
def add(p,t,v=None,**attrs):
    e=E.SubElement(p,t,attrs)
    if v is not None: e.text=str(v)
    return e
def pose(p,x,y,z,r=0,pitch=0,yaw=0):
    add(p,'pose',f'{x} {y} {z} {r} {pitch} {yaw}')
def link(m,n,x,y,z,mass,dx,dy,dz):
    l=add(m,'link',name=n); pose(l,x,y,z)
    i=add(l,'inertial'); add(i,'mass',mass); a=add(i,'inertia')
    for k,v in [('ixx',mass*(dy*dy+dz*dz)/12),('iyy',mass*(dx*dx+dz*dz)/12),('izz',mass*(dx*dx+dy*dy)/12),('ixy',0),('ixz',0),('iyz',0)]: add(a,k,v)
    return l
def shape(l,n,xyz,size,color,kind='box',collision=True,rotation=(0,0,0)):
    for tag in (['visual','collision'] if collision else ['visual']):
        a=add(l,tag,name=n+'_'+tag); pose(a,*xyz,*rotation)
        g=add(add(a,'geometry'),kind)
        if kind=='box': add(g,'size',' '.join(map(str,size)))
        else: add(g,'radius',size[0]);add(g,'length',size[1])
        if tag=='visual':
            mat=add(a,'material');add(mat,'ambient',color);add(mat,'diffuse',color)
        elif kind=='cylinder':
            ode=add(add(add(a,'surface'),'friction'),'ode');add(ode,'mu',0.8);add(ode,'mu2',0.8)
def joint(m,n,parent,child,axis,limits=None):
    j=add(m,'joint',name=n,type='revolute');add(j,'parent',parent);add(j,'child',child)
    a=add(j,'axis');add(a,'xyz',axis)
    if limits:
        lim=add(a,'limit');add(lim,'lower',limits[0]);add(lim,'upper',limits[1])
    return j
s=E.Element('sdf',version='1.9');m=add(s,'model',name='tt02_bumperless')
b=link(m,'base_link',0,0,0,0.75,0.30,0.13,0.06)
# Model origin at rear axle center; floor is 0.0335 m below it.
# Tub floor and sidewalls, separate gearbox covers, shaft, motor and servo.
shape(b,'tub_floor',(L/2,0,-0.013),(0.292,0.120,0.008),'0.12 0.12 0.15 1')
for side in [-1,1]:
    shape(b,'tub_wall_'+str(side),(L/2,side*0.057,0.008),(0.278,0.006,0.034),'0.15 0.15 0.18 1')
for n,x in [('rear',0),('front',L)]:
    shape(b,n+'_gearbox',(x,0,0.008),(0.057,0.055,0.040),'0.2 0.2 0.22 1')
    for side in [-1,1]:
        shape(b,n+'_arm_'+str(side),(x,side*0.045,-0.007),(0.028,0.048,0.009),'0.2 0.2 0.2 1',collision=False)
        shape(b,n+'_damper_'+str(side),(x,side*0.045,0.021),(0.006,0.046),'0.65 0.65 0.65 1','cylinder',False,(side*0.35,0,0))
shape(b,'shaft',(L/2,0,0.008),(0.004,0.205),'0.7 0.7 0.7 1','cylinder',False,(0,math.pi/2,0))
shape(b,'motor',(0.045,-0.034,0.015),(0.018,0.050),'0.55 0.55 0.55 1','cylinder',True,(0,math.pi/2,0))
shape(b,'servo',(0.205,-0.031,0.014),(0.040,0.020,0.036),'0.15 0.17 0.22 1')
for axle,x in [('rear',0),('front',L)]:
    for side,sign in [('left',1),('right',-1)]:
        n=axle+'_'+side;y=sign*TRACK/2
        parent='base_link'
        if axle=='front':
            k=link(m,n+'_knuckle',x,y,0,0.02,0.015,0.015,0.02)
            shape(k,'hub',(0,0,0),(0.014,0.014,0.02),'0.3 0.3 0.3 1',collision=False)
            joint(m,n+'_steer',parent,n+'_knuckle','0 0 1',(-LIMIT,LIMIT));parent=n+'_knuckle'
        w=link(m,n+'_wheel',x,y,0,0.045,D,W,D)
        shape(w,'tire',(0,0,0),(D/2,W),'0.07 0.07 0.07 1','cylinder',True,(math.pi/2,0,0))
        shape(w,'rim',(0,sign*W/2,0),(0.022,0.002),'0.65 0.65 0.65 1','cylinder',False,(math.pi/2,0,0))
        joint(m,n+'_spin',parent,n+'_wheel','0 1 0')
def write(root,path):
    path.parent.mkdir(parents=True,exist_ok=True); E.indent(root);E.ElementTree(root).write(path,encoding='utf-8',xml_declaration=True)
write(s,ROOT/'models/tt02_bumperless/model.sdf')
c=E.Element('model');add(c,'name','TT-02 bumperless prototype');add(c,'version','0.1');add(c,'sdf','model.sdf',version='1.9');write(c,ROOT/'models/tt02_bumperless/model.config')
world=E.Element('sdf',version='1.9');w=add(world,'world',name='bench')
for filename,name in [('gz-sim-physics-system','gz::sim::systems::Physics'),('gz-sim-user-commands-system','gz::sim::systems::UserCommands'),('gz-sim-scene-broadcaster-system','gz::sim::systems::SceneBroadcaster')]:add(w,'plugin',filename=filename,name=name)
p=add(w,'physics',name='bench_physics',type='ignored');add(p,'max_step_size',0.001);add(p,'real_time_factor',1)
ground=add(w,'model',name='ground');add(ground,'static','true');g=add(ground,'link',name='ground_link');shape(g,'floor',(0,0,-0.025),(8,8,0.05),'0.35 0.35 0.35 1')
light=add(w,'light',name='sun',type='directional');pose(light,0,0,5);add(light,'direction','-0.5 0.2 -1');add(light,'diffuse','0.8 0.8 0.8 1')
pose(m,0,0,D/2+0.002);w.append(m);write(world,ROOT/'worlds/bench.sdf')
print('Generated prototype; no runtime validation performed.')
