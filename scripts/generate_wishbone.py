import json
import xml.etree.ElementTree as E
from pathlib import Path
root=Path(__file__).resolve().parents[1]
p=json.loads((root/'config/wishbone_parameters.json').read_text())
t=E.parse(root/'worlds/integrated_bench.sdf')
m=t.find("world/model[@name='tt02_bumperless']")
# DART Dantzig can silently lose rank-deficient moving closed-loop constraints.
# Preserve all four hinges; use the supported iterative solver instead.
physics=t.find('world/physics')
dart=physics.find('dart')
if dart is None:dart=E.SubElement(physics,'dart')
solver=dart.find('solver')
if solver is None:solver=E.SubElement(dart,'solver')
kind=solver.find('solver_type')
if kind is None:kind=E.SubElement(solver,'solver_type')
kind.text=p['solver_type']
def add(p,k,v,**attrs):
    e=E.SubElement(p,k,attrs);e.text=str(v);return e
def hinge(name,parent,child,x,y,z,spring=False):
    j=E.SubElement(m,'joint',name=name,type='revolute')
    add(j,'parent',parent);add(j,'child',child)
    add(j,'pose',f'{x} {y} {z} 0 0 0',relative_to='__model__')
    a=E.SubElement(j,'axis');add(a,'xyz','1 0 0')
    lim=E.SubElement(a,'limit');add(lim,'lower',-p['limit_rad']);add(lim,'upper',p['limit_rad'])
    if spring:
        d=E.SubElement(a,'dynamics');add(d,'spring_reference',0);add(d,'spring_stiffness',p['spring_nm_per_rad']);add(d,'damping',p['damping_nms_per_rad'])
for axle in ('front','rear'):
    for side in ('left','right'):
        n=f'{axle}_{side}';s=1 if side=='left' else -1
        old=m.find(f"link[@name='{n}_arm_support']")
        x,y,z=map(float,old.findtext('pose').split()[:3])
        m.remove(m.find(f"joint[@name='{n}_arm_fixed']"))
        for e in list(old):
            if e.tag in ('collision','visual') and e.get('name','').startswith(('upper_','lower_')):old.remove(e)
        old.find('inertial/mass').text='.005'
        # Scale retained support inertia with the mass split; no artificial locked joint.
        for component in old.findall('inertial/inertia/*'):
            component.text=str(float(component.text)/3)
        for level,h in [('lower',p['lower_z_m']),('upper',p['upper_z_m'])]:
            name=n+'_'+level+'_wishbone'
            l=E.SubElement(m,'link',name=name);add(l,'pose',f'{x} {s*p['arm_center_y_m']} {h} 0 0 0')
            i=E.SubElement(l,'inertial');add(i,'mass',.005);a=E.SubElement(i,'inertia')
            for k,v in [('ixx',8e-7),('iyy',3e-7),('izz',9e-7),('ixy',0),('ixz',0),('iyz',0)]:add(a,k,v)
            for end in (-1,1):
                v=E.SubElement(l,'visual',name=f'arm_{end}');add(v,'pose',f'{end*.009} 0 0 0 0 0')
                add(E.SubElement(E.SubElement(v,'geometry'),'box'),'size','.010 .028 .006')
            hinge(name+'_inner','base_link',name,x,s*p['inner_y_m'],h,True)
            hinge(name+'_outer',name,n+'_arm_support',x,s*p['outer_y_m'],h)
assert abs(sum(float(l.findtext('inertial/mass')) for l in m.findall('link'))-3)<1e-6
E.indent(t);t.write(root/'worlds/wishbone_bench.sdf',encoding='utf-8',xml_declaration=True)
