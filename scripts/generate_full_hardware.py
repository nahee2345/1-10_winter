from pathlib import Path
import copy,xml.etree.ElementTree as E
root=Path(__file__).resolve().parents[1]
t=E.parse(root/'worlds/wishbone_bench.sdf')
m=t.find("world/model[@name='tt02_bumperless']")
torque=E.parse(root/'worlds/torque_bench.sdf').find("world/model[@name='tt02_bumperless']")
for p in m.findall('plugin'):
    if p.get('name','').endswith('AckermannSteering'):m.remove(p)
for p in torque.findall('plugin'):
    if p.get('name','').endswith(('ApplyJointForce','JointPositionController')):m.append(copy.deepcopy(p))
assert len([p for p in m.findall('plugin') if p.get('name','').endswith('ApplyJointForce')])==4
assert len([j for j in m.findall('joint') if '_wishbone_' in j.get('name','')])==16
assert len(t.findall("world/model[@name='tt02_bumperless']"))==1
assert abs(sum(float(l.findtext('inertial/mass')) for l in m.findall('link'))-3)<1e-6
E.indent(t);t.write(root/'worlds/full_hardware_bench.sdf',encoding='utf-8',xml_declaration=True)
