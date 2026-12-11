from pathlib import Path
import xml.etree.ElementTree as E
root=Path(__file__).resolve().parents[1]
t=E.parse(root/'worlds/full_hardware_bench.sdf')
m=t.find("world/model[@name='tt02_bumperless']")
for p in m.findall('plugin'):
    if p.get('name','').endswith(('ApplyJointForce','JointPositionController')):m.remove(p)
E.SubElement(m,'plugin',filename='libtt02_drive.so',name='tt02::Drive')
E.indent(t);t.write(root/'worlds/physics_drive_bench.sdf',encoding='utf-8',xml_declaration=True)
