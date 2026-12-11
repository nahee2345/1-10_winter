from pathlib import Path
import xml.etree.ElementTree as E
root=Path(__file__).resolve().parents[1]
t=E.parse(root/'worlds/full_hardware_bench.sdf')
m=t.find("world/model[@name='tt02_bumperless']")
for p in m.findall('plugin'):
    if p.get('name','').endswith(('ApplyJointForce','JointPositionController')):m.remove(p)
E.SubElement(m,'plugin',filename='libtt02_drive.so',name='tt02::Drive')
E.indent(t);t.write(root/'worlds/physics_drive_bench.sdf',encoding='utf-8',xml_declaration=True)

# Revised direct-duty test candidates; preserve original CLI-controlled SDFs.
for source,dest in [('torque_bench.sdf','physics_torque_bench.sdf'),('full_hardware_bench.sdf','physics_full_duty_bench.sdf')]:
    t=E.parse(root/'worlds'/source)
    m=t.find("world/model[@name='tt02_bumperless']")
    for p in m.findall('plugin'):
        if p.get('name','').endswith(('ApplyJointForce','JointPositionController')):m.remove(p)
    p=E.SubElement(m,'plugin',filename='libtt02_drive.so',name='tt02::Drive')
    E.SubElement(p,'allow_direct_duty').text='true'
    E.indent(t);t.write(root/'worlds'/dest,encoding='utf-8',xml_declaration=True)

# Controlled comparison: same torque controller and sensors, original fixed-arm model.
t=E.parse(root/'worlds/torque_bench.sdf')
m=t.find("world/model[@name='tt02_bumperless']")
for p in m.findall('plugin'):
    if p.get('name','').endswith(('ApplyJointForce','JointPositionController')):m.remove(p)
E.SubElement(m,'plugin',filename='libtt02_drive.so',name='tt02::Drive')
E.indent(t);t.write(root/'worlds/physics_fixed_arm_bench.sdf',encoding='utf-8',xml_declaration=True)
