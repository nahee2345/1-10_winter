import copy, subprocess,sys
from pathlib import Path
import xml.etree.ElementTree as E
root=Path(__file__).resolve().parents[1]
subprocess.run([sys.executable,str(root/'scripts/generate_integrated_model.py')],check=True)
src=root/'worlds/integrated_bench.sdf'
def add(p,k,v):
    E.SubElement(p,k).text=str(v)
def save(t,name):
    E.indent(t);t.write(root/'worlds'/name,encoding='utf-8',xml_declaration=True)
t=E.parse(src);m=t.find("world/model[@name='tt02_bumperless']")
# Reduced-order vertical compliance, not a geometric double wishbone.
for j in m.findall('joint'):
    if j.get('name','').endswith('_arm_fixed'):
        j.set('type','prismatic')
        a=E.SubElement(j,'axis');add(a,'xyz','0 0 1')
        lim=E.SubElement(a,'limit');add(lim,'lower',-.012);add(lim,'upper',.012)
        d=E.SubElement(a,'dynamics');add(d,'spring_reference',0);add(d,'spring_stiffness',2500);add(d,'damping',35)
save(t,'compliant_bench.sdf')

print('Generated single vehicle compliance candidate; runtime tests required')

# Independent torque-actuated candidate; native Ackermann remains in baseline.
t=E.parse(src);m=t.find("world/model[@name='tt02_bumperless']")
for p in m.findall('plugin'):
    if p.get('name','').endswith('AckermannSteering'): m.remove(p)
for axle in ('front','rear'):
    for side in ('left','right'):
        n=f'{axle}_{side}_spin'
        p=E.SubElement(m,'plugin',filename='gz-sim-apply-joint-force-system',name='gz::sim::systems::ApplyJointForce')
        add(p,'joint_name',n)
for side in ('left','right'):
    p=E.SubElement(m,'plugin',filename='gz-sim-joint-position-controller-system',name='gz::sim::systems::JointPositionController')
    add(p,'joint_name',f'front_{side}_steer')
    add(p,'p_gain',5);add(p,'d_gain',.1)
save(t,'torque_bench.sdf')
