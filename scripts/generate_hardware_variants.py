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
t=E.parse(src);w=t.find('world');m=w.find("model[@name='tt02_bumperless']");w.remove(m)
for i in range(15):
    n=copy.deepcopy(m);n.set('name',f'tt02_{i:02d}')
    pose=n.find('pose')
    if pose is None: pose=E.SubElement(n,'pose')
    old=(pose.text or '0 0 .0355 0 0 0').split()
    pose.text=f'{(i%5)*2-4} {(i//5)*2-2} '+ ' '.join(old[2:])
    for e in n.iter():
        if e.text and e.text.startswith('/hardware/'): e.text=e.text.replace('/hardware/',f'/car_{i:02d}/',1)
        elif e.text and e.text.startswith('/evaluation/'): e.text=e.text.replace('/evaluation/',f'/car_{i:02d}/evaluation/',1)
    w.append(n)
save(t,'fleet_bench.sdf')
print('Generated provisional compliance and fleet candidates; runtime tests required')
