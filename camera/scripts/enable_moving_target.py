"""Enable the original red scripted obstacle on the first white guide.
Simulator fixture and evaluation truth only; no ego-control inputs.
"""
import argparse,json
from pathlib import Path
import xml.etree.ElementTree as E
from lidar_traffic_original import add,routes,sample,TARGETS

def configure(out,plugin):
    fixture_path=out/'traffic_fixture.json'
    fixture=json.loads(fixture_path.read_text())
    if fixture['case']!='same' or fixture['target_name']!='traffic_1':
        raise ValueError('moving trial requires the same-lane original red target')
    guide,file,s,p=routes(out)[0]
    x,y=fixture['rear_axle_pose'][:2]
    i=min(range(len(p)-1),key=lambda i:(p[i][0]-x)**2+(p[i][1]-y)**2)
    if (p[i][0]-x)**2+(p[i][1]-y)**2>.02**2:
        raise ValueError('moving guide does not match initial target')
    d=s[i]
    worldfile=out/'moving_oval.sdf';tree=E.parse(worldfile);w=tree.find('world')
    model=w.find("model[@name='traffic_1']")
    tx,ty,yaw=sample(s,p,d)
    model.find('pose').text=f'{tx} {ty} 0 0 0 {yaw}'
    system=add(w,'plugin',filename=str(plugin.resolve()),name='tt02::ScriptedTraffic')
    add(system,'truth',str((out/'traffic_truth.csv').resolve()))
    a=add(system,'target');add(a,'name','traffic_1');add(a,'route',str(file))
    add(a,'offset',d);add(a,'speed',TARGETS[0][2]/3.6)
    E.indent(tree);tree.write(worldfile,encoding='utf-8',xml_declaration=True)
    fixture.update(target_static=False,rear_axle_pose=[tx,ty,0.,0.,0.,yaw],
        target_guide=guide,target_speed_kmh=TARGETS[0][2],
        scope='scripted moving red collision envelope; evaluation only')
    fixture_path.write_text(json.dumps(fixture,indent=2))

if __name__=='__main__':
    a=argparse.ArgumentParser();a.add_argument('out',type=Path);a.add_argument('plugin',type=Path)
    args=a.parse_args();configure(args.out,args.plugin)
