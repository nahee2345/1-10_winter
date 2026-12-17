"""Enable the original red scripted obstacle on the first white guide.
Simulator fixture and evaluation truth only; no ego-control inputs.
"""
import argparse,json,os,csv,bisect,math
from pathlib import Path
import xml.etree.ElementTree as E
from lidar_traffic_original import add,routes,sample,TARGETS,target,add_traffic_lidar

def encounter_specs():
    # Keep the fast rear approach; reduce only the subsequent cruise speed.
    return [(1,0,12.,4.5,None),(2,1,-4.,12.,(8.,4.,3.5))]

def distinct_rear_guide(paths,station,arc_at_station):
    """Select a physically separate white guide, not a coincident lane slot."""
    def at(path,s):
        return sample(path[2],path[3],arc_at_station(path,s))
    candidates=[]
    for path in paths[1:]:
        # Check the start and the next two metres, including the closure.
        gaps=[math.dist(at(paths[0],station+d)[:2],at(path,station+d)[:2])
              for d in (0.,.5,1.,1.5,2.)]
        if min(gaps)>=.40:
            candidates.append((gaps[0],path))
    if not candidates:
        raise ValueError('rear encounter requires a distinct adjacent guide')
    return min(candidates,key=lambda item:item[0])[1]

def configure(out,plugin):
    fixture_path=out/'traffic_fixture.json'
    fixture=json.loads(fixture_path.read_text())
    if fixture['case']!='same' or fixture['target_name']!='traffic_1':
        raise ValueError('moving trial requires the same-lane original red target')
    count=int(os.environ.get('TT02_TRAFFIC_COUNT','1'))
    if count not in (1,2,3,10):raise ValueError('expected 1, 2, 3 or 10 moving targets')
    paths=routes(out)
    guide,file,s,p=paths[0]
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
    targets=[dict(name='traffic_1',guide=guide,offset_m=d,initial_relative_station_m=5.,speed_kmh=TARGETS[0][2])]
    # Close, reproducible encounters. Station is common road distance,
    # not an unrelated per-guide arc length. No ego truth feedback to opponents.
    # Blue begins ahead on the original guide; yellow approaches from the
    # adjacent guide behind, then slows on a predetermined schedule.
    specs=encounter_specs()
    def arc_at_station(path,station):
        _,f,arc,_=path
        with f.open() as stream:cs=[float(row[3]) for row in csv.reader(stream)]
        q=station%cs[-1];j=bisect.bisect_right(cs,q)-1
        return arc[j]+(arc[j+1]-arc[j])*(q-cs[j])/(cs[j+1]-cs[j])
    if count==10:
        # Only the ten-car endurance scenario permits scripted overtaking.
        # Keep the original 1-3-car regression encounters reproducible.
        add(system,'fleet_overtake','true')
        for g,f,_,_ in paths:add(system,'guide_route',str(f))
        # Ego occupies grid 3. Odd grids follow right, even follow the distinct adjacent guide.
        # Nominal speeds descend from 10 to 1 km/h, with 1.2 m grid spacing.
        colors=(".8 .15 .1 1",".1 .35 .8 1",".9 .6 .1 1",".2 .7 .3 1",
                ".6 .2 .8 1",".9 .4 .1 1",".1 .65 .7 1",".8 .3 .6 1",
                ".5 .5 .5 1",".8 .8 .8 1")
        w.remove(model)
        for a in list(system.findall('target')):system.remove(a)
        targets=[]
        for index,grid in enumerate((1,2,4,5,6,7,8,9,10,11)):
            name=f'traffic_{index+1}'
            station=1.2*(3-grid)
            kmh=10-index
            g,f,arc,points=paths[0] if grid%2 else distinct_rear_guide(paths,station,arc_at_station)
            offset=arc_at_station((g,f,arc,points),station)
            pose=sample(arc,points,offset)
            target(w,name,pose,colors[index])
            a=add(system,'target');add(a,'name',name);add(a,'route',str(f))
            add(a,'offset',offset);add(a,'speed',kmh/3.6)
            targets.append(dict(name=name,grid=grid,guide=g,offset_m=offset,
                initial_relative_station_m=station,speed_kmh=kmh))
            if index==0:tx,ty,yaw=pose;guide=g
    for index,lane,station,kmh,profile in ([] if count==10 else specs[:count-1]):
        name,_,_,color=TARGETS[index]
        path=distinct_rear_guide(paths,station,arc_at_station) if station<0 else paths[lane]
        g,f,arc,points=path
        offset=arc_at_station(path,station)
        pose=sample(arc,points,offset)
        if w.find(f"model[@name='{name}']") is not None:raise ValueError('duplicate moving target')
        target(w,name,pose,color)
        a=add(system,'target');add(a,'name',name);add(a,'route',str(f));add(a,'offset',offset);add(a,'speed',kmh/3.6)
        info=dict(name=name,guide=g,offset_m=offset,initial_relative_station_m=station,speed_kmh=kmh)
        if profile:
            hold,ramp,cruise=profile
            add(a,'fast_hold_s',hold);add(a,'slowdown_s',ramp);add(a,'cruise_speed',cruise/3.6)
            info.update(fast_hold_s=hold,slowdown_s=ramp,cruise_speed_kmh=cruise)
        targets.append(info)
    for info in targets:
        add_traffic_lidar(w.find(f"model[@name='{info['name']}']"),info['name'])
        info['lidar_topic']=f"/traffic/{info['name']}/scan"
    E.indent(tree);tree.write(worldfile,encoding='utf-8',xml_declaration=True)
    fixture.update(target_static=False,target_count=count,targets=targets,encounter_profile='grid10_lidar_overtake_v2' if count==10 else 'close_front_and_fast_rear_v1' if count>1 else 'single_original',rear_axle_pose=[tx,ty,0.,0.,0.,yaw],
        target_guide=guide,target_speed_kmh=targets[0]['speed_kmh'],
        fleet_overtake=count==10,scope='scripted moving envelopes with individual lidar following and optional NPC-only lane changes; no truth to ego control')
    fixture_path.write_text(json.dumps(fixture,indent=2))

if __name__=='__main__':
    a=argparse.ArgumentParser();a.add_argument('out',type=Path);a.add_argument('plugin',type=Path)
    args=a.parse_args();configure(args.out,args.plugin)

