"""Fixture generator/checker, no synthetic messages injected into subscriber.
Target geometry is used only for independent verification, not perception.
"""
import argparse
import copy
import json
from pathlib import Path
from statistics import median
import xml.etree.ElementTree as E

def add(p,tag,text=None,**kw):
    e=E.SubElement(p,tag,kw)
    if text is not None:e.text=str(text)
    return e

def generate():
    model=E.parse('models/tt02_bumperless/model.sdf').getroot()
    original=model.find('.//sensor[@name="rplidar_c1"]')
    assert original is not None
    sdf=E.Element('sdf',version='1.9');world=add(sdf,'world',name='c1_fixture')
    for short,full in [('physics','Physics'),('scene-broadcaster','SceneBroadcaster'),('sensors','Sensors')]:
        p=add(world,'plugin',filename='gz-sim-'+short+'-system',name='gz::sim::systems::'+full)
        if full=='Sensors':add(p,'render_engine','ogre2')
    # sensor at x=.225, z=.1048, no vehicle occlusion in this isolated test.
    m=add(world,'model',name='sensor_fixture');add(m,'static','true')
    l=add(m,'link',name='base_link');s=copy.deepcopy(original);l.append(s)
    s.find('pose').text='0.225 0 0.1048 0 0 0'
    # Nearest front face x=1.225 -> sensor range 1.0m.
    m=add(world,'model',name='stationary_target');add(m,'static','true')
    add(m,'pose','1.4735 0 0.15 0 0 0');l=add(m,'link',name='body')
    for kind in ('collision','visual'):
        e=add(l,kind,name=kind);add(add(add(e,'geometry'),'box'),'size','0.497 0.189 0.3')
    Path('results').mkdir(exist_ok=True)
    E.ElementTree(sdf).write('results/c1_fixture.sdf',encoding='utf-8',xml_declaration=True)

def check(rolling=False):
    records=[json.loads(x) for x in Path('results/c1_native.jsonl').read_text().splitlines()]
    scans=[x for x in records if x.get('source')==('gazebo_rolling' if rolling else 'gazebo_native')]
    assert len(scans)>=20, len(scans)
    assert all(len(s['raw_ranges'])==s['scan_count'] and (417<=s['scan_count']<=625 if rolling else s['scan_count']==500) for s in scans)
    if rolling:
        assert all(abs(s['acquisition_s']-(s['scan_count']-1)/5000)<1e-8 for s in scans)
        assert all(s['source_missing']<.1*s['scan_count'] for s in scans)
        assert sum(s['simulated_dropout'] for s in scans)>0
    assert all(s['finite_returns']>0 and (.95 if rolling else .97)<=s['min_range_m']<=(1.05 if rolling else 1.03) for s in scans)
    assert all(len(s['sectors'])==360 and s['objects'] and not s['lane_change_allowed'] for s in scans)
    dt=[b['stamp']-a['stamp'] for a,b in zip(scans,scans[1:])]
    assert all(d>0 for d in dt) and (.083 if rolling else .095)<=median(dt)<=(.125 if rolling else .105),dt
    assert all(s['health']=='RECEIVING' for s in scans[1:])
    report=dict(frames=len(scans),median_sim_period_s=median(dt),
                median_range_m=median(s['min_range_m'] for s in scans),
                max_processing_ms=max(s['processing_ms'] for s in scans),
                dropped=scans[-1]['dropped'],source='rolling approximation from actual native Gazebo snapshots' if rolling else 'actual native Gazebo GPU lidar static fixture')
    Path('results/c1_native_summary.json').write_text(json.dumps(report,indent=2))
    print(json.dumps(report))
if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('mode',choices=['generate','check','check-rolling'])
    mode=p.parse_args().mode
    if mode=='generate':generate()
    else:check(mode=='check-rolling')
