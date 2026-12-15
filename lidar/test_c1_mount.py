"""Checks generated files, not actual Gazebo runtime or hardware."""
from pathlib import Path
import json
import math
import subprocess
import sys
import xml.etree.ElementTree as ET

ROOT=Path(__file__).resolve().parents[1]
def check(height, mass='3kg'):
    subprocess.run([sys.executable,str(ROOT/'scripts/generate_model.py'),
                    '--mass',mass,'--lidar-scan-height-mm',str(height),
                    '--lidar-occluders'],check=True,stdout=subprocess.DEVNULL)
    model=ET.parse(ROOT/'models/tt02_bumperless/model.sdf').getroot()
    b=model.find(".//link[@name='base_link']")
    sen=b.find("sensor[@name='rplidar_c1']")
    report=json.loads((ROOT/'results/model_parameters.json').read_text())
    assert math.isclose(report['mass_kg'],3 if mass=='3kg' else 1.14,abs_tol=1e-9)
    if mass=='bare':
        assert sen is None and b.find("visual[@name='c1_base_visual']") is None
        return
    x,y,z,*_=map(float,sen.findtext('pose').split())
    assert math.isclose(x,.225) and y==0
    assert math.isclose(z+.0335,height/1000)
    assert sen.attrib['type']=='gpu_lidar'
    assert sen.findtext('update_rate')=='10'
    assert sen.findtext('lidar/scan/horizontal/samples')=='500'
    assert sen.findtext('topic')=='/lidar/c1/scan'
    assert sen.findtext('lidar/range/min')=='0.05'
    assert float(sen.findtext('lidar/range/max'))==12
    base=b.find("visual[@name='c1_base_visual']")
    assert base.findtext('geometry/box/size')=='0.0556 0.0556 0.0231'
    plate=b.find("visual[@name='c1_plate_visual']")
    pz=float(plate.findtext('pose').split()[2])
    assert pz-.0015>.032 # above servo top
    assert math.isclose(pz+.0015+.0298,z)
    for side in (-1,1):
        for n in ('front','rear'):
            assert b.find(f"collision[@name='c1_{n}_standoff_{side}_collision']") is not None
    assert b.find("visual[@name='proxy_jetson_visual']") is not None
    assert not ET.parse(ROOT/'worlds/render_bench.sdf').find(".//sensor[@name='rplidar_c1']")
    print(f'C1 generated SDF: {height} mm PASS (static assertions only)')

if __name__=='__main__':
    for h in (100,104.8,120):
        check(h)
    check(104.8,'bare')
    check(104.8)
    print('C1 generated-model checks complete; runtime and physical fit not tested')
