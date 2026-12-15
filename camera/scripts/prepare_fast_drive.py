"""Generate a separate experimental simulator drive build, never edit hardware."""
import argparse,hashlib,json,subprocess,os
from pathlib import Path
import xml.etree.ElementTree as E

SHA='dd78a690162a3a9d5c4615c1078171af5c755e3e'
OLD='std::clamp(msg.linear().x(),-1.,1.)'
NEW='std::clamp(msg.linear().x(),-6./3.6,6./3.6)'
def clamp_for(speed):
    if speed not in (6,8,10,11,15):raise ValueError('speed must be 6, 8, 10, 11 or 15 km/h')
    return f'std::clamp(msg.linear().x(),-{speed}./3.6,{speed}./3.6)'

def modify(source,speed=6):
    if source.count(OLD)!=1:raise ValueError('unexpected hardware speed clamp')
    return source.replace(OLD,clamp_for(speed))

def prepare(hw,out,speed=6):
    sha=subprocess.check_output(['git','-C',str(hw),'rev-parse','HEAD'],text=True).strip()
    if sha!=SHA:raise ValueError('wrong hardware revision')
    def original(path):
        return subprocess.check_output(['git','-C',str(hw),'show',f'{SHA}:{path}'],text=True)
    src=original('scripts/tt02_drive_system.cc')
    cmake=original('scripts/drive_build/CMakeLists.txt')
    if cmake.count('../tt02_drive_system.cc')!=1:raise ValueError('unexpected drive build')
    if os.environ.get('TT02_NATIVE_ONLY')=='1':
        # Standalone Harmonic provides these Gazebo targets without ROS vendor packages.
        cmake='\n'.join(line for line in cmake.split('\n')
                        if not (line.strip().startswith('find_package(gz_') and '_vendor REQUIRED)' in line))
    folder=out/'experimental_drive';folder.mkdir(exist_ok=True)
    updated=modify(src,speed)
    (folder/'tt02_drive_system.cc').write_text(updated)
    (folder/'CMakeLists.txt').write_text(cmake.replace('../tt02_drive_system.cc','tt02_drive_system.cc'))
    world=out/'moving_oval.sdf';tree=E.parse(world)
    plugins=[p for p in tree.findall(".//model[@name='tt02_bumperless']/plugin") if p.get('filename')=='libtt02_drive.so']
    if len(plugins)!=1:raise ValueError('unexpected drive plugin')
    # Absolute path prevents accidentally loading the original 1m/s build.
    lib=folder/'build/libtt02_drive.so'
    plugins[0].set('filename',str(lib.resolve()))
    tree.write(world,encoding='utf-8',xml_declaration=True)
    meta_path=out/'mount.json';meta=json.loads(meta_path.read_text())
    meta.update(drive_speed_limit_mps=speed/3.6,drive_profile='EXPERIMENTAL_SPEED_CLAMP_ONLY',
        drive_original_sha256=hashlib.sha256(src.encode()).hexdigest(),
        drive_experimental_sha256=hashlib.sha256(updated.encode()).hexdigest(),
        drive_plugin=str(lib.resolve()))
    meta_path.write_text(json.dumps(meta,indent=2))
if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('hardware',type=Path);p.add_argument('out',type=Path)
    p.add_argument('--speed-kmh',type=int,choices=(6,8,10,11,15),default=6)
    a=p.parse_args();prepare(a.hardware.resolve(),a.out.resolve(),a.speed_kmh)
