"""Static mount transformation tests without a simulator; original road must stay unchanged."""
import sys,math,xml.etree.ElementTree as E
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'scripts'))
from build_oval_camera_fixture import mount,station_pose
def run():
    for station in ('straight','corner_entry','corner'):
        tree=E.ElementTree(E.fromstring("""<sdf version="1.9"><world name="bench">
          <model name="ground"><static>true</static><link name="ground_link"><visual name="track"><geometry><mesh><uri>model://level1_oval_3lane/meshes/road.obj</uri></mesh></geometry></visual></link></model>
          <model name="tt02_bumperless"><pose>0 -1 .0355 0 0 0</pose><link name="base_link"><pose>0 0 0 0 0 0</pose><sensor name="front_camera" type="camera"><pose>.1285 0 .2665 0 .6806784082777885 0</pose></sensor><sensor name="other" type="imu"/><collision name="test"/></link><plugin name="drive"/><joint name="wheel"/></model>
          </world></sdf>"""))
        road=tree.find("world/model[@name='ground']");before=E.tostring(road)
        meta=mount(tree,station)
        assert E.tostring(road)==before
        car=tree.find("world/model[@name='tt02_bumperless']")
        assert car.findtext('static')=='true' and not car.findall('plugin') and not car.findall('joint')
        sensor=car.find('link/sensor')
        assert len(car.findall('.//sensor'))==1 and sensor.findtext('topic')=='/camera/sim_ideal'
        assert sensor.findtext('camera/image/width')=='1920' and sensor.findtext('camera/image/height')=='1200'
        pose=list(map(float,sensor.findtext('pose').split()))
        assert abs(pose[2]+.0335-.30)<1e-9 and abs(math.degrees(pose[4])-39)<1e-8
        assert meta['station']==station
        x,y,yaw=station_pose(station)
        assert abs(math.hypot(max(abs(x)-2,0),y)-1)<1e-10
    print('oval static mount cases 3 PASS')
if __name__=='__main__':run()
