import sys,math
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'scripts'))
from moving_camera_control import command,MAX_K
def path(y):
    return dict(points_xy_m=[[x,y] for x in (.28,.38,.48,.58,.68)],length_m=.4)
def run():
    assert command([path(0),path(.45),path(-.45)])[:2]==(.3,0.)
    assert command([path(.1)])[1]>0
    assert command([path(-.1)])[1]<0
    assert command([path(.45)])[0]==0
    assert command([path(.1),path(-.1)])[0]==0
    assert command([])[0]==0
    assert abs(command([path(.2)])[1])<=.3*MAX_K
    print('camera-only control guards PASS')
if __name__=='__main__':run()
