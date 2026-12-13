import sys
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'scripts'))
from ros76_safety import limit_command
assert limit_command(3.,.3,.02,.02,.10)==(3.,.3,'CLEAR')
v,w,r=limit_command(3.,.3,.05,.04,.10)
assert abs(v-1.5)<1e-9 and abs(w/v-.1)<1e-9 and r=='LIMITED'
assert limit_command(2.,.2,.02,.02,.02)[0]==.60
assert limit_command(2.,.2,.02,.02,.04)[0]==1.10
for d in (None,-.001,0.,float('nan')):
    assert limit_command(2.,.2,.02,.02,d)[:2]==(0.,0.)
assert limit_command(2.,.2,.16,.02,.1)[:2]==(0.,0.)
print('ROS76 timing and observed-boundary gate PASS')
