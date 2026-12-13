import sys
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'scripts'))
from command_pair import PairGate,FRAME
g=PairGate(15/3.6);t=1_000_000_000
assert g.receive('speed',t,FRAME,15/3.6,t,t)[0] is None
p,why=g.receive('steering',t,FRAME,.1,t,t)
assert why=='ACCEPTED' and p[0]==15/3.6
assert not g.tick(t+151_000_000,t+151_000_000)
g=PairGate(15/3.6)
assert g.receive('speed',t,FRAME,16/3.6,t,t)[1]=='INVALID'
print('ROS76 speed ceiling and watchdog invariants PASS')
