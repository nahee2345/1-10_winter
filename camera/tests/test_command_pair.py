import math,sys
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'scripts'))
from command_pair import PairGate,FRAME,AGE_NS,MAX_SPEED,MAX_STEER
def run():
    g=PairGate();n=1_000_000_000;w=2_000_000_000
    def recv(k,s,v,wall=w,now=n):return g.receive(k,s,FRAME,v,wall,now)
    assert recv('speed',n,2.)==(None,'WAIT_PAIR')
    assert recv('steering',n-1,.2)==(None,'MISMATCH')
    p,reason=recv('steering',n,.2);assert reason=='ACCEPTED' and abs(p[1]-2*math.tan(.2)/.257)<1e-12
    assert g.tick(w+AGE_NS,n+AGE_NS)
    assert not g.tick(w+AGE_NS+1,n+AGE_NS+1)
    assert recv('speed',n,2.)==(None,'REPLAY')
    n+=200_000_000;w+=200_000_000
    assert g.receive('speed',n,FRAME,2.,w,n)==(None,'WAIT_PAIR')
    assert g.receive('steering',n,FRAME,.2,w+AGE_NS+1,n)==(None,'WAIT_PAIR')
    assert not g.tick(w+AGE_NS+1,n)
    n+=200_000_000;w+=200_000_000
    assert g.receive('speed',n,FRAME,MAX_SPEED+1.,w,n)==((0.,0.),'INVALID')
    assert g.receive('steering',n,FRAME,0.,w,n)==(None,'REPLAY')
    n+=10_000_000
    assert g.receive('steering',n,FRAME,MAX_STEER+.01,w,n)==((0.,0.),'INVALID')
    n+=10_000_000
    assert g.receive('speed',n,FRAME,2.,w,n)==(None,'WAIT_PAIR')
    g.stop(n);assert g.receive('steering',n,FRAME,.1,w,n)==(None,'REPLAY')
    n+=10_000_000
    assert g.receive('speed',n,FRAME,2.,w,n)==(None,'WAIT_PAIR')
    assert g.receive('steering',n,FRAME,.1,w,n)[1]=='ACCEPTED'
    assert not g.tick(w+AGE_NS+1,n) # paused sim clock still expires on wall clock
    print('pair validation, mismatch, replay, stop, limits, independent wall timeout PASS')
if __name__=='__main__':run()
