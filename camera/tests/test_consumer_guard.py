import sys,itertools
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'scripts'))
from consumer_guard import ConsumerGuard
MS=1_000_000
T=1_000*MS
def packets(stamp):
    base=dict(stamp_ns=stamp,valid_until_ns=stamp+150*MS,diagnostic_only=True,free_space='UNKNOWN')
    return {'status':dict(base,state='FRAME_PROCESSED'),
            'graph':dict(base,state='OBSERVATION_GRAPH',epoch=1,frame='odom',nodes=[dict(kind='WHITE',state='OBSERVED_CANDIDATE',last_seen_ns=stamp)]),
            'geometry':dict(base,state='GEOMETRY_ONLY',epoch=1,frame='odom',lanes=[dict(lane_id=1)])}
def deliver(g,stamp,now,wall,order=('status','graph','geometry')):
    p=packets(stamp)
    for k in order:g.ingest(k,p[k],now,wall)
def run():
    for order in itertools.permutations(ConsumerGuard.required):
        g=ConsumerGuard();deliver(g,T,T,0,order);assert g.report(T,0)['valid']
        g.ingest('status',packets(T)['status'],T+100*MS,100*MS)
        assert not g.report(T+151*MS,151*MS)['valid']
        deliver(g,T,T+151*MS,151*MS);assert not g.report(T+151*MS,151*MS)['valid']
        deliver(g,T+160*MS,T+160*MS,160*MS);assert g.report(T+160*MS,160*MS)['valid']
    g=ConsumerGuard();deliver(g,T,T,0);g.report(T+1,1)
    assert g.report(T+1,152*MS)['state']=='CLOCK_STALLED'
    g=ConsumerGuard();deliver(g,T,T,0);g.report(T+10*MS,100*MS)
    assert g.report(T+20*MS,151*MS)['state']=='RECEIPT_EXPIRED'
    g=ConsumerGuard();deliver(g,T,T,0);assert g.report(T-1,1)['state']=='CLOCK_RESET'
    g=ConsumerGuard();p=packets(T)
    g.ingest('graph',p['graph'],T,0);assert not g.report(T,0)['valid']
    g.ingest('geometry',packets(T+MS)['geometry'],T+MS,MS)
    g.ingest('status',p['status'],T+MS,MS);assert not g.report(T+MS,MS)['valid']
    g=ConsumerGuard();deliver(g,T,T,0);g.ingest('status',{'state':'PROCESSING_TIMEOUT'},T+MS,MS)
    deliver(g,T,T+MS,MS);assert not g.report(T+MS,MS)['valid']
    for kind,field,value in [('geometry','epoch',2),('graph','nodes',[]),('geometry','lanes',[]),('status','valid_until_ns',T+151*MS),('graph','diagnostic_only',False),('status','stamp_ns','bad')]:
        g=ConsumerGuard();p=packets(T);p[kind][field]=value
        for k in ('status','graph','geometry'):g.ingest(k,p[k],T,0)
        assert not g.report(T,0)['valid'],(kind,field)
    print('consumer guard checks passed')
if __name__=='__main__':run()
