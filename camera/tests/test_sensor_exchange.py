import sys
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'scripts'))
from sensor_exchange import ConsumerGuard,LidarInbox,export_camera,AGE,SKEW
MS=1_000_000
T=1_000*MS
def camera_packets(stamp,frame='odom'):
    base=dict(stamp_ns=stamp,valid_until_ns=stamp+AGE,diagnostic_only=True,free_space='UNKNOWN')
    def node(i,kind,state='OBSERVED_CANDIDATE'):
        return dict(id=i,kind=kind,state=state,last_seen_ns=stamp,valid_until_ns=stamp+2*AGE,
                    points_xy_m=[[.1*j,.45*i] for j in range(10)],heading_rad=[0.]*10,position_sigma_m=None)
    return {'status':dict(base,state='FRAME_PROCESSED'),
            'graph':dict(base,state='OBSERVATION_GRAPH',epoch=1,frame=frame,nodes=[node(1,'WHITE'),node(2,'YELLOW'),node(3,'WHITE','HISTORICAL_UNCONFIRMED')],adjacency_candidates=[],junction_candidates=[{'position_xy_m':[.3,.4]}]),
            'geometry':dict(base,state='GEOMETRY_ONLY',epoch=1,frame=frame,lanes=[dict(lane_id=1)])}
def lidar_packets(stamp):
    base=dict(stamp_ns=stamp,valid_until_ns=stamp+AGE,state='TRACKS_AVAILABLE',frame='odom')
    return {'tracks':dict(base,objects=[]),'status':dict(base)}
def run():
    g=ConsumerGuard();l=LidarInbox()
    def cam(stamp,now,wall,frame='odom'):
        for k,p in camera_packets(stamp,frame).items():g.ingest(k,p,now,wall)
        return export_camera(g,now,wall)
    def lidar(stamp,now,wall):
        for k,p in lidar_packets(stamp).items():l.ingest(k,p,now,wall)
    assert export_camera(g,T,0)['state']=='WAITING_MATCH'
    c=cam(T,T,0);assert len(c['lane_paths'])==len(c['road_boundaries'])==1 and not c['junction_candidates']
    assert c['lane_paths'][0]['valid_until_ns']==T+AGE and c['ego_lane_id'] is None
    assert l.pair(c,T,0)['state']=='LIDAR_UNAVAILABLE'
    lidar(T-30*MS,T,0)
    p=l.pair(c,T,0);assert p['state']=='TIME_FRAME_COMPATIBLE' and p['free_space']=='UNKNOWN' and p['object_count']==0
    lidar(T-10*MS,T,MS);l.ingest('tracks',lidar_packets(T)['tracks'],T,MS)
    assert l.pair(c,T,MS)['state']=='LIDAR_STAMP_MISMATCH'
    l.ingest('status',lidar_packets(T)['status'],T,MS)
    assert l.pair(c,T,MS)['state']=='TIME_FRAME_COMPATIBLE'
    c=cam(T+60*MS,T+60*MS,60*MS)
    assert l.pair(c,T+60*MS,60*MS)['state']=='SENSOR_SKEW_EXCEEDED'
    lidar(T+60*MS,T+60*MS,60*MS)
    assert l.pair(c,T+60*MS,60*MS)['state']=='TIME_FRAME_COMPATIBLE'
    l.ingest('status',{'state':'FAULT','stamp_ns':T+60*MS},T+61*MS,61*MS)
    lidar(T+60*MS,T+62*MS,62*MS)
    assert l.pair(c,T+62*MS,62*MS)['state']=='LIDAR_UNAVAILABLE'
    g=ConsumerGuard();assert cam(T,T,0,'fixture_static')['state']=='NON_ODOM_SOURCE'
    g=ConsumerGuard();c=cam(T,T,0)
    assert export_camera(g,T+AGE,AGE)['state']!='OBSERVATIONS_ONLY'
    g=ConsumerGuard();p=camera_packets(T);p['graph']['nodes'][0]['points_xy_m'][0]=[float('nan'),0]
    for k,v in p.items():g.ingest(k,v,T,0)
    assert export_camera(g,T,0)['state']=='MALFORMED_GEOMETRY'
    print('sensor exchange contract checks passed')
if __name__=='__main__':run()
