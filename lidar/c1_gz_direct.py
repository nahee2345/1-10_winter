"""Native Gazebo Harmonic -> C1 scan-only perception. No ROS or truth pose.
Uses gz-transport13 and gz-msgs10 system Python packages. Native GPU lidar
is instantaneous; no real C1 scan-order or hardware timing equivalence claimed.
Simulation timestamps drive tracking; wall clock drives transport watchdog.
"""
import argparse
import json
import time
from threading import Condition
from math import isfinite,inf
from c1_core import Scan,MIN_RANGE,MAX_RANGE
from c1_perception import Perception,valid_geometry
from c1_realistic import RollingC1,Profile
from c1_pipeline_v3 import FrontC1V3
from c1_tracking import Pose,DEFAULT_MASK
from c1_relative import RelativeC1,mount_shadows

TOPIC='/lidar/c1/scan'

def convert(msg):
    n=int(msg.count)
    if n<2 or n>2048 or int(msg.vertical_count)!=1 or len(msg.ranges)!=n:
        raise ValueError('expected one horizontal scan row')
    if not msg.HasField('header') or not msg.header.HasField('stamp'):
        raise ValueError('missing simulation timestamp')
    t=msg.header.stamp
    if t.sec<0 or not 0<=t.nsec<1000000000:raise ValueError('invalid stamp')
    lo,hi,step=float(msg.angle_min),float(msg.angle_max),float(msg.angle_step)
    if not all(map(isfinite,(lo,hi,step))) or step==0 or abs(lo+(n-1)*step-hi)>1e-4:
        raise ValueError('inconsistent scan angles')
    if abs(msg.range_min-MIN_RANGE)>1e-4 or abs(msg.range_max-MAX_RANGE)>1e-4:
        raise ValueError('unexpected range configuration')
    scan=Scan(tuple(float(x) for x in msg.ranges),lo,step,t.sec+t.nsec*1e-9)
    if not valid_geometry(scan):raise ValueError('invalid scan geometry')
    return scan

class Latest:
    def __init__(self):
        self.cv=Condition();self.pending=None;self.received=0;self.dropped=0
    def put(self,item):
        with self.cv:
            self.received+=1
            if self.pending is not None:self.dropped+=1
            self.pending=item
            self.cv.notify()
    def take(self,timeout):
        with self.cv:
            self.cv.wait_for(lambda:self.pending is not None,timeout)
            item=self.pending;self.pending=None
            return item

def emit(report):
    print(json.dumps(report,allow_nan=False,separators=(',',':')),flush=True)

def main():
    ap=argparse.ArgumentParser()
    ap.add_argument('--topic',default=None)
    ap.add_argument('--realistic',action='store_true')
    ap.add_argument('--relative-height-mm',type=float,default=104.8)
    ap.add_argument('--relative-only',action='store_true',help='C1 only, moving ego, no absolute odometry')
    ap.add_argument('--stationary-v3',action='store_true',help='parked ego only; known zero motion, no truth pose')
    ap.add_argument('--hz',type=float,default=10.)
    ap.add_argument('--seed',type=int,default=1)
    ap.add_argument('--dark-scene',action='store_true')
    ap.add_argument('--frames',type=int,default=0,help='exit after N valid scans; zero runs continuously')
    ap.add_argument('--timeout',type=float,default=30.,help='startup and finite-run wall timeout')
    ap.add_argument('--watchdog',type=float,default=.5)
    ap.add_argument('--unmasked-fixture',action='store_true',help='only for unobstructed sensor fixture')
    args=ap.parse_args()
    if args.frames<0 or args.timeout<=0 or args.watchdog<=0:ap.error('invalid limits')
    from gz.transport13 import Node
    from gz.msgs10.laserscan_pb2 import LaserScan
    args.topic=args.topic or ('/lidar/c1/snapshot' if args.realistic else TOPIC)
    rolling=RollingC1(Profile(hz=args.hz,dark_scene=args.dark_scene),args.seed) if args.realistic else None
    box=Latest()
    def callback(msg):
        arrival=time.monotonic()
        try:
            scan=convert(msg)
            if rolling:
                for f in rolling.push(scan):
                    box.put((arrival,f.scan,None,dict(acquisition_s=f.acquisition_s,
                        source_missing=f.source_missing,simulated_dropout=f.dropped,
                        emitted_at_sim_s=f.emitted_at_sim_s)))
            else:box.put((arrival,scan,None,dict(acquisition_s=0.)))
        except (ValueError,TypeError,OverflowError) as exc:box.put((arrival,None,str(exc),{}))
    node=Node()
    if not node.subscribe(LaserScan,args.topic,callback):raise RuntimeError('subscribe failed')
    if args.relative_only and args.stationary_v3:ap.error('select one perception mode')
    engine=(RelativeC1(boxes=()) if args.unmasked_fixture else RelativeC1(boxes=mount_shadows(args.relative_height_mm))) if args.relative_only else (Perception(mask=()) if args.unmasked_fixture else Perception())
    v3=FrontC1V3(mask=() if args.unmasked_fixture else DEFAULT_MASK) if args.stationary_v3 else None
    origin=Pose(0.,0.,0.)
    start=time.monotonic();last_arrival=start;processed=0;stale=False
    while True:
        item=box.take(min(.1,args.watchdog))
        now=time.monotonic()
        if (processed==0 or args.frames) and now-start>args.timeout:
            emit(dict(health='TIMEOUT',processed=processed,lane_change_allowed=False))
            return 2
        if item is None:
            if now-last_arrival>args.watchdog and not stale:
                emit(dict(health='STALE',source='wall_watchdog',lane_change_allowed=False,processed=processed))
                stale=True
            continue
        arrival,scan,error,meta=item
        if error is not None or now-arrival>args.watchdog:
            emit(dict(health='INVALID' if error else 'STALE',error=error,lane_change_allowed=False))
            continue
        try:
            report=engine.ingest(scan,meta['acquisition_s']) if args.relative_only else engine.ingest(scan)
            if v3 is not None:
                v3.ingest(scan,origin,origin,meta['acquisition_s'])
                report['v3']=v3.report(scan.stamp,origin,(0.,0.),advise=False)
                report['v3_tracks']=[dict(id=t.id,points_m=t.points,velocity_mps=t.velocity,fresh=t.stamp==scan.stamp) for t in v3.tracks]
        except ValueError as exc:
            # Simulator reset / duplicate stamps must not silently reuse tracks.
            emit(dict(health='INVALID',error=str(exc),lane_change_allowed=False))
            return 3
        last_arrival=arrival;stale=False;processed+=1
        finite=[x for x in scan.ranges if isfinite(x) and MIN_RANGE<=x<=MAX_RANGE]
        emit(dict(report,**meta,source='gazebo_rolling' if rolling else 'gazebo_native',topic=args.topic,scan_count=len(scan.ranges),
                  finite_returns=len(finite),min_range_m=min(finite) if finite else None,
                  received=box.received,dropped=box.dropped,processed=processed,
                  processing_ms=(time.monotonic()-arrival)*1000,
                  relative_only=args.relative_only,raw_ranges=[x if isfinite(x) else ('inf' if x==inf else None) for x in scan.ranges]))
        if args.frames and processed>=args.frames:return 0

if __name__=='__main__':
    raise SystemExit(main())
