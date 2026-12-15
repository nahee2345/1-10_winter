"""Transport-neutral JSON Lines adapter (stdin/stdout), no external deps.

Caller sends scans stamped in a monotonic clock, at acquisition end.
null range = unknown; string "inf" = no return. No Gazebo truth.
Send {"now": ...} watchdog query from the SAME clock even without scans.
This is not a hardware driver or actuator. No autonomous watchdog timer.
"""
import json
import sys
from c1_core import Scan
from c1_perception import Perception
from c1_grid import grid
from c1_track_zone import Zone,label_report

def main():
    engine=Perception()
    invalid=False
    for line in sys.stdin:
        try:
            msg=json.loads(line)
            if 'ranges' in msg:
                scan=Scan([float('nan') if r is None else float(r) for r in msg['ranges']],
                          float(msg['angle_min']),float(msg['angle_increment']),float(msg['stamp']))
                report=engine.ingest(scan)
                invalid=False
                if msg.get('grid',False):report={**report,'grid':grid(scan)}
                z=msg.get('yellow_boundary')
                zone=None if z is None else Zone(float(z['stamp']),
                    tuple(tuple(map(float,p)) for p in z['left']),
                    tuple(tuple(map(float,p)) for p in z['right']),
                    z['frame'],z.get('observed',False) is True)
                report=label_report(report,zone)
                engine.report=report
            elif 'now' in msg:
                report=engine.status(float(msg['now']))
                if invalid and report['health']!='STALE':
                    report=dict(health='INVALID',risk='UNKNOWN',visibility_verified=False,lane_change_allowed=False)
            else:raise ValueError('scan or watchdog now required')
        except (ValueError,TypeError,KeyError,OverflowError) as e:
            invalid=True
            report=dict(health='INVALID',risk='UNKNOWN',error=str(e),
                        visibility_verified=False,lane_change_allowed=False)
        print(json.dumps(report,allow_nan=False,separators=(',',':')),flush=True)

if __name__=='__main__':
    main()
