"""Report actual capture/replay latency and rates without treating inverse latency as delivery rate."""
import json,sys,statistics,math
from pathlib import Path

def percentile(values,p):
    a=sorted(values)
    i=(len(a)-1)*p/100
    lo=math.floor(i);hi=math.ceil(i)
    return a[lo]+(a[hi]-a[lo])*(i-lo)

def latency(values):
    if not values:return dict(samples=0)
    if any(not math.isfinite(x) or x<=0 for x in values):raise ValueError('invalid latency')
    mean=statistics.mean(values);median=statistics.median(values)
    return dict(samples=len(values),mean_ms=mean,p50_ms=median,p95_ms=percentile(values,95),
                p99_ms=percentile(values,99),min_ms=min(values),max_ms=max(values),
                serial_equivalent_fps=1000/mean,inverse_p50_fps=1000/median,
                within_150ms=sum(x<=150 for x in values))
def summarize(root):
    report=dict(scope='measured evidence only; inverse latency is not actual delivered FPS')
    modes={}
    for p in sorted((root/'scenarios').glob('*/captured/perception.json')):
        records=json.loads(p.read_text())
        if len(records)!=6:raise ValueError('incomplete actual frame replay')
        for row in records:modes.setdefault(row['mode'],[]).append(row['processing_ms'])
    if modes:
        report['scenario_replay']={m:latency(v) for m,v in modes.items()}
        report['scenario_count']=len(list((root/'scenarios').glob('*/captured/perception.json')))
    p=root/'ros'/'ros_summary.json'
    if p.exists():
        a=json.loads(p.read_text());t=a['frame_timings'];window=a['active_receive_window_s']
        # Count distinct valid measurements, not repeated heartbeat status messages.
        good={x['stamp_ns'] for x in t if x['state']=='FRAME_PROCESSED' and x['wall']<=window}
        report['ros_live']=dict(latency=latency([x['total_ms'] for x in t]),
            active_wall_s=window,observed_input_frames=a['received_images'],
            observed_unique_valid_frames=len(good),observed_valid_fps=len(good)/window if window>0 else None,
            matched_valid_frames=a['unique_valid_matched_stamps'],checks=a['checks'])
    p=root/'native'/'summary.json'
    if p.exists():report['native_capture']=json.loads(p.read_text())
    p=root/'scale_pair_summary.json'
    if p.exists():report['paired_scale_replay']=json.loads(p.read_text())
    return report
if __name__=='__main__':
    root=Path(sys.argv[1])
    report=summarize(root)
    (root/'fps_summary.json').write_text(json.dumps(report,indent=2,allow_nan=False))
    print(json.dumps(report,indent=2,allow_nan=False))
