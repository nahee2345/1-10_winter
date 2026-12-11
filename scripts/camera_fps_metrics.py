"""Measure distinct camera frames on sensor and arrival clocks, never infer FPS from SDF."""
import math,statistics
TARGET=60.
# Provisional measurement tolerance, not an official acceptance change.
LOW=59.
def summarize(rows):
    valid=[r for r in rows if r['valid']]
    stamps=[r['stamp_ns'] for r in valid]
    unique=[]
    last=None
    duplicate=backwards=0
    for r in valid:
        t=r['stamp_ns']
        if last is not None and t<=last:
            duplicate+=int(t==last);backwards+=int(t<last)
            continue
        unique.append(r);last=t
    span=(unique[-1]['stamp_ns']-unique[0]['stamp_ns'])/1e9 if len(unique)>1 else 0.
    wall=(unique[-1]['arrival_ns']-unique[0]['arrival_ns'])/1e9 if len(unique)>1 else 0.
    gaps=[(b['stamp_ns']-a['stamp_ns'])/1e9 for a,b in zip(unique,unique[1:])]
    sim_fps=(len(unique)-1)/span if span>0 else 0.
    wall_fps=(len(unique)-1)/wall if wall>0 else 0.
    connection=bool(unique) and len(valid)==len(rows) and duplicate==0 and backwards==0
    enough=span>=10.
    return dict(target_fps=TARGET,provisional_min_fps=LOW,received_frames=len(rows),unique_valid_frames=len(unique),
        malformed_frames=len(rows)-len(valid),duplicate_frames=duplicate,backwards_timestamps=backwards,
        sim_span_s=span,wall_span_s=wall,sim_fps=sim_fps,wall_fps=wall_fps,
        median_sensor_interval_ms=1000*statistics.median(gaps) if gaps else None,
        max_sensor_interval_ms=1000*max(gaps) if gaps else None,
        gaps_over_25ms=sum(g>.025 for g in gaps),
        connection_status='PASS' if connection else 'FAIL',
        sim_60fps_status='PASS' if connection and enough and sim_fps>=LOW else 'FAIL',
        wall_60fps_status='PASS' if connection and enough and wall_fps>=LOW else 'FAIL')
if __name__=='__main__':
    r=[dict(stamp_ns=round(i*1e9/60),arrival_ns=round(i*1e9/60),valid=True) for i in range(601)]
    assert summarize(r)['sim_60fps_status']=='PASS'
    assert summarize(r[::2])['sim_60fps_status']=='FAIL'
    assert summarize(r+[r[-1]])['connection_status']=='FAIL'
    assert summarize([dict(x,arrival_ns=2*x['arrival_ns']) for x in r])['wall_60fps_status']=='FAIL'
    print('Camera FPS metric selftest PASS')
