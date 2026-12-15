"""Wall-clock receiver throughput, not simulation-time or processed FPS."""
import math

def input_metrics(first,last):
    if first is None or last is None:
        n=0;wall=sim=0
    else:
        n=last[0]-first[0]
        wall=(last[1]-first[1])/1e9
        sim=(last[2]-first[2])/1e9
    def rate(t):
        return n/t if n>0 and t>0 and math.isfinite(t) else None
    fps=rate(wall)
    return dict(input_target_fps=60.,input_fps_wall=fps,
                input_fps_sim=rate(sim),input_sequence_delta=n,
                input_window_wall_seconds=wall,
                input_fps_status='PASS' if fps is not None and fps>=60. else 'FAIL')
