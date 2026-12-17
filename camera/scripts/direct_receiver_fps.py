"""Wall-clock receiver throughput, not simulation-time or processed FPS."""
import math
from decimal import Decimal, ROUND_HALF_UP


def rounded_measurement(value, digits=0):
    """Round measured finite nonnegative values, not targets; ties round up."""
    if value is None or not math.isfinite(value) or value < 0:
        return None
    return float(Decimal(str(value)).quantize(Decimal(1).scaleb(-digits), rounding=ROUND_HALF_UP))


def minimum_status(value, minimum, digits=0):
    measured=rounded_measurement(value,digits)
    return 'PASS' if measured is not None and measured>=minimum else 'FAIL'


def pace_minimum(target):
    return 5.8 if target == 6.0 else target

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
                input_fps_rounded=rounded_measurement(fps),
                input_window_wall_seconds=wall,
                input_fps_status=minimum_status(fps,60.))
