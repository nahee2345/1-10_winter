"""Conservative camera-only output gate for degraded frame cadence.
The caps are experimental, not measured braking guarantees.
"""
import math

def limit_command(v,w,period,age,clearance):
    if v<=0:return 0.,0.,'NO_MOTION'
    if clearance is None or not math.isfinite(clearance) or clearance<=0:
        return 0.,0.,'BOUNDARY_UNCONFIRMED'
    if not (math.isfinite(period) and math.isfinite(age) and 0<=age<=.15 and 0<period<=.15):
        return 0.,0.,'FRAME_TIMING_INVALID'
    # Cap distance between updates under slow delivery; retain original curvature.
    cap=min(v,.075/max(.02,period,age))
    if clearance<.025:cap=min(cap,.60)
    elif clearance<.045:cap=min(cap,1.10)
    return cap,w*cap/v,'LIMITED' if cap<v-1e-9 else 'CLEAR'

def update_period(previous,gap):
    # Reject the actual long gap, not subsequent valid fresh frames.
    if not math.isfinite(gap) or gap<=0:return float('inf')
    if gap>.15 or previous>.15:return gap
    return max(gap,.85*previous+.15*gap)
