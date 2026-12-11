"""Experimental low-speed camera-only pure pursuit; no track or pose input."""
import math
import numpy as np
L=.257
CAMERA_X=.1285
MAX_K=math.tan(math.radians(28))/L
MAX_SPEED=6./3.6
def command(paths,speed=.30):
    if not math.isfinite(speed) or not 0<speed<=MAX_SPEED:raise ValueError('test speed must be <=6km/h')
    # Stay with central observed stripe; stop rather than switch to adjacent stripe.
    candidates=[]
    for p in paths:
        a=np.asarray(p['points_xy_m'],float)
        if a.ndim!=2 or a.shape[1]!=2 or len(a)<4 or not np.isfinite(a).all():continue
        if abs(a[0,1])>.20 or p['length_m']<.25:continue
        candidates.append(a)
    if len(candidates)!=1:return 0.,0.,'CENTRAL_PATH_UNCERTAIN'
    a=candidates[0].copy();a[:,0]+=CAMERA_X
    distances=np.linalg.norm(a,axis=1)
    ix=np.flatnonzero(distances>=.55)
    if not ix.size:return 0.,0.,'LOOKAHEAD_NOT_OBSERVED'
    i=int(ix[0]);p=a[i]
    if i>0 and distances[i]>distances[i-1]:
        p=a[i-1]+(a[i]-a[i-1])*(.55-distances[i-1])/(distances[i]-distances[i-1])
    if p[0]<=.20 or abs(p[1])>.35:return 0.,0.,'TARGET_UNSAFE'
    k=float(np.clip(2*p[1]/np.dot(p,p),-MAX_K,MAX_K))
    return speed,speed*k,'TRACKING'
