"""Current-frame near/wide agreement for stationary reacquisition."""
import math
import numpy as np

CAMERA_X=.1285
MAX_K=math.tan(math.radians(28))/.257


def samples(p):
    a=np.asarray(p['points_xy_m'],float)
    if a.ndim!=2 or a.shape[1]!=2 or len(a)<4 or not np.isfinite(a).all():return None
    if np.any(np.diff(a[:,0])<-.005):return None
    x,i=np.unique(a[:,0]+CAMERA_X,return_index=True);y=a[i,1]
    if x[0]>.48 or x[-1]<.55 or x[-1]-x[0]<.20:return None
    return x,y


def reacquire(near,wide,points,clearance,anchor=None):
    """No stale steering replay: choose a uniquely supported current corridor."""
    if len(points)<8:return None
    choices=[]
    for n in near:
        a=samples(n)
        if a is None:continue
        x,y=a
        for w in wide:
            b=samples(w)
            if b is None:continue
            u,z=b;lo=max(x[0],u[0]);hi=min(x[-1],u[-1],lo+.65)
            if hi-lo<.20 or not lo<=.55<=u[-1]:continue
            q=np.linspace(lo,hi,9);err=np.abs(np.interp(q,x,y)-np.interp(q,u,z))
            if err.max()>.055:continue
            lateral=float(np.interp(.55,u,z))
            if abs(lateral)>.20:continue
            k=2*lateral/(.55**2+lateral**2)
            if abs(k)>MAX_K:continue
            d=clearance(points,k,.30)
            if d<.035:continue
            at=float(np.interp(lo,u,z))
            score=abs(lateral)+float(err.mean())+.25*abs(at-anchor) if anchor is not None else abs(lateral)+float(err.mean())
            choices.append((score,k,at,n,w,d))
    if not choices:return None
    choices.sort(key=lambda c:c[0]);best=choices[0]
    # Near-identical directions may be duplicates of the same stripe.
    if any(c[0]-best[0]<.035 and abs(c[1]-best[1])>.12 for c in choices[1:]):return None
    return best[1:]
