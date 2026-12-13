"""Current-frame curved guide and swept-arc selection. No pose or map input."""
import math
import numpy as np

CAMERA_X=.1285
MAX_K=math.tan(math.radians(28))/.257


def guide_samples(a):
    p=np.asarray(a,float).copy()
    if p.ndim!=2 or p.shape[1]!=2 or len(p)<4 or not np.isfinite(p).all():return None
    p[:,0]+=CAMERA_X
    if not .05<=p[0,0]<=.48 or abs(p[0,1])>.20:return None
    s=np.r_[0.,np.cumsum(np.linalg.norm(np.diff(p,axis=0),axis=1))]
    keep=np.r_[True,np.diff(s)>1e-6];s=s[keep];p=p[keep]
    if s[-1]<.30:return None
    return p,s


def arc(k,s):
    s=np.asarray(s,float)
    if abs(k)<1e-8:return np.column_stack((s,np.zeros_like(s)))
    return np.column_stack((np.sin(k*s)/k,(1-np.cos(k*s))/k))


def choose_arc(a,points,clearance,base_k,previous_k=0.):
    """Select a bounded observed-guide arc; short crawl only with positive margin."""
    g=guide_samples(a)
    if g is None or len(points)<8:return None
    p,s=g
    # Use arc length rather than x interpolation: tight turns can fold in x.
    start=float(np.linalg.norm(p[0]));stations=s+start
    if stations[-1]<.48:return None
    targets=[]
    for d in (.45,.55,.70):
        if stations[0]<=d<=stations[-1]:
            q=np.array([np.interp(d,stations,p[:,j]) for j in (0,1)])
            if q[0]>.15 and np.dot(q,q)>.04:targets.append(float(2*q[1]/np.dot(q,q)))
    if not targets:return None
    # A negative current clearance is never cleared by choosing a new steering angle.
    if clearance(points,0.,0.)<=.006:return None
    seed=float(np.clip(targets[0],-MAX_K,MAX_K))
    ks=np.clip([base_k,seed,*targets,seed-.22,seed+.22,seed-.44,seed+.44],-MAX_K,MAX_K)
    ks=np.unique(np.round(ks,5))
    for horizon,min_margin,cap in ((.55,.018,1.35),(.36,.012,.85),(.22,.008,.35)):
        if stations[-1]<horizon+.08:continue
        probe=np.linspace(max(.18,stations[0]),horizon+.08,5)
        ref=np.column_stack([np.interp(probe,stations,p[:,j]) for j in (0,1)])
        best=None
        for k in ks:
            q=arc(float(k),probe)
            error=float(np.sqrt(np.mean(np.sum((q-ref)**2,axis=1))))
            # Never take a distant off-guide shortcut to gain yellow clearance.
            if error>.09:continue
            d=clearance(points,float(k),horizon)
            if d<min_margin:continue
            score=error+.018*abs(k-previous_k)-.20*min(d,.05)
            if best is None or score<best[0]:best=(score,float(k),float(d),cap,horizon,error)
        if best is not None:return best[1:]
    return None
