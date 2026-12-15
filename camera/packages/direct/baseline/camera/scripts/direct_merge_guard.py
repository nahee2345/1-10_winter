"""Experimental current-image merge and yellow-envelope guard; no simulator pose."""
import math
import cv2
import numpy as np

L=.257
CAMERA_X=.1285
MAX_K=math.tan(math.radians(28.))/L
# Same provisional envelope as independent supervisor, plus raster allowance.
X_MIN,X_MAX,HALF_WIDTH=-.12,.38,.12
MARGIN=.012
TARGET=.035


def yellow_points(mask,res):
    stride=max(1,round(.01/res))
    h,w=mask.shape
    r0=max(0,h-int(math.ceil(1.55/res)))
    a=mask[r0:,:]
    hh=a.shape[0]//stride*stride;ww=w//stride*stride
    if not hh or not ww:return np.empty((0,2))
    cells=cv2.resize(a[:hh,:ww],(ww//stride,hh//stride),interpolation=cv2.INTER_AREA)
    r,c=np.nonzero(cells)
    x=(h-r0-(r+.5)*stride)*res+CAMERA_X
    y=(w/2-(c+.5)*stride)*res
    keep=(x<=1.65)&(np.abs(y)<=.85)
    return np.column_stack((x[keep],y[keep]))


def observed_points(scales,near_res,wide_res):
    a=yellow_points(scales[0]['result']['yellow'],near_res)
    if len(scales)<2:return a
    b=yellow_points(scales[1]['result']['yellow'],wide_res)
    b=b[(b[:,0]>.85)|(np.abs(b[:,1])>.74)]
    return np.vstack((a,b))


def arc(k,s):
    s=np.asarray(s,float)
    if abs(k)<1e-8:return np.column_stack((s,np.zeros_like(s)))
    return np.column_stack((np.sin(k*s)/k,(1-np.cos(k*s))/k))


def clearance(points,k,horizon):
    s=np.linspace(0.,horizon,max(2,int(math.ceil(horizon/.035))+1))
    xy=arc(k,s);t=k*s
    dx=points[None,:,0]-xy[:,0,None];dy=points[None,:,1]-xy[:,1,None]
    c=np.cos(t)[:,None];sn=np.sin(t)[:,None]
    u=c*dx+sn*dy;v=-sn*dx+c*dy
    du=np.maximum(X_MIN-u,u-X_MAX);dv=np.abs(v)-HALF_WIDTH
    d=np.hypot(np.maximum(du,0),np.maximum(dv,0))+np.minimum(np.maximum(du,dv),0)
    return float(d.min())-MARGIN


def paths_xy(paths):
    out=[]
    for p in paths:
        a=np.asarray(p.get('points_xy_m',[]),float)
        if a.ndim!=2 or a.shape[1]!=2 or len(a)<4 or not np.isfinite(a).all():continue
        if p.get('length_m',0)<.25:continue
        a=a.copy();a[:,0]+=CAMERA_X
        out.append(a)
    return out


def path_error(a,k,horizon):
    if a is None:return math.inf
    s=np.array([.30,max(.30,horizon)])
    q=arc(k,s)
    return float(np.linalg.norm(q[:,None,:]-a[None,:,:],axis=2).min(axis=1).max())


def unique_path(near,k):
    scored=sorted([(path_error(a,k,.40),i,a) for i,a in enumerate(near) if abs(a[0,1])<=.20],key=lambda x:x[0])
    if not scored or scored[0][0]>.10:return None
    if len(scored)>1 and scored[1][0]-scored[0][0]<.025:return None
    return scored[0][2]


def short_recovery(near,wide,anchor):
    if anchor is None:return None
    pool=[]
    for a in wide:
        if a[0,0]>.45+CAMERA_X or abs(a[0,1])>.20 or abs(a[0,1]-anchor)>.12:continue
        # A short recovery may not contradict a current near observation.
        central=[n for n in near if abs(n[0,1])<=.22]
        if central and not any(np.linalg.norm(n[:min(6,len(n)),None,:]-a[None,:,:],axis=2).min(axis=1).max()<=.075 for n in central):continue
        for d in (.42,.36):
            r=np.linalg.norm(a,axis=1);ix=np.flatnonzero(r>=d)
            if not ix.size or ix[0]==0:continue
            i=int(ix[0]);p=a[i-1]+(a[i]-a[i-1])*(d-r[i-1])/max(r[i]-r[i-1],1e-9)
            if p[0]<=.20 or abs(p[1])>.30:continue
            k=float(np.clip(2*p[1]/np.dot(p,p),-MAX_K,MAX_K))
            if path_error(a,k,.30)<=.10:
                pool.append((a,k));break
    return pool[0] if len(pool)==1 else None


class MergeGuard:
    def __init__(self):
        self.last_good=None;self.adjusted=0;self.slowed=0;self.stopped=0;self.recovered=0;self.unobserved=0
        self.reason='START';self.predicted=None;self.point_count=0;self.horizon=None
    def apply(self,v,w,state,paths,wide,points,stamp,anchor):
        self.predicted=None;self.horizon=None;self.point_count=len(points);self.reason='BASE'
        near=paths_xy(paths);far=paths_xy(wide)
        recovery=False
        if v<=0:
            if state not in ('CENTRAL_PATH_UNCERTAIN','LOOKAHEAD_NOT_OBSERVED'):return v,w,state
            fresh=self.last_good is not None and 0<stamp-self.last_good<=500_000_000
            r=short_recovery(near,far,anchor) if fresh else None
            if r is None or len(points)<8:
                self.reason='RECOVERY_NO_UNIQUE_OBSERVED_ARC';return 0.,0.,state
            a,k=r;v=.30;w=v*k;recovery=True
        else:
            k=w/v;a=unique_path(near,k)
            if state=='RECOVERING_WIDE':
                a=unique_path(far,k);recovery=True
                if a is None:
                    self.stopped+=1;self.reason='RECOVERY_NO_UNIQUE_OBSERVED_ARC';return 0.,0.,'CENTRAL_PATH_UNCERTAIN'
        if len(points)<8:
            self.unobserved+=1;self.reason='YELLOW_UNOBSERVED'
            if recovery:self.stopped+=1;return 0.,0.,'YELLOW_PATH_UNSAFE'
            self.last_good=stamp
            return v,w,state
        horizon=.30 if recovery else float(np.clip(.30+.25*v,.45,.85))
        self.horizon=horizon
        current=clearance(points,k,horizon);self.predicted=current
        if current>=TARGET:
            if recovery:
                self.recovered+=1;self.reason='CURRENT_ARC_RECOVERY'
                return min(v,.30),min(v,.30)*k,'RECOVERING_WIDE'
            self.last_good=stamp;self.reason='YELLOW_CLEAR';return v,w,state
        # Try small bounded steering changes only with current white-path support.
        best=(current,k)
        if a is not None:
            for dk in (-.15,.15,-.30,.30,-.45,.45):
                q=float(np.clip(k+dk,-MAX_K,MAX_K))
                if path_error(a,q,min(horizon,.50))>.10:continue
                d=clearance(points,q,horizon)
                if d>best[0]+.004:best=(d,q)
        d,q=best;self.predicted=d
        if d<=0:
            # Only a short, observed, positively clear crawl, never a stale command.
            horizon=.25;self.horizon=horizon
            options=[k,q] if a is not None else []
            safe=[(clearance(points,z,horizon),z) for z in options if path_error(a,z,.30)<=.10]
            if not safe or max(safe)[0]<TARGET:
                self.stopped+=1;self.reason='YELLOW_PREDICTED_OVERLAP';return 0.,0.,'YELLOW_PATH_UNSAFE'
            d,q=max(safe);self.predicted=d;cap=min(v,.30);self.reason='YELLOW_SHORT_CRAWL'
        else:
            cap=min(v,.30 if recovery else (.85 if d<TARGET else 1.10));self.reason='YELLOW_APPROACH_LIMIT'
        if q!=k:self.adjusted+=1
        if cap<v:self.slowed+=1
        if recovery:self.recovered+=1;state='RECOVERING_WIDE'
        else:self.last_good=stamp
        return cap,cap*q,state

    def evidence(self):
        return dict(merge_guard_adjusted_frames=self.adjusted,merge_guard_slowed_frames=self.slowed,
                    merge_guard_stop_frames=self.stopped,merge_guard_recovery_frames=self.recovered,
                    merge_guard_unobserved_frames=self.unobserved)
