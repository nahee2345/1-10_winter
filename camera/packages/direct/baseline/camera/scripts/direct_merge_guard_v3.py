"""Stage73 direct v3: support-aware observed guide matching; no pose/map input."""
import math
import numpy as np
import cv2

L=.257
CAMERA_X=.1285
MAX_K=math.tan(math.radians(28.))/L
X_MIN,X_MAX,HALF_WIDTH=-.12,.38,.12
MARGIN=.012
TARGET=.055
TRIGGER=.065
LIMIT=.12


def yellow_points(mask,res):
    # Occupancy-preserving max pooling via area average on binary 255 masks.
    stride=max(1,round(.01/res));h,w=mask.shape
    r0=max(0,h-int(math.ceil(1.55/res)))
    a=mask[r0:];hh=len(a)//stride*stride;ww=w//stride*stride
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
    # Retain wide observations wherever near occupancy is absent, including
    # the overlap. Do not assume that a missing detection means free space.
    return np.vstack((a,b))


def arc(k,s):
    s=np.asarray(s,float)
    return np.column_stack((s,np.zeros_like(s))) if abs(k)<1e-8 else np.column_stack((np.sin(k*s)/k,(1-np.cos(k*s))/k))


def profile(points,k,horizon):
    """Capped signed Euclidean clearance; exact for samples below LIMIT."""
    s=np.linspace(0.,horizon,max(2,int(math.ceil(horizon/.035))+1))
    xy=arc(k,s);t=k*s;c=np.cos(t);sn=np.sin(t)
    # A point outside this expanded world-axis bounding box cannot contribute
    # to clearance below LIMIT. This preserves the previous sample spacing.
    corners=np.array([[X_MIN,-HALF_WIDTH],[X_MIN,HALF_WIDTH],[X_MAX,-HALF_WIDTH],[X_MAX,HALF_WIDTH]])
    xx=xy[:,0,None]+c[:,None]*corners[:,0]-sn[:,None]*corners[:,1]
    yy=xy[:,1,None]+sn[:,None]*corners[:,0]+c[:,None]*corners[:,1]
    pad=LIMIT+MARGIN
    p=points[(points[:,0]>=xx.min()-pad)&(points[:,0]<=xx.max()+pad)&(points[:,1]>=yy.min()-pad)&(points[:,1]<=yy.max()+pad)]
    if not len(p):return np.full(len(s),LIMIT),s
    dx=p[None,:,0]-xy[:,0,None];dy=p[None,:,1]-xy[:,1,None]
    u=c[:,None]*dx+sn[:,None]*dy;v=-sn[:,None]*dx+c[:,None]*dy
    du=np.maximum(X_MIN-u,u-X_MAX);dv=np.abs(v)-HALF_WIDTH
    d=np.hypot(np.maximum(du,0),np.maximum(dv,0))+np.minimum(np.maximum(du,dv),0)
    return np.minimum(LIMIT,d.min(axis=1)-MARGIN),s


def paths_xy(paths):
    out=[]
    for p in paths:
        a=np.asarray(p.get('points_xy_m',[]),float)
        if a.ndim!=2 or a.shape[1]!=2 or len(a)<4 or not np.isfinite(a).all():continue
        if p.get('length_m',0)<.25:continue
        a=a.copy();a[:,0]+=CAMERA_X;out.append(a)
    return out


def path_error(a,k,horizon):
    # Camera ground origin + 27cm self mask means the central guide may
    # begin at rear-axle x=.3985m or later. Never compare a blind .30m point.
    r=np.linalg.norm(a,axis=1)
    lo=max(.30,float(r[0])+.012)
    hi=min(float(r.max())-.012,max(horizon,lo+.12))
    if lo>.65 or hi-lo<.10:return math.inf
    distances=np.linspace(lo,hi,5)
    s=distances if abs(k)<1e-8 else 2*np.arcsin(np.clip(abs(k)*distances/2,0,1))/abs(k)
    q=arc(k,s)
    return float(np.linalg.norm(q[:,None,:]-a[None,:,:],axis=2).min(axis=1).max())


def select(near,k):
    ranked=sorted([(path_error(a,k,.40),i,a) for i,a in enumerate(near) if abs(a[0,1])<=.20],key=lambda z:z[0])
    if not ranked or ranked[0][0]>.10:return None
    if len(ranked)>1 and ranked[1][0]-ranked[0][0]<.025:return None
    return ranked[0][2]


def extend(a,far):
    # Unique matching prefix in current frame, not distant branch endpoint.
    matches=[]
    for b in far:
        lo=max(a[0,0],b[0,0]);hi=min(a[-1,0],b[-1,0],lo+.5)
        if hi-lo<.15 or np.any(np.diff(a[:,0])<-.005) or np.any(np.diff(b[:,0])<-.005):continue
        x=np.linspace(lo,hi,8);d=np.abs(np.interp(x,a[:,0],a[:,1])-np.interp(x,b[:,0],b[:,1]))
        if d.max()<=.06:matches.append(b)
    return matches[0] if len(matches)==1 else a


def offset_candidates(a,k):
    """Generate curvatures toward actual guide points displaced <= 5cm."""
    r=np.linalg.norm(a,axis=1);out=[]
    lo=max(.42,float(r[0])+.025);hi=min(.75,float(r.max())-.015)
    if hi-lo<.06:return []
    for d in sorted(set([lo,(lo+hi)/2,hi]+[x for x in (.55,.65) if lo<x<hi])):
        ix=np.flatnonzero(r>=d)
        if not ix.size or ix[0]==0:continue
        i=int(ix[0]);seg=a[i]-a[i-1];length=np.linalg.norm(seg)
        if length<1e-6 or r[i]<=r[i-1]:continue
        p=a[i-1]+seg*(d-r[i-1])/(r[i]-r[i-1]);n=np.array([-seg[1],seg[0]])/length
        for off in (-.05,-.025,0.,.025,.05):
            q=p+off*n
            if q[0]<=.20:continue
            z=float(np.clip(2*q[1]/np.dot(q,q),-MAX_K,MAX_K))
            if abs(z-k)<=.90 and abs(z-k)>.025 and all(abs(z-j)>.035 for j in out):out.append(z)
    return sorted(out,key=lambda z:abs(z-k))


def recovery_path(near,far,anchor):
    if anchor is None:return None
    pool=[]
    for a in far:
        if a[0,0]>.45+CAMERA_X or abs(a[0,1])>.20 or abs(a[0,1]-anchor)>.12:continue
        central=[n for n in near if abs(n[0,1])<=.22]
        if central and not any(np.linalg.norm(n[:min(6,len(n)),None,:]-a[None,:,:],axis=2).min(axis=1).max()<=.075 for n in central):continue
        r=np.linalg.norm(a,axis=1)
        for d in (.42,.36):
            ix=np.flatnonzero(r>=d)
            if not ix.size or ix[0]==0:continue
            i=int(ix[0]);p=a[i-1]+(a[i]-a[i-1])*(d-r[i-1])/max(r[i]-r[i-1],1e-9)
            if p[0]<=.20 or abs(p[1])>.30:continue
            k=float(np.clip(2*p[1]/np.dot(p,p),-MAX_K,MAX_K))
            if path_error(a,k,.30)<=.10:pool.append((a,k));break
    return pool[0] if len(pool)==1 else None


def future_score(values,s):
    # Current-pose clearance is a hard constraint; rank future improvement
    # independently so a common starting minimum cannot mask better paths.
    return float(values[s>=.15].min()),float(values[-1])


class MergeGuard:
    def __init__(self):
        self.last_good=None;self.adjusted=0;self.slowed=0;self.stopped=0;self.recovered=0;self.unobserved=0
        self.reason='START';self.predicted=None;self.point_count=0;self.horizon=None
        self.candidates=0;self.rejected=0;self.planned_frames=0;self.initial_clearance=None;self.future_clearance=None
        self.no_guide_frames=0;self.no_offset_frames=0;self.guide_reason="NOT_EVALUATED"
    def apply(self,v,w,state,paths,wide,points,stamp,anchor):
        self.predicted=None;self.horizon=None;self.initial_clearance=None;self.future_clearance=None;self.point_count=len(points);self.reason='BASE';self.guide_reason='NOT_EVALUATED'
        recovery=False;a=None
        if v<=0:
            if state not in ('CENTRAL_PATH_UNCERTAIN','LOOKAHEAD_NOT_OBSERVED'):return v,w,state
            fresh=self.last_good is not None and 0<stamp-self.last_good<=500_000_000
            r=recovery_path(paths_xy(paths),paths_xy(wide),anchor) if fresh else None
            if r is None or len(points)<8:self.reason='RECOVERY_NO_UNIQUE_OBSERVED_ARC';return 0.,0.,state
            a,k=r;v=.30;w=v*k;recovery=True
        else:
            k=w/v;recovery=state=='RECOVERING_WIDE'
            if recovery:
                a=select(paths_xy(wide),k)
                if a is None:self.stopped+=1;self.reason='RECOVERY_NO_UNIQUE_OBSERVED_ARC';return 0.,0.,'CENTRAL_PATH_UNCERTAIN'
        if len(points)<8:
            self.unobserved+=1;self.reason='YELLOW_UNOBSERVED'
            if recovery:self.stopped+=1;return 0.,0.,'YELLOW_PATH_UNSAFE'
            self.last_good=stamp;return v,w,state
        horizon=.30 if recovery else float(np.clip(.30+.25*v,.45,.85));self.horizon=horizon
        values,s=profile(points,k,horizon);current=float(values.min());self.predicted=current
        self.initial_clearance=float(values[0]);self.future_clearance=future_score(values,s)[0]
        if self.initial_clearance<=0:
            self.stopped+=1;self.reason='YELLOW_CURRENT_OVERLAP';return 0.,0.,'YELLOW_PATH_UNSAFE'
        if current>=TRIGGER:
            if recovery:self.recovered+=1;self.reason='CURRENT_ARC_RECOVERY';return min(v,.30),min(v,.30)*k,'RECOVERING_WIDE'
            self.last_good=stamp;self.reason='YELLOW_CLEAR';return v,w,state
        if a is None:
            a=select(paths_xy(paths),k)
            if a is not None:a=extend(a,paths_xy(wide))
        best_k=k;best_values=values;best_score=future_score(values,s);self.planned_frames+=1
        choices=offset_candidates(a,k) if a is not None else []
        if a is None:
            self.no_guide_frames+=1;self.guide_reason='NO_UNIQUE_OBSERVED_GUIDE'
        elif not choices:
            self.no_offset_frames+=1;self.guide_reason='NO_SUPPORTED_OFFSET'
        else:
            self.guide_reason='CANDIDATES_GENERATED'
        if a is not None:
            for q in choices:
                self.candidates+=1
                if path_error(a,q,min(horizon,.60))>.075:self.rejected+=1;continue
                test,_=profile(points,q,horizon);minimum=float(test.min());score=future_score(test,s)
                if minimum<=0 or minimum<current-.001:self.rejected+=1;continue
                if (score[0]>best_score[0]+.003 or (score[0]>=best_score[0]-.001 and score[1]>best_score[1]+.008)):
                    best_k,best_values,best_score=q,test,score
                    if min(test)>=TARGET:break
        d=float(best_values.min());self.predicted=d;self.future_clearance=best_score[0]
        if d<=0:
            # A short crawl still needs positive observed clearance and a
            # unique observed guide; never move when current pose overlaps.
            if a is None:self.stopped+=1;self.reason='YELLOW_NO_SUPPORTED_ARC';return 0.,0.,'YELLOW_PATH_UNSAFE'
            options=[]
            for q in (k,*offset_candidates(a,k)):
                if path_error(a,q,.30)>.075:continue
                test,_=profile(points,q,.25);m=float(test.min())
                if m>=TARGET:options.append((m,-abs(q-k),q))
            if not options:self.stopped+=1;self.reason='YELLOW_PREDICTED_OVERLAP';return 0.,0.,'YELLOW_PATH_UNSAFE'
            d,_,best_k=max(options);self.horizon=.25;self.predicted=d;cap=min(v,.30);self.reason='YELLOW_SHORT_CRAWL'
        else:
            cap=min(v,.30 if recovery else (.85 if d<TARGET else 1.10));self.reason='OFFSET_ARC' if best_k!=k else 'YELLOW_APPROACH_LIMIT'
        if best_k!=k:self.adjusted+=1
        if cap<v:self.slowed+=1
        if recovery:self.recovered+=1;state='RECOVERING_WIDE'
        else:self.last_good=stamp
        return cap,cap*best_k,state
    def evidence(self):
        return dict(merge_guard_adjusted_frames=self.adjusted,merge_guard_slowed_frames=self.slowed,merge_guard_stop_frames=self.stopped,merge_guard_recovery_frames=self.recovered,merge_guard_unobserved_frames=self.unobserved,offset_planned_frames=self.planned_frames,offset_candidates=self.candidates,offset_rejected=self.rejected,offset_no_guide_frames=self.no_guide_frames,offset_no_offset_frames=self.no_offset_frames)
