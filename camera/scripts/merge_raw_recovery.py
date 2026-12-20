"""Current-frame raw white Y-junction recovery; no pose or map input.
Raw candidates already pass local contrast, neutral color and valid ROI.
The regular component detector remains unchanged.
"""
import math
import numpy as np
from stage60_camera_control import command,MAX_SPEED as BASE_SPEED
from moving_camera_control import CAMERA_X
from stage67_camera_control import BRAKE

def trace_raw(observation,anchor,require_merge=False,*,narrow_tail=False,max_forward=.95):
    if observation is None or anchor is None or not math.isfinite(anchor) or abs(anchor)>.15:return None
    mask,valid,res=observation
    if mask.ndim!=2 or mask.shape!=valid.shape or not math.isfinite(res) or res<=0:return None
    h,w=mask.shape;step=max(1,round(.015/res))
    points=[];last=float(anchor);pairs=0;joined=0;previous_pair=None;merged=False;narrow_streak=0;merge_x=None
    for row in range(h-1-round(.285/res),-1,-step):
        x=(h-row-.5)*res
        if x>max_forward:break
        center=w/2-last/res-.5
        l=max(0,int(math.floor(center-.13/res)));r=min(w,int(math.ceil(center+.13/res))+1)
        if r<=l:break
        cols=np.flatnonzero((mask[row,l:r]>0)&(valid[row,l:r]==255))+l
        pool=[]
        for run in np.split(cols,np.flatnonzero(np.diff(cols)>1)+1):
            if not len(run):continue
            if run[0]<=l or run[-1]>=r-1:
                if narrow_tail and np.min(np.abs((w/2-run-.5)*res-last))<=.075:return None
                continue
            width=len(run)*res;y=(w/2-float(run.mean())-.5)*res
            # For an already-joined restart, reject broad ambiguous paint
            # near the candidate rather than treating it as a missing stripe.
            if narrow_tail and abs(y-last)<=.075 and width>.105:return None
            if .010<=width<=.105 and abs(y-last)<=.075:
                pool.append((y,width))
        if not pool:
            if points or x>.40:break
            continue
        if len(pool)>2:break
        # The longer preview is exclusively a single, narrow continuation.
        if x>.95 and (len(pool)!=1 or pool[0][1]>.055):break
        pool.sort(key=lambda z:abs(z[0]-last))
        if len(pool)==2:
            if merged or abs(pool[0][0]-pool[1][0])>.10 or any(z[1]>.055 for z in pool):break
            current=sorted(z[0] for z in pool)
            if previous_pair is not None and current[1]-current[0]>previous_pair[1]-previous_pair[0]+.012:break
            previous_pair=current;pairs+=1
        elif previous_pair is not None and not merged:
            y,width=pool[0]
            # The merged run must cover both preceding branch centres.
            if any(abs(y-z)>width/2+.012 for z in previous_pair):break
            merged=True;merge_x=x+CAMERA_X
        y,width=pool[0]
        if points and abs(y-last)>.035:break
        if not points and abs(y-anchor)>.055:break
        if narrow_tail:
            # Require a sustained real single narrow stripe after the join.
            # No midpoint through empty pixels or extension across lost rows.
            narrow_streak=narrow_streak+1 if len(pool)==1 and width<=.055 else 0
        points.append((x,y));last=y
        if merged:joined+=1
    if len(points)<25:return None
    a=np.asarray(points,float)
    if a[-1,0]-a[0,0]<.38 or np.linalg.norm(a[-1]+[CAMERA_X,0.])<.78:return None
    if require_merge and not (pairs>=3 and merged and joined>=8):return None
    if narrow_tail and (narrow_streak<14 or abs(a[0,1]-anchor)>.045):return None
    # If multiple stripes were encountered, they must actually join.
    if pairs and not (merged and joined>=8):return None
    p=dict(points_xy_m=a.tolist(),length_m=float(np.linalg.norm(np.diff(a,axis=0),axis=1).sum()),merge_x_m=merge_x)
    return (p,a) if command([p],BASE_SPEED)[2]=='TRACKING' else None

def raw_merge_candidate(near_raw,wide_raw,anchor,previous_k,*,allow_joined=False):
    n=trace_raw(near_raw,anchor,require_merge=True)
    joined_restart=False
    if n is None and allow_joined:
        # A vehicle may stop with both branches already merged inside the
        # near blind region, or with too few resolvable pair rows. Require a
        # long NARROW observed continuation in BOTH scales instead of guessing
        # a branch. Only the calling stationary/slow recovery may use this.
        n=trace_raw(near_raw,anchor,narrow_tail=True)
        joined_restart=n is not None
    if n is None:return None,'RAW_NEAR_NO_Y'
    b=trace_raw(wide_raw,anchor,narrow_tail=joined_restart)
    if b is None:return None,'RAW_WIDE_NO_SUPPORT'
    p,a=n;_,q=b
    lo=max(a[0,0],q[0,0]);hi=min(a[-1,0],q[-1,0])
    if hi-lo<.35:return None,'RAW_OVERLAP_SHORT'
    x=np.linspace(lo,hi,17)
    if np.max(np.abs(np.interp(x,a[:,0],a[:,1])-np.interp(x,q[:,0],q[:,1])))>.035:return None,'RAW_SCALE_CONFLICT'
    v,w,state=command([p],BASE_SPEED)
    if state!='TRACKING' or abs(w/v-previous_k)>(.45 if joined_restart else .65):return None,'RAW_CURVATURE_CONFLICT'
    support=min(float(np.linalg.norm(a[-1]+[CAMERA_X,0.])),float(np.linalg.norm(q[-1]+[CAMERA_X,0.])))
    cap=min(.45 if joined_restart else .85,math.sqrt(2*BRAKE*max(0.,support-.63)))
    return (p,a,cap),'RAW_JOINED_PREFIX_CONFIRMED' if joined_restart else 'RAW_Y_CONFIRMED'


def raw_merge_preview(near_seed,wide_raw,anchor):
    """Optional long current wide-mask preview; never extend a short trace.
    Called only after the original raw Y/joined recovery has succeeded.
    """
    result=trace_raw(wide_raw,anchor,narrow_tail=True,max_forward=2.0)
    if result is None:return None
    p,b=result
    if b[-1,0]<1.40:return None
    lo=max(float(near_seed[0,0]),float(b[0,0]))
    hi=min(float(near_seed[-1,0]),float(b[-1,0]))
    if hi-lo<.35:return None
    x=np.linspace(lo,hi,20)
    if np.max(np.abs(np.interp(x,near_seed[:,0],near_seed[:,1])-np.interp(x,b[:,0],b[:,1])))>.035:return None
    return p
