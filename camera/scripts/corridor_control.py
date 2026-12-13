"""Experimental camera-only corridor planner: current white guide + yellow mask."""
import math
import numpy as np

CAMERA_X=.1285
MAX_K=math.tan(math.radians(28))/.257
BRAKE=1.5
ACCEL=1.5
MAX_SPEED=15/3.6


def forward_path(points):
    a=np.asarray(points,float)
    if a.ndim!=2 or a.shape[1]!=2 or len(a)<6 or not np.isfinite(a).all():return None
    if np.any(np.diff(a[:,0])<-.005):return None
    x,idx=np.unique(a[:,0]+CAMERA_X,return_index=True);y=a[idx,1]
    if x[0]>.48 or x[-1]<.95 or x[-1]-x[0]<.5:return None
    return x,y


def build_path(near,wide):
    n=forward_path(near);b=forward_path(wide)
    if n is None or b is None:return None
    x,y=n;u,z=b
    lo=max(x[0],u[0]);hi=min(x[-1],u[-1],lo+.65)
    if hi-lo<.25:return None
    q=np.linspace(lo,hi,9)
    if np.max(np.abs(np.interp(q,x,y)-np.interp(q,u,z)))>.055:return None
    # No unobserved extrapolation ahead; near prefix blended into matched wide.
    grid=np.arange(max(x[0],u[0]),u[-1]+1e-9,.05)
    if len(grid)<17:return None
    blend=np.clip((grid-(hi-.20))/.20,0,1)
    yy=(1-blend)*np.interp(grid,x,y)+blend*np.interp(grid,u,z)
    yy=np.convolve(np.pad(yy,(2,2),mode='edge'),[1,2,3,2,1],mode='valid')/9
    return grid,yy


def path_clearance(x,y,points):
    """Approximate front-side swept rectangular envelope; observed pixels only."""
    if len(points)<8:return None
    # Current origin and the first observed metre; check actual path heading.
    take=x<=1.0
    if take.sum()<5:return None
    u=x[take][::2];z=y[take][::2]
    heading=np.arctan(np.gradient(y,x)[take][::2])
    u=np.r_[0.,u];z=np.r_[0.,z];heading=np.r_[0.,heading]
    p=points[(points[:,0]<=1.45)&(np.abs(points[:,1])<=.85)]
    if len(p)<8:return None
    dx=p[None,:,0]-u[:,None];dy=p[None,:,1]-z[:,None]
    c=np.cos(heading)[:,None];s=np.sin(heading)[:,None]
    a=c*dx+s*dy;b=-s*dx+c*dy
    du=np.maximum(-.12-a,a-.38);dv=np.abs(b)-.12
    d=np.hypot(np.maximum(du,0),np.maximum(dv,0))+np.minimum(np.maximum(du,dv),0)
    return float(d.min())-.012


def plan_corridor(near,wide,points,previous_offset=0.):
    p=build_path(near,wide)
    if p is None:return None
    x,y=p
    # Deliberately leave sharp/back-turning routes to the proven low-speed guard.
    slope=np.gradient(y,x);curv=np.gradient(slope,x)/(1+slope*slope)**1.5
    if np.max(np.abs(slope[:12]))>.65 or np.max(np.abs(curv[2:-2]))>1.25:return None
    # Choose a path before computing steering/speed. Preserve the white guide
    # unless the observed vehicle envelope needs additional lateral clearance.
    offsets=[0.,-.03,.03,-.06,.06]
    best=None
    for offset in offsets:
        shifted=y+offset/np.sqrt(1+slope*slope)
        d=path_clearance(x,shifted,points)
        if d is None:return None
        if d>=.025:
            score=abs(offset)+.35*abs(offset-previous_offset)
            if best is None or score<best[0]:best=(score,shifted,offset,d)
            if offset==0 and abs(previous_offset)<.02:break
    if best is None:return None
    _,y,offset,d=best
    slope=np.gradient(y,x);k=np.gradient(slope,x)/(1+slope*slope)**1.5
    # Trim derivative end effects. Speed limited by visible distance and curvature.
    support=float(np.linalg.norm(np.diff(np.column_stack((x,y)),axis=0),axis=1).sum()+x[0])
    cap=min(MAX_SPEED,math.sqrt(1.+2*BRAKE*max(0.,support-.35)))
    for j in range(2,len(k)-2):
        curvature=abs(float(k[j]))
        if curvature<.22:continue
        lateral=math.sqrt(2.5/curvature)
        cap=min(cap,math.sqrt(lateral*lateral+2*BRAKE*max(0.,x[j]-.35)))
    if d<.035:cap=min(cap,2.0)
    return x,y,offset,d,cap,support


def steering(plan,speed):
    x,y,_,_,_,_=plan
    look=float(np.clip(.60+.12*speed,.65,1.0))
    q=float(np.interp(look,x,y))
    k=float(np.clip(2*q/(look*look+q*q),-MAX_K,MAX_K))
    return k
