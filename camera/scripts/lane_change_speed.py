"""Opt-in Gazebo maneuver pacing, independent of baseline limits.

Only current camera geometry and observed-return clearance can authorize a
higher *experimental* command. This is not a real-car/rear-safety certificate.
"""
import math
import numpy as np

FAST_LIMIT=7./3.6
FAST_ACCEL=1.0
MAX_CURVATURE=.35
MAX_SENSOR_AGE=.10

def stopping_horizon(speed,age,delta):
    # Same provisional 1.5 m/s² braking model, plus current scan age.
    return speed*(.35+max(0.,age,delta))+speed*speed/3.+.15

def long_guide_support(wide,fit,end,camera_x):
    if fit is None or end>2.75:return False
    found=[]
    for p in wide:
        try:a=np.asarray(p['points_xy_m'],float)+[camera_x,0.]
        except (KeyError,TypeError,ValueError):continue
        if a.ndim!=2 or a.shape[1]!=2 or len(a)<8 or not np.isfinite(a).all():continue
        a=a[np.argsort(a[:,0])]
        a=a[(a[:,0]>=.25)&(a[:,0]<=end+.20)]
        if len(a)<8 or a[0,0]>.50 or a[-1,0]<end or np.max(np.diff(a[:,0]))>.20:continue
        if np.max(np.abs(a[:,1]-fit[0]-fit[1]*a[:,0]))>.045:continue
        found.append(a)
    # Ambiguity is not support; duplicate matching current guides also reject.
    return len(found)==1

def long_boundary_support(points,k,end):
    """Both observed yellow sides at every 20 cm section along the arc."""
    a=np.asarray(points,float)
    if a.ndim!=2 or a.shape[1]!=2 or len(a)<16 or not np.isfinite(a).all():return False
    for s in np.linspace(.35,end,max(2,math.ceil((end-.35)/.20)+1)):
        t=k*s
        x=s if abs(k)<1e-8 else math.sin(t)/k
        y=0. if abs(k)<1e-8 else (1-math.cos(t))/k
        dx=a[:,0]-x;dy=a[:,1]-y
        u=math.cos(t)*dx+math.sin(t)*dy
        v=-math.sin(t)*dx+math.cos(t)*dy
        for side in (-1,1):
            if np.count_nonzero((np.abs(u)<=.16)&(side*v>=.15)&(side*v<=1.10))<4:return False
    return True

def fast_geometry(wide,fit,points,k,speed,age,delta,camera_x,front_extent):
    """Return the uncapped braking horizon only with current long support."""
    if not all(map(math.isfinite,(k,speed,age,delta))) or speed<=0:return None
    if abs(k)>MAX_CURVATURE or not 0<=age<=MAX_SENSOR_AGE or not -.05<=delta<=MAX_SENSOR_AGE:return None
    horizon=stopping_horizon(speed,age,delta)
    end=horizon+front_extent
    if end>2.75 or end<.35:return None
    if not long_guide_support(wide,fit,end,camera_x):return None
    if not long_boundary_support(points,k,end):return None
    return horizon

def fast_request(base,previous,dt,camera_speed):
    # Never override a camera speed restriction or produce an extra boost on a
    # discontinuous frame. The caller still validates all geometric gates.
    if not all(map(math.isfinite,(base,previous,dt,camera_speed))) or not 0<dt<=.10:return base
    if base<=0 or previous<0 or camera_speed<=0:return base
    return max(base,min(FAST_LIMIT,previous+FAST_ACCEL*dt,camera_speed))
