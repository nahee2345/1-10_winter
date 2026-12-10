"""Observed stripe geometry, not a drivable trajectory.
Parametric cubic spline with bounded support, camera-ground origin.
"""
import numpy as np
import cv2
from scipy.interpolate import CubicSpline

WHEELBASE=.257
LIMIT_RAD=np.deg2rad(28.)

def analyse(points,mask,valid,resolution):
    p=np.asarray(points,dtype=float)
    if p.ndim!=2 or p.shape[1]!=2 or len(p)<4 or not np.isfinite(p).all():
        return None
    if mask.shape!=valid.shape or resolution<=0: raise ValueError("invalid geometry")
    h,w=mask.shape
    keep=np.r_[True,np.linalg.norm(np.diff(p,axis=0),axis=1)>.002]
    p=p[keep]
    if len(p)<4:return None
    s=np.r_[0.,np.cumsum(np.linalg.norm(np.diff(p,axis=0),axis=1))]
    if s[-1]<.12:return None
    # Reduce knot density to mitigate pixel-quantisation curvature spikes.
    knots=np.unique(np.r_[0,np.searchsorted(s,np.arange(.06,s[-1],.06)),len(s)-1])
    if len(knots)<4:return None
    fit=CubicSpline(s[knots],p[knots],axis=0)
    u=np.linspace(0,s[-1],max(5,int(np.ceil(s[-1]/.005))+1))
    q=fit(u);d=fit(u,1);dd=fit(u,2)
    rr=np.rint(h-.5-q[:,0]/resolution).astype(int)
    cc=np.rint(w/2-.5-q[:,1]/resolution).astype(int)
    if np.any((rr<0)|(rr>=h)|(cc<0)|(cc>=w)):return None
    if np.any(valid[rr,cc]!=255) or np.any(mask[rr,cc]==0):return None
    speed=np.linalg.norm(d,axis=1)
    if np.min(speed)<.1:return None
    arc=np.r_[0.,np.cumsum(np.linalg.norm(np.diff(q,axis=0),axis=1))]
    if np.any(np.diff(arc)<1e-6):return None
    k=(d[:,0]*dd[:,1]-d[:,1]*dd[:,0])/speed**3
    heading=np.unwrap(np.arctan2(d[:,1],d[:,0]))
    # Exclude 60 mm at each end from summary due to spline endpoint effects.
    interior=(arc>=.06)&(arc<=arc[-1]-.06)
    if not interior.any():return None
    dk=np.gradient(k,arc)
    if not np.isfinite(np.r_[k,dk,heading]).all():return None
    peak=float(np.max(np.abs(k[interior])))
    equiv=np.arctan(WHEELBASE*k)
    return {"state":"OBSERVED_SPLINE_CANDIDATE","coordinate_origin":"camera_ground_projection",
            "points_xy_m":q.tolist(),"s_m":arc.tolist(),"heading_rad":heading.tolist(),
            "curvature_inv_m":k.tolist(),"curvature_rate_inv_m2":dk.tolist(),
            "ideal_equivalent_steering_rad":equiv.tolist(),
            "peak_abs_curvature_inv_m":peak,"min_radius_m":1/peak if peak>1e-6 else None,
            "steering_limit_rad":float(LIMIT_RAD),
            "interior_ideal_limit_exceeded":bool(np.any(np.abs(equiv[interior])>LIMIT_RAD)),
            "summary_endpoint_exclusion_m":.06,
            "vehicle_feasibility":"UNKNOWN","confidence":"UNVALIDATED"}

def analyse_paths(paths,mask,valid,resolution):
    out=[]
    for path in paths:
        result=analyse(path["points_xy_m"],mask,valid,resolution)
        out.append({"component":path["component"],"anchor_y_m":path["anchor_y_m"],
                    "geometry":result,"state":"GEOMETRY_CANDIDATE" if result else "FIT_REJECTED"})
    return out
