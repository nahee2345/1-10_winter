"""Geometry helpers for measured, fused IMU/odometry TF; no simulator truth."""
import numpy as np
from scipy.spatial.transform import Rotation

def rigid(quaternion,translation):
    q=np.asarray(quaternion,float);t=np.asarray(translation,float)
    if q.shape!=(4,) or t.shape!=(3,) or not np.isfinite(q).all() or not np.isfinite(t).all():
        raise ValueError("invalid transform")
    if abs(np.linalg.norm(q)-1)>.001:raise ValueError("invalid quaternion norm")
    return Rotation.from_quat(q).as_matrix(),t

def planar_pose(R,t):
    # The ground reference must be gravity-level, not the tilting body frame.
    if not np.allclose(R[:,2],[0.,0.,1.],atol=.001,rtol=0):
        raise ValueError("ground frame not level")
    return (float(t[0]),float(t[1]),float(np.arctan2(R[1,0],R[0,0])))

def fixture_optical(height,pitch_deg):
    a=np.deg2rad(pitch_deg)
    R=np.array([[0.,-1.,0.],[-np.sin(a),0.,-np.cos(a)],[np.cos(a),0.,-np.sin(a)]])
    return R,-R@np.array([0.,0.,height])
