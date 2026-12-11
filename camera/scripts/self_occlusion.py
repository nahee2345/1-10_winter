"""Provisional self-occlusion exclusion for the pinned stationary TT-02 fixture.

No pixels in the excluded region are observations or free space. This is not
a measured payload silhouette, and is not authorized for moving/real cameras.
"""
import numpy as np

HARDWARE_SHA='dd78a690162a3a9d5c4615c1078171af5c755e3e'
# Conservative chassis-only bounding envelope, rear axle origin, nominal ground.
# Front axle .257 + tire radius .0335 < .30; half track .081 + half tire .0135 < .10.
# Existing chassis/knuckle/damper visual top below .10m above nominal ground.
# Bounds are provisional design assumptions, not measured hardware.
def fixture_exclusion(meta):
    if (meta.get('hardware_sha')!=HARDWARE_SHA or meta.get('mode')!='STATIC_VISUAL_ONLY'
        or meta.get('dynamic_physics_verified') is not False
        or not np.allclose(meta.get('base_xyz_m',[]),[.1285,0,.2665],atol=1e-8,rtol=0)
        or not np.isclose(meta.get('height_m',0),.30,atol=1e-8,rtol=0)
        or not np.isclose(meta.get('pitch_deg',0),39.,atol=1e-8,rtol=0)):
        raise ValueError('self exclusion profile is only for the pinned 300mm/39deg stationary oval')
    # Project the bounding envelope along rays from optical center to ground.
    # .30/(.30-.10) = 1.5; round up and include raster/interpolation margin.
    return (.27,.16)

def exclude_self(x,y,extent):
    if extent is None:return np.zeros(np.broadcast_shapes(x.shape,y.shape),bool)
    forward,half_width=map(float,extent)
    if not np.isfinite([forward,half_width]).all() or min(forward,half_width)<=0:
        raise ValueError('invalid self exclusion extent')
    return (x>=0)&(x<=forward)&(np.abs(y)<=half_width)
