"""Sparse current-scan evidence grid. Never a free-space certificate.

Grid cell 50mm; observed ray path samples are not full-cell clearance.
Missing returns and masked directions do not generate traversed evidence.
Coordinates are rear-axle frame, no persistent map or camera dependence.
"""
from math import sin,cos,isfinite,floor,hypot,ceil,pi,inf
from c1_core import MIN_RANGE,MAX_RANGE,Scan
from c1_tracking import SENSOR_X,DEFAULT_MASK,blocked
from c1_perception import valid_geometry

def grid(scan,*,mask=DEFAULT_MASK,sensor_yaw=0.,cell=.05,radius=6.):
    if not valid_geometry(scan) or not .025<=cell<=.20 or not .5<=radius<=6.:
        raise ValueError('invalid scan/grid configuration')
    traversed=set();hits=set()
    def index(x,y):return floor(x/cell),floor(y/cell)
    for i,r in enumerate(scan.ranges):
        a=scan.angle_min+i*scan.angle_increment+sensor_yaw
        if blocked(a,mask) or not isfinite(r) or not MIN_RANGE<=r<=MAX_RANGE:continue
        c,s=cos(a),sin(a)
        stop=min(radius,r)
        # stop one cell before the observed endpoint to avoid marking hit as traversed
        for j in range(1,ceil(max(0.,stop-cell)/(cell*.5))):
            d=j*cell*.5
            traversed.add(index(SENSOR_X+d*c,d*s))
        if r<=radius:hits.add(index(SENSOR_X+r*c,r*s))
    traversed-=hits
    return dict(cell_m=cell,radius_m=radius,
                occupied=sorted(hits),ray_traversed=sorted(traversed),
                default='UNKNOWN',free_space_verified=False)

def self_test():
    s=Scan([1.,inf],0.,pi/2,0.)
    g=grid(s,mask=())
    assert len(g['occupied'])==1 and len(g['ray_traversed'])>0
    assert not set(g['occupied'])&set(g['ray_traversed'])
    assert all(y==0 for x,y in g['ray_traversed'])
    g=grid(Scan([inf,inf],0.,pi/2,0.))
    assert not g['occupied'] and not g['ray_traversed']
    assert g['default']=='UNKNOWN'
    print('C1 evidence grid checks passed')
if __name__=='__main__':self_test()
