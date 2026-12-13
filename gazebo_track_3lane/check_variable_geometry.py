"""Optional independent geometry checks; requires numpy and shapely."""
import generate_variable_meshes as g
import numpy as np
from shapely.geometry import LineString, Polygon
rows,segs,changes=g.geometry();a=np.array([r[:4] for r in rows]);n=np.c_[-np.sin(a[:,2]),np.cos(a[:,2])];p=a[:,:2]
sec=[g.section(r) for r in rows]
xy=lambda d:p+n*np.asarray(d)[:,None]
ring=lambda q:LineString(np.vstack((q,q[0])))
left=xy([.725]*len(rows));right=xy([s[0][0][0] for s in sec]); road=Polygon(right,[left]);assert road.is_valid
ys=[xy([sum(s[2][i])/2 for s in sec]) for i in range(2)];assert all(ring(y).is_simple for y in ys);assert ring(ys[0]).disjoint(ring(ys[1]))
paths=[xy([r[4][i][0] for r in rows]) for i in range(3)];assert all(ring(q).is_simple for q in paths)
for q in paths:
    assert road.covers(ring(q))
    assert all(ring(q).disjoint(ring(y)) for y in ys)
for q in paths:
    u=q-np.roll(q,1,axis=0);v=np.roll(q,-1,axis=0)-q
    den=np.linalg.norm(u,axis=1)*np.linalg.norm(v,axis=1)*np.linalg.norm(u+v,axis=1)
    k=2*np.abs(u[:,0]*v[:,1]-u[:,1]*v[:,0])/den
    print('guide sampled min radius',1/k.max());assert k.max()<2.0001
for s in sec:
    for i in range(2):assert s[1][i][1] <= s[1][i+1][0]+1e-12
print('PASS valid road, two disjoint simple yellow loops, three simple continuous guide routes, no yellow-guide intersections, curvature <= 2/m, white strip overlap avoided')
