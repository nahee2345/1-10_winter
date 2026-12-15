"""Re-seed a central stripe on current BEV rows after component merge."""
import numpy as np


def central_seed(mask, valid, res, anchor):
    if mask.ndim!=2 or mask.shape!=valid.shape or anchor is None or not np.isfinite(anchor) or abs(anchor)>.20:
        return None
    h,w=mask.shape;step=max(1,round(.015/res));points=[];last=float(anchor)
    for row in range(h-1-max(0,round(.285/res)), -1, -step):
        x=(h-row-.5)*res
        if x>1.15:break
        cols=np.flatnonzero((mask[row]>0)&(valid[row]==255))
        runs=np.split(cols,np.flatnonzero(np.diff(cols)>1)+1)
        pool=[]
        for run in runs:
            if not len(run) or not .010<=len(run)*res<=.085:continue
            y=(w/2-float(np.mean(run))-.5)*res
            dist=abs(y-last)
            if dist<=(.09 if not points else .032):pool.append((dist,y))
        pool.sort()
        if not pool or (len(pool)>1 and pool[1][0]-pool[0][0]<.020):
            if points:break
            if x>.38:break
            continue
        last=pool[0][1];points.append((x,last))
    if len(points)<8:return None
    a=np.asarray(points);length=float(np.linalg.norm(np.diff(a,axis=0),axis=1).sum())
    if length<.25 or np.linalg.norm(a[-1]+[.1285,0.])<.58:return None
    return dict(component=-1,anchor_y_m=float(a[0,1]),length_m=length,points_xy_m=a.tolist(),state='MERGE_RESEEDED',termination='END_OF_SUPPORT')
