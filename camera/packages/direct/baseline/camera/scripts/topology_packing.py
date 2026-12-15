"""Pack only observed foreground bounding rectangles; preserve original coordinates."""
import cv2
import numpy as np

def cropped_pair(first,second,run):
    if first.ndim!=2 or first.shape!=second.shape or min(first.shape)<=0:
        raise ValueError('invalid paired thinning masks')
    masks=[np.ascontiguousarray(a>0,dtype=np.uint8) for a in (first,second)]
    out=[np.zeros_like(a) for a in masks]
    active=[]
    for i,a in enumerate(masks):
        x,y,w,h=cv2.boundingRect(a)
        if w and h:active.append((i,x,y,w,h,a[y:y+h,x:x+w]))
    if not active:return tuple(out)
    limit=max(first.shape)
    if len(active)==1:
        i,x,y,w,h,a=active[0]
        out[i][y:y+h,x:x+w]=run(a,limit)
        return tuple(out)
    _,_,_,w1,h1,a=active[0]
    _,_,_,w2,h2,b=active[1]
    # Choose the smaller padded packing. A zero column or row prevents
    # interaction between the two independent 8-connected masks.
    horizontal=(w1+w2+1)*max(h1,h2)<=max(w1,w2)*(h1+h2+1)
    if horizontal:
        joined=np.zeros((max(h1,h2),w1+w2+1),np.uint8)
        offsets=((0,0),(0,w1+1))
    else:
        joined=np.zeros((h1+h2+1,max(w1,w2)),np.uint8)
        offsets=((0,0),(h1+1,0))
    for (_,_,_,w,h,a),(row,col) in zip(active,offsets):
        joined[row:row+h,col:col+w]=a
    sk=run(joined,limit)
    if horizontal:
        if np.any(sk[:,w1]):raise RuntimeError('thinning separator changed')
    elif np.any(sk[h1]):raise RuntimeError('thinning separator changed')
    for (i,x,y,w,h,_),(row,col) in zip(active,offsets):
        out[i][y:y+h,x:x+w]=sk[row:row+h,col:col+w]
    return tuple(out)
