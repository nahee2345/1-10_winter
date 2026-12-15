"""Independent 8-connected component labeling in a shared launch domain."""
import numpy as np

def paired_labels(first,second,labeler):
    if first.ndim!=2 or first.shape!=second.shape or min(first.shape)<=0:
        raise ValueError('invalid component pair')
    h,w=first.shape
    packed=np.zeros((2*h+1,w),np.uint8)
    packed[:h]=first;packed[h+1:]=second
    n,labels,stats=labeler(packed)
    if labels.shape!=packed.shape or stats.shape!=(n,5):
        raise RuntimeError('invalid paired labels')
    if np.any(labels[h]):raise RuntimeError('separator contains foreground')
    ids=np.arange(1,n)
    top=ids[(stats[1:,1]+stats[1:,3]<=h)&(stats[1:,4]>0)]
    bottom=ids[(stats[1:,1]>=h+1)&(stats[1:,4]>0)]
    if len(top)+len(bottom)!=n-1:
        raise RuntimeError('component crossed separator or invalid stats')
    def unpack(selected,offset):
        # Filter-only component IDs are internal. Tracking retains its own
        # original OpenCV label IDs; no observable ID order is changed.
        lookup=np.zeros(n,np.int32)
        lookup[selected]=np.arange(1,len(selected)+1,dtype=np.int32)
        lab=lookup[labels[offset:offset+h]]
        local=np.zeros((len(selected)+1,5),np.int32)
        local[1:]=stats[selected];local[1:,1]-=offset
        return len(selected)+1,lab,local
    return unpack(top,0),unpack(bottom,h+1)
