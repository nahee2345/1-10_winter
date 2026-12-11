"""Frame-local stripe skeleton junction proposals, not confirmed road topology."""
import cv2
import numpy as np
from collections import deque

# Encode the eight ordered neighbours as an unsigned byte. The kernel's
# weights sum to 255, so every 0/1 neighbourhood is represented exactly.
_NEIGHBOR_KERNEL=np.array([[128,1,2],[64,0,4],[32,16,8]],np.float32)
def _build_lut(phase):
    lut=np.zeros(256,np.uint8)
    for code in range(256):
        p=[(code>>j)&1 for j in range(8)]
        n=sum(p);t=sum(p[j]==0 and p[(j+1)%8]==1 for j in range(8))
        extra=not (p[0]*p[2]*p[4] or p[2]*p[4]*p[6]) if phase==0 else not (p[0]*p[2]*p[6] or p[0]*p[4]*p[6])
        lut[code]=2<=n<=6 and t==1 and extra
    return lut
_DELETE_LUT=tuple(_build_lut(phase) for phase in (0,1))

def _thin_component(mask,max_iterations):
    a=np.pad((mask>0).astype(np.uint8),1)
    for _ in range(max_iterations):
        changed=False
        for lut in _DELETE_LUT:
            c=a[1:-1,1:-1]
            code=cv2.filter2D(a,cv2.CV_8U,_NEIGHBOR_KERNEL,borderType=cv2.BORDER_CONSTANT)[1:-1,1:-1]
            remove=cv2.bitwise_and(c,cv2.LUT(code,lut))
            if cv2.countNonZero(remove):
                c[remove!=0]=0;changed=True
        if not changed:break
    else:raise RuntimeError("thinning did not converge")
    return a[1:-1,1:-1]

def thin(mask):
    # Deletion-only thinning cannot make initially disconnected 8-connected
    # components interact. Process their exact bounding boxes independently.
    binary=np.ascontiguousarray(mask>0,dtype=np.uint8)
    count,labels,stats,_=cv2.connectedComponentsWithStats(binary,connectivity=8)
    out=np.zeros_like(binary)
    for i in range(1,count):
        x,y,w,h,_=stats[i]
        region=labels[y:y+h,x:x+w]==i
        sk=_thin_component(region,max(mask.shape))
        out[y:y+h,x:x+w]|=sk
    return out

def neighbours(p,pixels):
    r,c=p
    for dr in (-1,0,1):
        for dc in (-1,0,1):
            if dr==dc==0:continue
            q=(r+dr,c+dc)
            if q not in pixels:continue
            # Suppress redundant diagonals when an orthogonal connection exists.
            if dr and dc and ((r+dr,c) in pixels or (r,c+dc) in pixels):continue
            yield q

def inspect(mask,valid,resolution,thinner=thin):
    if mask.shape!=valid.shape or mask.ndim!=2 or resolution<=0:raise ValueError("invalid geometry")
    sk=thinner((mask>0)&(valid==255))
    return inspect_skeleton(sk,valid,resolution)

def inspect_skeleton(sk,valid,resolution):
    if sk.shape!=valid.shape or sk.ndim!=2 or resolution<=0:raise ValueError('invalid skeleton geometry')
    h,w=sk.shape
    coords=np.argwhere(sk)
    rr,cc=coords.T+1
    padded=np.pad(sk,1)
    N=padded[rr-1,cc];E=padded[rr,cc+1];S=padded[rr+1,cc];W=padded[rr,cc-1]
    degree=N+E+S+W
    degree+=padded[rr-1,cc+1]*(1-(N|E))
    degree+=padded[rr+1,cc+1]*(1-(S|E))
    degree+=padded[rr+1,cc-1]*(1-(S|W))
    degree+=padded[rr-1,cc-1]*(1-(N|W))
    if np.any(degree>=3):
        # Preserve the original ordered traversal for actual junctions.
        pixels=set(map(tuple,coords.tolist()))
        adj={p:list(neighbours(p,pixels)) for p in pixels}
        junctions={p for p,a in adj.items() if len(a)>=3}
        endpoints={p for p,a in adj.items() if len(a)==1}
    else:
        # No junction can exist; exact endpoint degrees suffice.
        adj={};junctions=set()
        endpoints=set(map(tuple,coords[degree==1].tolist()))
    def xy(p):return [(h-p[0]-.5)*resolution,(w/2-p[1]-.5)*resolution]
    def near_invalid(p):
        r,c=p;d=max(1,int(np.ceil(.035/resolution)))
        if r<d or c<d or r+d>=h or c+d>=w:return True
        return bool(np.any(valid[r-d:r+d+1,c-d:c+d+1]!=255))
    events=[];remaining=set(junctions)
    while remaining:
        root=min(remaining);remaining.remove(root);cluster={root};todo=[root]
        while todo:
            for q in adj[todo.pop()]:
                if q in remaining:remaining.remove(q);cluster.add(q);todo.append(q)
        center=np.mean(np.asarray([xy(p) for p in cluster]),axis=0)
        exits=sorted({q for p in cluster for q in adj[p] if q not in cluster})
        arms=[];used=set()
        for start in exits:
            if start in used:continue
            path=[start];previous=set(cluster);length=0.
            while length<.18:
                nxt=[q for q in adj[path[-1]] if q not in previous and q not in cluster]
                if len(nxt)!=1 or nxt[0] in path:break
                q=nxt[0];length+=np.linalg.norm(np.subtract(q,path[-1]))*resolution
                previous={path[-1]};path.append(q)
            used.update(path)
            if length<.07:continue
            arms.append({"points_xy_m":[xy(q) for q in path],"supported_length_m":float(length),
                         "direction_xy":(np.asarray(xy(path[-1]))-center).tolist()})
        if len(arms)>=3:
            # World-forward is not local lane direction in a hairpin. Do not label
            # merge vs split until a directed lane graph provides orientation.
            events.append({"type":"JUNCTION_CANDIDATE","position_xy_m":center.tolist(),
                           "arms":arms,"direction":"UNKNOWN","confidence":"UNCONFIRMED"})
    ends=[{"position_xy_m":xy(p),"type":"OBSERVATION_LIMIT" if near_invalid(p) else "UNRESOLVED_STRIPE_END",
           "physical_lane_end":False} for p in sorted(endpoints)]
    return {"state":"TRANSITION_SUSPECTED" if events else "UNKNOWN",
            "junctions":events,"endpoints":ends,"confirmed_lane_count":None,
            "free_space":"UNKNOWN"}

def inspect_both(center,yellow,valid,resolution,thinner=thin):
    if getattr(thinner,'paired',False):
        if center.shape!=valid.shape or yellow.shape!=valid.shape or valid.ndim!=2 or resolution<=0:
            raise ValueError('invalid geometry')
        good=valid==255
        sk1,sk2=thinner.pair((center>0)&good,(yellow>0)&good)
        a=inspect_skeleton(sk1,valid,resolution);b=inspect_skeleton(sk2,valid,resolution)
    else:
        a=inspect(center,valid,resolution,thinner);b=inspect(yellow,valid,resolution,thinner)
    return {"center":a,"boundary":b,"state":"TRANSITION_SUSPECTED" if a["junctions"] or b["junctions"] else "UNKNOWN"}
