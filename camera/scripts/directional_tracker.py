"""Frame-local directional stripe tracking in metric BEV.
Outputs are observations, never confirmed lane IDs or collision-free paths.
No extrapolated point is emitted. Unanchored components stay unconfirmed.
"""
import cv2
import numpy as np

def trace(mask,valid,resolution,seed_band=.18,expected_width=.03,walker=None):
    if mask.shape!=valid.shape or mask.ndim!=2 or resolution<=0:
        raise ValueError("invalid mask geometry")
    binary=((mask>0)&(valid==255)).astype(np.uint8)
    h,w=binary.shape
    n,labels,stats,_=cv2.connectedComponentsWithStats(binary,connectivity=8)
    # Find the nearest observable row independently in each column.
    seen=valid==255
    nearest=np.max(np.where(seen,np.arange(h)[:,None],-1),axis=0)
    band=(np.arange(h)[:,None]>=nearest[None,:]-seed_band/resolution)&seen
    anchored=np.unique(labels[band& (binary>0)])
    anchored=anchored[anchored>0]
    result=[];unanchored=[]
    sample_fractions={}
    anchored=set(map(int,anchored))
    for i in range(1,n):
        if i not in anchored:
            unanchored.append(int(i));continue
        x0,y0,bw,bh,_=stats[i]
        rows,cols=np.where(labels[y0:y0+bh,x0:x0+bw]==i)
        rows=rows+y0;cols=cols+x0
        xy=np.column_stack(((h-rows-.5)*resolution,(w/2-cols-.5)*resolution))
        # Start on the nearest observed cross-section, then rotate the search
        # window with the local tangent; no assumption y=f(x).
        start=xy[:,0].min()
        p=np.median(xy[xy[:,0]<=start+.012],axis=0)
        points=np.empty((251,2),dtype=float);points[0]=p;count=1
        direction=np.array([1.,0.]);visited=np.zeros(len(xy),bool)
        reason="END_OF_SUPPORT"
        # Pixel-grid spatial index: component coordinates retain row-major order.
        grid=np.full((bh,bw),-1,dtype=np.int32)
        grid[rows-y0,cols-x0]=np.arange(len(xy),dtype=np.int32)
        # Circumscribed radius covers every original rotated window.
        radius=float(np.hypot(.04*1.45,expected_width*.8+.04*.55))+1e-9
        radius=max(radius,.012+1e-9)
        if walker is not None:
            points=walker(xy,grid,labels,p,i,x0,y0,resolution,expected_width,radius)
            count=len(points)
        else:
            for _ in range(250):
                # A conservative square encloses the old circular query. Extra
                # points cannot satisfy the oriented window or visited-disk tests.
                row=h-.5-p[0]/resolution-y0
                col=w/2-.5-p[1]/resolution-x0
                rp=radius/resolution
                r0=max(0,int(np.floor(row-rp))-1);r1=min(bh,int(np.ceil(row+rp))+2)
                c0=max(0,int(np.floor(col-rp))-1);c1=min(bw,int(np.ceil(col+rp))+2)
                tile=grid[r0:r1,c0:c1]
                local=tile[tile>=0].astype(np.intp,copy=False)
                delta=xy[local]-p;along=delta@direction
                lateral=delta@np.array([-direction[1],direction[0]])
                chosen=None
                for step in (.04,.025,.015):
                    idx=local[(~visited[local])&(along>=step*.55)&(along<=step*1.45)&(abs(lateral)<=expected_width*.8+step*.55)]
                    if len(idx)<2:continue
                    # Exact median, using the two middle order statistics directly.
                    hi=len(idx)//2;lo=(len(idx)-1)//2
                    ordered=np.partition(xy[idx],(lo,hi),axis=0)
                    candidate=(ordered[lo]+ordered[hi])*.5 if lo!=hi else ordered[hi]
                    v=candidate-p;length=np.linalg.norm(v)
                    if length<.008:continue
                    unit=v/length
                    if unit@direction<.65:continue
                    # Avoid shortcuts across empty/invalid pixels and loops.
                    ns=max(3,int(length/resolution)+1)
                    if ns not in sample_fractions:sample_fractions[ns]=np.linspace(0,1,ns)[:,None]
                    samples=p[None,:]+sample_fractions[ns]*v
                    rr=np.rint(h-.5-samples[:,0]/resolution).astype(int)
                    cc=np.rint(w/2-.5-samples[:,1]/resolution).astype(int)
                    if np.any((rr<0)|(rr>=h)|(cc<0)|(cc>=w)):continue
                    if np.mean(labels[rr,cc]==i)<.9:continue
                    if count>5 and np.min(np.linalg.norm(points[:count-4]-candidate,axis=1))<.018:
                        continue
                    chosen=(candidate,unit,idx);break
                if chosen is None:break
                candidate,unit,idx=chosen
                visited[idx]=True
                # The queried window radius already contains the 12 mm exclusion disk.
                visited[local[np.linalg.norm(delta,axis=1)<.012]]=True
                p=candidate;points[count]=p;count+=1
                direction=.35*direction+.65*unit;direction/=np.linalg.norm(direction)
        if count<4:continue
        p=points[:count]
        length=float(np.linalg.norm(np.diff(p,axis=0),axis=1).sum())
        if length<.10:continue
        # Component may branch; this prototype follows only one supported arm.
        result.append({"component":int(i),"anchor_y_m":float(p[0,1]),
                       "length_m":length,"points_xy_m":p.tolist(),"state":"ANCHORED_CANDIDATE",
                       "termination":reason})
    result.sort(key=lambda q:abs(q["anchor_y_m"]))
    return {"paths":result,"unanchored_components":unanchored,
            "state":"CANDIDATES" if result else "NO_ANCHORED_PATH"}

def overlay(image,paths,resolution):
    out=image.copy();h,w=out.shape[:2]
    for j,path in enumerate(paths):
        p=np.asarray(path["points_xy_m"])
        pix=np.rint(np.column_stack((w/2-.5-p[:,1]/resolution,h-.5-p[:,0]/resolution))).astype(np.int32)
        cv2.polylines(out,[pix],False,(0,220,0) if j==0 else (255,180,0),2)
    return out
