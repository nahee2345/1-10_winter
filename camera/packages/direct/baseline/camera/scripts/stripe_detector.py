"""Metric BEV stripe proposals; never asserts lane identity or free space."""
import cv2
import numpy as np

def odd(n):
    return max(3,int(round(n))|1)

def component_labels(mask):
    n,labels,stats,_=cv2.connectedComponentsWithStats(mask,8)
    return n,labels,stats

def thickness_pixels(footprint,threshold=None):
    d=cv2.distanceTransform(cv2.copyMakeBorder(footprint,1,1,1,1,cv2.BORDER_CONSTANT,value=0),cv2.DIST_L2,5)
    return np.percentile(d[d>0],90)

def component_footprints(mask,resolution,width,labeler=component_labels):
    # Conservative geometric proposals. Curves and junctions may be fragmented;
    # rejected pixels remain available in the unfiltered candidate image.
    n,labels,stats=labeler(mask)
    pending=[]
    for i in range(1,n):
        x,y,w,h,area=stats[i]
        if area*resolution**2 < width*.035: continue
        region=(labels[y:y+h,x:x+w]==i).astype(np.uint8)
        # A stripe whose footprint is nearly entirely at a lateral crop edge
        # is incomplete/ambiguous, not an anchored lane. Preserve raw mask.
        edge_px=max(2,int(np.ceil(.02/resolution)))
        # Interior components have zero lateral-edge overlap by construction.
        if x<edge_px or x+w>mask.shape[1]-edge_px:
            xx=np.nonzero(region)[1]+x
            if np.mean((xx<edge_px)|(xx>=mask.shape[1]-edge_px))>=.90:continue
        pts=cv2.findNonZero(region)
        if pts is None: continue
        (_, _),(a,b),_=cv2.minAreaRect(pts)
        if max(a,b)*resolution<.065: continue
        # Distance-transform thickness rejects large solid objects, not all reflections.
        # Local contrast may turn a solid object into a hollow rim. For compact
        # components measure the filled exterior footprint, not just rim width.
        # Filling is diagnostic only: emitted pixels remain original observations.
        footprint=region
        if min(a,b)>0 and max(a,b)/min(a,b)<2.5:
            contours,_=cv2.findContours(region,cv2.RETR_EXTERNAL,cv2.CHAIN_APPROX_SIMPLE)
            footprint=region.copy()
            cv2.drawContours(footprint,contours,-1,1,cv2.FILLED)
        pending.append((x,y,w,h,region,footprint))
    return pending

def render_components(mask,pending,values,resolution,width):
    if len(values)!=len(pending):raise RuntimeError('missing thickness result')
    out=np.zeros_like(mask)
    for (x,y,w,h,region,_),value in zip(pending,values):
        if not np.isfinite(value):raise RuntimeError('invalid thickness')
        if 2*value*resolution<=width*2.1:out[y:y+h,x:x+w][region.astype(bool)]=255
    return out

def components(mask,resolution,width,labeler=component_labels,thickness_fn=thickness_pixels,thickness_batch=None):
    pending=component_footprints(mask,resolution,width,labeler)
    footprints=[p[-1] for p in pending]
    threshold=width*2.1/(2*resolution)
    if thickness_batch is None:values=[thickness_fn(a,threshold) for a in footprints]
    else:values=thickness_batch(footprints,threshold) if footprints else []
    return render_components(mask,pending,values,resolution,width)

def detect(image,valid,resolution,polarity="bright"):
    if image.ndim!=3 or image.shape[2]!=3 or valid.shape!=image.shape[:2] or resolution<=0:
        raise ValueError("invalid BEV input")
    if polarity not in ("bright","dark"): raise ValueError("explicit floor polarity required")
    good=(valid==255)
    gray8=cv2.cvtColor(image,cv2.COLOR_BGR2GRAY)
    gray=gray8.astype(np.float32)
    hsv=cv2.cvtColor(image,cv2.COLOR_BGR2HSV)
    lab=cv2.cvtColor(image,cv2.COLOR_BGR2LAB)
    chroma_a=lab[:,:,1].astype(np.float32)
    chroma=lab[:,:,2].astype(np.float32)
    # Normalized local background: invalid pixels never bias statistics.
    k=odd(.15/resolution)
    weight=cv2.boxFilter(good.astype(np.float32),-1,(k,k),normalize=True)
    bg=cv2.boxFilter(gray*good,-1,(k,k),normalize=True)/np.maximum(weight,1e-6)
    signed=gray-bg if polarity=="bright" else bg-gray
    threshold=np.maximum(8.,.10*bg)
    support=good&(weight>=.65)
    neutral=(hsv[:,:,1]<=85)|((chroma_a-128)**2+(chroma-128)**2<18**2)
    yellow=(hsv[:,:,0]>=15)&(hsv[:,:,0]<=42)&(hsv[:,:,1]>=65)&(lab[:,:,2]>=142)&(gray>=12)
    center=support&neutral&(~yellow)&(signed>=threshold)
    # Yellow edge uses chroma contrast, not brightness polarity.
    local_b=cv2.boxFilter(chroma*good,-1,(k,k),normalize=True)/np.maximum(weight,1e-6)
    edge=support&yellow&((chroma-local_b)>=7)
    raw_center=center.astype(np.uint8)*255;raw_edge=edge.astype(np.uint8)*255
    return finish(raw_center,raw_edge,gray8,good,resolution)

def finish(raw_center,raw_edge,gray8,good,resolution,component_filter=components):
    center=component_filter(raw_center,resolution,.03);edge=component_filter(raw_edge,resolution,.05)
    # Exact 8-bit luminance histogram; no sort or partition of all valid pixels.
    count=int(np.count_nonzero(good))
    hist=cv2.calcHist([gray8],[0],good.astype(np.uint8),[256],[0,256]).ravel().astype(np.int64)
    if int(hist.sum())!=count:
        raise RuntimeError("luminance histogram count mismatch")
    if count:
        cdf=np.cumsum(hist)
        median=float((np.searchsorted(cdf,(count-1)//2+1)+np.searchsorted(cdf,count//2+1))/2)
    else:median=None
    quality={"valid_fraction":float(good.mean()),"median_luma":median,
             "dark_fraction":float(hist[:9].sum()/count) if count else None,
             "saturated_fraction":float(hist[250:].sum()/count) if count else None,
             "state":"CANDIDATES" if center.any() or edge.any() else "NO_CANDIDATES"}
    return {"center_raw":raw_center,"yellow_raw":raw_edge,"center":center,"yellow":edge,"quality":quality}
