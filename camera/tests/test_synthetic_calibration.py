import sys
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/"scripts"))
import cv2,numpy as np,json
from calibrate import SIZE,PATTERN,SQUARE,detect,fit
w,h=SIZE;f=w/(2*np.tan(np.deg2rad(104.6)/2));K=np.array([[f,0,(w-1)/2],[0,f,(h-1)/2],[0,0,1.]])
x,y=np.meshgrid(np.arange(w,dtype=np.float32),np.arange(h,dtype=np.float32));pix=np.stack((x,y),-1).reshape(-1,1,2)
D=np.array([-.12,.025,.001,-.001,0.]);m=cv2.undistortPointsIter(pix,K,D,None,K,(3,50,1e-9)).reshape(h,w,2)
rng=np.random.default_rng(129);train=[];test=[]
for i in range(120):
    z=rng.uniform(.38,.75);cx=rng.uniform(-.75,.75)*z;cy=rng.uniform(-.43,.43)*z
    r=rng.uniform(-.45,.45,3);R,_=cv2.Rodrigues(r);t=np.array([cx,cy,z])-R@np.array([.12,.075,0.]);im=np.full((h,w),160,np.uint8)
    outer=np.array([[-.06,-.06,0],[.30,-.06,0],[.30,.21,0],[-.06,.21,0]],float)
    uv,_=cv2.projectPoints(outer,r,t,K,None);uv=uv.reshape(-1,2)
    if (uv.min(0)<30).any() or (uv.max(0)>np.array([w-30,h-30])).any():continue
    cv2.fillConvexPoly(im,np.rint(uv).astype(np.int32),245,lineType=cv2.LINE_AA)
    for yy in range(-1,6):
        for xx in range(-1,9):
            if (xx+yy)%2:continue
            q=np.array([[xx,yy,0],[xx+1,yy,0],[xx+1,yy+1,0],[xx,yy+1,0]],float)*SQUARE
            p,_=cv2.projectPoints(q,r,t,K,None);cv2.fillConvexPoly(im,np.rint(p.reshape(-1,2)).astype(np.int32),10,lineType=cv2.LINE_AA)
    raw=cv2.remap(im,m,None,cv2.INTER_LINEAR);c=detect(raw)
    if c is None:continue
    (test if len(test)<8 and i%4==0 else train).append(c)
    if len(train)>=24 and len(test)>=8:break
report=fit(train,test);print(json.dumps(report,indent=2));print('true K',K,'true D',D)
assert report['holdout_rms_px']<1.0
