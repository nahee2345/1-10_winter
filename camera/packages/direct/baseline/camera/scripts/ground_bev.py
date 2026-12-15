"""Metric inverse perspective mapping; x forward, y left; camera ground projection origin."""
import cv2
import numpy as np
from self_occlusion import exclude_self

class GroundBEV:
    def __init__(self,K,size,height,pitch_deg,forward,lateral,resolution,optical_from_ground=None,self_exclusion=None):
        self.K=np.asarray(K,float);self.size=tuple(size)
        if not np.isfinite(self.K).all() or min(height,forward,lateral,resolution)<=0: raise ValueError("invalid geometry")
        self.resolution=resolution
        self.rows=int(round(forward/resolution));self.cols=int(round(2*lateral/resolution))
        rr,cc=np.indices((self.rows,self.cols),dtype=np.float64)
        x=(self.rows-rr-.5)*resolution
        y=(self.cols/2-cc-.5)*resolution
        a=np.deg2rad(pitch_deg)
        # Optical coordinates right, down, forward for camera tilted toward ground.
        z=x*np.cos(a)+height*np.sin(a)
        down=height*np.cos(a)-x*np.sin(a)
        right=-y
        if optical_from_ground is not None:
            R,t=optical_from_ground
            R=np.asarray(R,float);t=np.asarray(t,float)
            if R.shape!=(3,3) or t.shape!=(3,) or not np.isfinite(R).all() or not np.isfinite(t).all() or not np.allclose(R@R.T,np.eye(3),atol=1e-6,rtol=0) or abs(np.linalg.det(R)-1)>1e-6:
                raise ValueError("invalid optical transform")
            center=-R.T@t
            if center[2]<=0 or np.linalg.norm(center[:2])>.01:
                raise ValueError("ground origin must be below optical center")
            right=R[0,0]*x+R[0,1]*y+t[0]
            down=R[1,0]*x+R[1,1]*y+t[1]
            z=R[2,0]*x+R[2,1]*y+t[2]
        with np.errstate(divide="ignore",invalid="ignore"):
            u=self.K[0,0]*right/z+self.K[0,2]
            v=self.K[1,1]*down/z+self.K[1,2]
        w,h=self.size
        self.geometric=(z>0)&(u>=0)&(u<w-1)&(v>=0)&(v<h-1)
        self.self_excluded=exclude_self(x,y,self_exclusion)
        self.geometric &= ~self.self_excluded
        self.mx=np.where(self.geometric,u,-1).astype(np.float32)
        self.my=np.where(self.geometric,v,-1).astype(np.float32)
        self.maps=cv2.convertMaps(self.mx,self.my,cv2.CV_16SC2)
    def project(self,image,valid):
        if image.shape[:2]!=self.size[::-1] or valid.shape!=self.size[::-1]: raise ValueError("input geometry mismatch")
        out=cv2.remap(image,*self.maps,cv2.INTER_LINEAR,borderMode=cv2.BORDER_CONSTANT)
        support=cv2.remap(valid,*self.maps,cv2.INTER_LINEAR,borderMode=cv2.BORDER_CONSTANT)
        mask=(self.geometric&(support==255)).astype(np.uint8)*255
        out[mask==0]=0
        return out,mask
