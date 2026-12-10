"""Metric inverse perspective mapping; x forward, y left; camera ground projection origin."""
import cv2
import numpy as np

class GroundBEV:
    def __init__(self,K,size,height,pitch_deg,forward,lateral,resolution):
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
        u=self.K[0,0]*(-y)/z+self.K[0,2]
        v=self.K[1,1]*down/z+self.K[1,2]
        w,h=self.size
        self.geometric=(z>0)&(u>=0)&(u<w-1)&(v>=0)&(v<h-1)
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
