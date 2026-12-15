#!/usr/bin/env python3
"""Controlled Brown-Conrady injection and rectification; no ground truth in perception."""
import json
from pathlib import Path
import cv2
import numpy as np

def calibration(profile="nominal"):
    cfg=json.loads((Path(__file__).resolve().parents[1]/"config/distortion_profiles.json").read_text())
    w,h=cfg["width"],cfg["height"]
    f=w/(2*np.tan(np.deg2rad(cfg["hfov_deg"])/2))
    K=np.array([[f,0,(w-1)/2],[0,f,(h-1)/2],[0,0,1]],dtype=np.float64)
    D=np.array(cfg["profiles"][profile],dtype=np.float64)
    return (w,h),K,D

class Lens:
    def __init__(self, profile="nominal", estimated_calibration=None):
        self.size,self.K,self.D=calibration(profile)
        w,h=self.size
        x,y=np.meshgrid(np.arange(w,dtype=np.float32),np.arange(h,dtype=np.float32))
        pix=np.stack((x,y),axis=-1).reshape(-1,1,2)
        # For each distorted output pixel, find its ideal source coordinate.
        ideal=cv2.undistortPointsIter(pix,self.K,self.D,None,self.K,
            (cv2.TERM_CRITERIA_COUNT|cv2.TERM_CRITERIA_EPS,50,1e-9)).reshape(h,w,2)
        self.inject_maps=cv2.convertMaps(ideal,None,cv2.CV_16SC2)
        if estimated_calibration:
            estimate=json.loads(Path(estimated_calibration).read_text())
            if (estimate["width"],estimate["height"])!=self.size:
                raise ValueError("calibration resolution mismatch")
            self.K=np.asarray(estimate["K"],dtype=np.float64)
            self.D=np.asarray(estimate["D"],dtype=np.float64)
        self.rect_maps=cv2.initUndistortRectifyMap(self.K,self.D,None,self.K,self.size,cv2.CV_16SC2)
        mask=np.full((h,w),255,np.uint8)
        self.raw_valid=self._remap(mask,self.inject_maps)
        self.rect_valid=self._remap(self.raw_valid,self.rect_maps)
    @staticmethod
    def _remap(image,maps):
        return cv2.remap(image,*maps,interpolation=cv2.INTER_LINEAR,
                         borderMode=cv2.BORDER_CONSTANT,borderValue=0)
    def inject(self,image):
        if image.shape[:2] != self.size[::-1]:
            raise ValueError("unexpected frame size")
        return self._remap(image,self.inject_maps)
    def rectify(self,image):
        if image.shape[:2] != self.size[::-1]:
            raise ValueError("unexpected frame size")
        return self._remap(image,self.rect_maps)

def main():
    import argparse
    p=argparse.ArgumentParser()
    p.add_argument("input")
    p.add_argument("output")
    p.add_argument("--profile",choices=["mild","nominal","strong"],default="nominal")
    a=p.parse_args()
    lens=Lens(a.profile)
    frame=cv2.imread(a.input)
    if frame is None: raise ValueError("cannot read input")
    out=Path(a.output);out.mkdir(parents=True,exist_ok=True)
    raw=lens.inject(frame);rect=lens.rectify(raw)
    for name,img in [("raw",raw),("rectified",rect),("valid",lens.rect_valid)]:
        if not cv2.imwrite(str(out/(name+".png")),img): raise OSError(name)
if __name__=="__main__": main()
