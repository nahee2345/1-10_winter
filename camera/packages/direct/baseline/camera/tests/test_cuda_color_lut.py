"""CPU regression for detector delegation and packed OpenCV colors."""
import sys
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'scripts'))
import cv2,numpy as np
from stripe_detector import detect
from cuda_segmentation import build_lut
from scale_pipeline import analyse_scale
from ground_bev import GroundBEV
from lens_pipeline import calibration
from test_scale_parallel_equivalence import equal

def run():
    cv2.setNumThreads(1)
    lut=build_lut();assert lut.dtype==np.uint32 and lut.nbytes==64*1024**2
    rng=np.random.default_rng(40)
    im=rng.integers(0,256,(256,640,3),dtype=np.uint8)
    x=im.astype(np.uint32);v=lut[(x[:,:,0]<<16)|(x[:,:,1]<<8)|x[:,:,2]]
    gray=cv2.cvtColor(im,cv2.COLOR_BGR2GRAY);hsv=cv2.cvtColor(im,cv2.COLOR_BGR2HSV);lab=cv2.cvtColor(im,cv2.COLOR_BGR2LAB)
    a=lab[:,:,1].astype(np.int32)-128;b=lab[:,:,2].astype(np.int32)-128
    neutral=(hsv[:,:,1]<=85)|(a*a+b*b<18**2)
    yellow=(hsv[:,:,0]>=15)&(hsv[:,:,0]<=42)&(hsv[:,:,1]>=65)&(lab[:,:,2]>=142)&(gray>=12)
    np.testing.assert_array_equal(v&255,gray);np.testing.assert_array_equal((v>>8)&255,lab[:,:,2])
    np.testing.assert_array_equal((v>>16)&1,neutral);np.testing.assert_array_equal((v>>17)&1,yellow)
    size,K,_=calibration();bev=GroundBEV(K,size,.28,35,1.,.8,.0025)
    image=np.zeros(size[::-1]+(3,),np.uint8);valid=np.full(size[::-1],255,np.uint8)
    called=[]
    def wrapper(*a):called.append(True);return detect(*a)
    equal(analyse_scale('near',bev,image,valid,'bright'),analyse_scale('near',bev,image,valid,'bright',detector=wrapper))
    assert called==[True]
    print('packed color lookup and detector delegation PASS')
if __name__=='__main__':run()
