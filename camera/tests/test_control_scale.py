"""Exact control input parity; same detector, tracker, and frame geometry."""
import json,sys,time
from pathlib import Path
import cv2,numpy as np
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'scripts'))
from control_scale import analyse_control_scale
from scale_pipeline import analyse_scale
from native_tracker import NativeTracker
from stage71_camera_control import Stage71Controller,MAX_SPEED
from ground_bev import GroundBEV
from lens_pipeline import Lens

class Prepared:
    def __init__(self,im,mask,res):self.im=im;self.mask=mask;self.resolution=res
    def project(self,rect,valid):return self.im,self.mask

def run():
    cv2.setNumThreads(1);cv2.cvtColor(np.zeros((8,8,3),np.uint8),cv2.COLOR_BGR2LAB)
    tracker=NativeTracker(compact=True)
    old=Stage71Controller();new=Stage71Controller()
    for i,(light,bend) in enumerate(((15,0.),(4,0.),(45,.12),(15,-.12),(23,.22))):
        results=[[],[]];timing=[0.,0.]
        for name,res,h,w in (('near',.0025,400,640),('wide',.005,700,600)):
            im=np.full((h,w,3),light,np.uint8);valid=np.full((h,w),255,np.uint8)
            y=np.arange(h);x=(h-y-.5)*res
            for lateral in (-.45,0.,.45):
                cols=w/2-(lateral+bend*x*x)/res
                pts=np.column_stack((cols,y)).astype(np.int32)
                cv2.polylines(im,[pts],False,(71,71,71) if light==4 else (255,255,255),round(.03/res))
            cv2.line(im,(round(w/2+.68/res),0),(round(w/2+.68/res),h-1),(0,225,255),max(1,round(.05/res)))
            bev=Prepared(im,valid,res)
            for j,fn in enumerate((analyse_scale,analyse_control_scale)):
                t=time.perf_counter();r=fn(name,bev,None,valid,'bright',tracker=tracker);timing[j]+=(time.perf_counter()-t)*1000
                results[j].append(r)
            a,b=results[0][-1],results[1][-1]
            assert json.dumps(a['paths'],sort_keys=True)==json.dumps(b['paths'],sort_keys=True)
            for k in ('center','yellow','center_raw','yellow_raw'):assert np.array_equal(a['result'][k],b['result'][k])
            assert np.array_equal(a['im'],b['im']) and np.array_equal(a['valid'],b['valid'])
        commands=[c.update(r[0]['paths']['paths'],MAX_SPEED,r[1]['paths']['paths'],(i+1)*33_000_000) for c,r in zip((old,new),results)]
        assert commands[0]==commands[1]
        print('scene',i,'full_ms',round(timing[0],2),'control_ms',round(timing[1],2),'command',commands[0])
    print('Exact white paths, masks, images and Stage71 commands parity PASS')
if __name__=='__main__':run()
