"""Paired serial/thread comparison on identical actual Gazebo frames."""
import sys,time,json,statistics
from pathlib import Path
import cv2,numpy as np
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'scripts'))
from scale_pipeline import ScaleProcessor
from ground_bev import GroundBEV
from lens_pipeline import calibration
from test_scale_parallel_equivalence import equal
def run(root):
    cv2.setNumThreads(1)
    cv2.cvtColor(np.zeros((8,8,3),np.uint8),cv2.COLOR_BGR2LAB)
    size,K,_=calibration()
    near=GroundBEV(K,size,.28,35,1.,.8,.0025)
    wide=GroundBEV(K,size,.28,35,3.,1.5,.005)
    processors=[ScaleProcessor(False),ScaleProcessor(True)]
    records=[]
    try:
        for group in ('straight','random'):
            frames=sorted((root/group).glob('frame_*.ppm'))
            if len(frames)!=3:raise RuntimeError('three captured frames required per group')
            for frame in frames:
                im=cv2.imread(str(frame))
                if im is None or im.shape[:2]!=size[::-1]:raise RuntimeError('invalid frame')
                valid=np.full(size[::-1],255,np.uint8)
                im.setflags(write=False);valid.setflags(write=False)
                for rep in range(3):
                    outputs={};times={}
                    for mode in ((0,1) if rep%2==0 else (1,0)):
                        start=time.perf_counter()
                        outputs[mode]=processors[mode].run(near,wide,im,valid,'bright')
                        times[mode]=(time.perf_counter()-start)*1000
                    equal(outputs[0],outputs[1])
                    records.append(dict(group=group,frame=frame.name,rep=rep,serial_ms=times[0],parallel_ms=times[1]))
                    (root/'scale_pair_records.json').write_text(json.dumps(records,indent=2))
        summary=dict(cases=len(records),serial_median_ms=statistics.median(x['serial_ms'] for x in records),parallel_median_ms=statistics.median(x['parallel_ms'] for x in records))
        (root/'scale_pair_summary.json').write_text(json.dumps(summary,indent=2))
        print(json.dumps(summary,indent=2))
    finally:
        for p in processors:p.close()
if __name__=='__main__':run(Path(sys.argv[1]))
