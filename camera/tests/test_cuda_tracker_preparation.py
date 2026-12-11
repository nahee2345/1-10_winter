"""CPU-only setup/output parity; no device execution claimed."""
import sys
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'scripts'))
import cv2,numpy as np
from directional_tracker import trace
from cuda_tracker import prepare,format_paths
from test_tracker_stage28_equivalence import cases
from test_scale_parallel_equivalence import equal

def run():
    count=0
    for m,v,res,width in cases():
        labels,boxes,anchors,unanchored=prepare(m,v,res,.18)
        expected=trace(m,v,res,expected_width=width)
        by_id={p['component']:p for p in expected['paths']}
        points=np.zeros((len(boxes),251,2));counts=np.ones(len(boxes),np.int32)
        for k,box in enumerate(boxes):
            if int(box[0]) in by_id:
                p=np.array(by_id[int(box[0])]['points_xy_m'])
                np.testing.assert_array_equal(anchors[k],p[0])
                counts[k]=len(p);points[k,:len(p)]=p
        equal(expected,format_paths(boxes,points,counts,unanchored))
        count+=1
    print('tracker preparation and formatting cases',count)
if __name__=='__main__':run()
