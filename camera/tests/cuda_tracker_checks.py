"""GPU tracker must match the Python reference and native core on existing cases."""
import cv2
from directional_tracker import trace
from test_tracker_stage28_equivalence import cases
from test_scale_parallel_equivalence import equal

def compare_tracker(gpu,native):
    count=0
    for m,v,res,width in cases():
        expected=trace(m,v,res,expected_width=width)
        equal(expected,native(m,v,res,expected_width=width))
        equal(expected,gpu(m,v,res,expected_width=width))
        count+=1
    return count
