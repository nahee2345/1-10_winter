"""CPU refactoring parity for injected label and thickness functions."""
import sys
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'scripts'))
import cv2,numpy as np
from stripe_detector import components,component_labels,thickness_pixels
def run():
    for seed in range(12):
        a=np.zeros((100,120),np.uint8)
        cv2.line(a,(50,99),(30+seed,0),255,7+seed)
        cv2.rectangle(a,(75,20),(100,40),255,2)
        calls=[]
        def labels(m):
            calls.append('labels');return component_labels(m)
        def thickness(m,t):
            calls.append('thickness');assert t>0;return thickness_pixels(m,t)
        for w in (.03,.05):
            np.testing.assert_array_equal(components(a,.005,w),components(a,.005,w,labels,thickness))
        assert 'thickness' in calls and calls.count('labels')==2
    print('component backend delegation PASS')
if __name__=='__main__':run()
