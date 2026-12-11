"""Synthetic oval evaluator geometry regression."""
import math
from evaluate_moving_oval import progress
def run():
    for length in (4.,15.):
        h=length/2
        for r in (.50,.55,.95,1.,1.40,1.45):
            arc=math.pi*r;lap=2*length+2*arc
            for i in range(1001):
                s=lap*i/1001
                if s<length:x,y=-h+s,-r
                elif s<length+arc:
                    t=(s-length)/r-math.pi/2;x,y=h+r*math.cos(t),r*math.sin(t)
                elif s<2*length+arc:x,y=h-(s-length-arc),r
                else:
                    t=(s-2*length-arc)/r+math.pi/2;x,y=-h+r*math.cos(t),r*math.sin(t)
                assert abs((progress(x,y,r,length)-s+lap/2)%lap-lap/2)<1e-9
    print('4/15 m oval geometry regression PASS')
if __name__=='__main__':run()
