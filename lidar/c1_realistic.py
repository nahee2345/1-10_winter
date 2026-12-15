"""Approximate C1 measurement stream from high-rate Gazebo snapshots.
No truth poses, object labels or synthetic target geometry in perception.
Manufacturer specs: 5k samples/s, 8-12Hz (typical 10), 0.05-12m at 70%
reflectivity, 0.05-6m at 10%, +/-30mm accuracy, 15mm ranging resolution.
Noise, dropout, bias, rotation variation and delays are TEST assumptions,
not fitted C1 statistics. Snapshot stepping approximates sequential acquisition;
do not apply this to a 10Hz instantaneous source and claim real motion fidelity.
"""
from dataclasses import dataclass
from math import pi,isfinite,inf
from random import Random
from c1_core import Scan
from c1_perception import valid_geometry

SAMPLE_HZ=5000
MIN_RANGE=.05
MAX_RANGE=12.
@dataclass(frozen=True)
class Profile:
    hz:float=10.
    hz_jitter:float=.5
    noise_sigma_m:float=.0075
    bias_m:float=.005
    quantization_m:float=.015
    dropout:float=.02
    dark_scene:bool=False
    max_snapshot_age_s:float=.025

    def __post_init__(self):
        values=(self.hz,self.hz_jitter,self.noise_sigma_m,self.bias_m,
                self.quantization_m,self.dropout,self.max_snapshot_age_s)
        if not all(map(isfinite,values)) or not 8<=self.hz<=12 or not 0<=self.hz_jitter<=2 or not 0<=self.noise_sigma_m<=.1 or abs(self.bias_m)>.1 or not 0<=self.quantization_m<=.05 or not 0<=self.dropout<=1 or not .001<=self.max_snapshot_age_s<=.05:
            raise ValueError('invalid sensor profile')

@dataclass(frozen=True)
class RollingFrame:
    scan:Scan
    acquisition_s:float
    source_missing:int
    dropped:int
    emitted_at_sim_s:float

class RollingC1:
    def __init__(self,profile=Profile(),seed=1):
        self.p=profile;self.rng=Random(seed)
        self.prev=None;self.start=None;self.n=0;self.ranges=[]
        self.missing=0;self.dropped=0

    def begin(self,start):
        hz=max(8.,min(12.,self.p.hz+self.rng.uniform(-self.p.hz_jitter,self.p.hz_jitter)))
        self.n=round(SAMPLE_HZ/hz)
        self.start=start;self.ranges=[];self.missing=0;self.dropped=0

    def measure(self,source,ray_t,angle):
        if source is None or ray_t-source.stamp>self.p.max_snapshot_age_s+1e-9:
            self.missing+=1;return float('nan')
        # Circular nearest-neighbor; no interpolation across range discontinuity.
        step=source.angle_increment;n=len(source.ranges)
        candidates=[]
        for a in (angle-2*pi,angle,angle+2*pi):
            j=round((a-source.angle_min)/step)
            if 0<=j<n:candidates.append((abs(a-source.angle_min-j*step),j))
        if not candidates or min(candidates)[0]>abs(step)*.51:
            self.missing+=1;return float('nan')
        r=source.ranges[min(candidates)[1]]
        if not isfinite(r):return r if r==inf else float('nan')
        if not MIN_RANGE<=r<=MAX_RANGE:return float('nan')
        # Global scene stress setting only: no reflectivity available per ray.
        if self.p.dark_scene and r>6.:return inf
        if self.rng.random()<self.p.dropout:
            self.dropped+=1;return float('nan')
        err=max(-.03,min(.03,self.p.bias_m+self.rng.gauss(0,self.p.noise_sigma_m)))
        r=r+err
        if self.p.quantization_m:r=round(r/self.p.quantization_m)*self.p.quantization_m
        return r if MIN_RANGE<=r<=MAX_RANGE else float('nan')

    def push(self,source):
        if not valid_geometry(source) or abs(len(source.ranges)*abs(source.angle_increment)-2*pi)>.03:
            raise ValueError('full-circle snapshot required')
        if self.prev is not None and source.stamp<=self.prev.stamp:
            raise ValueError('non-monotonic snapshot')
        if self.prev is None:self.begin(source.stamp)
        # Large gaps invalidate partial revolutions and avoid unbounded catch-up.
        if self.prev is not None and source.stamp-self.prev.stamp>.25:
            self.prev=None;self.begin(source.stamp)
        out=[]
        while True:
            i=len(self.ranges);t=self.start+i/SAMPLE_HZ
            if t>source.stamp+1e-9:break
            old=source if abs(t-source.stamp)<1e-9 else self.prev
            a=-pi+i*2*pi/self.n
            self.ranges.append(self.measure(old,t,a))
            if len(self.ranges)==self.n:
                scan=Scan(tuple(self.ranges),-pi,2*pi/self.n,t)
                out.append(RollingFrame(scan,(self.n-1)/SAMPLE_HZ,
                                        self.missing,self.dropped,source.stamp))
                self.begin(self.start+self.n/SAMPLE_HZ)
        self.prev=source
        return out

def self_test():
    def snapshot(t,r):return Scan((r,)*1000,-pi,2*pi/1000,t)
    p=Profile(hz_jitter=0.,noise_sigma_m=0.,bias_m=0.,quantization_m=0.,dropout=0.)
    c=RollingC1(p);frames=[]
    for i in range(21):frames.extend(c.push(snapshot(i*.01,1.+i*.01)))
    assert len(frames)==2
    a=frames[0];assert len(a.scan.ranges)==500 and abs(a.acquisition_s-.0998)<1e-9
    assert a.scan.ranges[0]==1. and a.scan.ranges[-1]>=1.08
    assert a.source_missing==0 and a.dropped==0
    assert abs(frames[1].scan.stamp-a.scan.stamp-.1)<1e-9
    for hz,n in ((8.,625),(12.,417)):
        c=RollingC1(Profile(hz=hz,hz_jitter=0.,dropout=0.));out=[]
        for i in range(20):out.extend(c.push(snapshot(i*.01,2.)))
        assert out and len(out[0].scan.ranges)==n
    c=RollingC1(Profile(dark_scene=True,dropout=0.,hz_jitter=0.));out=[]
    for i in range(12):out.extend(c.push(snapshot(i*.01,7.)))
    assert out and all(r==inf for r in out[0].scan.ranges)
    c=RollingC1(p);c.push(snapshot(0.,1.));out=c.push(snapshot(.1,1.))
    assert out and out[0].source_missing>300
    c=RollingC1(Profile(dropout=1.,hz_jitter=0.));out=[]
    for i in range(12):out.extend(c.push(snapshot(i*.01,1.)))
    assert out and out[0].dropped==500
    print('C1 rolling scan timing, variable counts, range and dropout checks passed')
if __name__=='__main__':self_test()
