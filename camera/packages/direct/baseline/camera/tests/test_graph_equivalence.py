import sys,time
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/"scripts"))
import numpy as np
from local_lane_graph import LocalGraph,combine
from reference_graph_bb3dcaa6 import LocalGraph as Old,combine as old_combine
def line(y,x0,scale,kind,i):
    x=np.linspace(x0,x0+(1 if scale=="near" else 2.8),160 if scale=="near" else 560)
    return dict(points=np.c_[x,y+.06*np.sin(x*2)],heading=np.arctan(.12*np.cos(x*2)),kind=kind,scale=scale,component=i)
def run():
    a=[];b=[]
    for seed in range(12):
        rng=np.random.default_rng(seed);g=LocalGraph();ref=Old()
        for frame in range(8):
            near=[line(y,.1,"near",kind,i) for i,(y,kind) in enumerate([(-.45,"WHITE"),(0,"WHITE"),(.45,"WHITE"),(-.65,"YELLOW"),(.65,"YELLOW")]) if rng.random()>.12]
            wide=[line(y,.12,"wide",kind,i) for i,(y,kind) in enumerate([(-.45,"WHITE"),(0,"WHITE"),(.45,"WHITE"),(-.65,"YELLOW"),(.65,"YELLOW")]) if rng.random()>.12]
            if frame%3==0:wide.append(line(.02,.12,"wide","WHITE",12))
            stamp=1_000_000_000+frame*30_000_000;pose=(.02*frame,0,.01*frame)
            t=time.perf_counter();obs,links=old_combine(near,wide);expected=ref.update(stamp,obs,pose,"odom");a.append((time.perf_counter()-t)*1000)
            t=time.perf_counter();obs,links2=combine(near,wide);actual=g.update(stamp,obs,pose,"odom");b.append((time.perf_counter()-t)*1000)
            assert links==links2 and expected==actual,(seed,frame)
    print("graph_equivalence",len(a),"baseline_median_ms",float(np.median(a)),"optimized_median_ms",float(np.median(b)))
if __name__=="__main__":run()
