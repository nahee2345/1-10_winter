"""Real captured-frame CUDA stage profiling; no synthetic fallback or ROS FPS claim."""
import argparse,json,sys,time,platform,subprocess
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'scripts'))
import cv2,numpy as np
from cuda_projection import CudaProjection
from ground_bev import GroundBEV
from lens_pipeline import Lens,calibration
from scale_pipeline import ScaleProcessor
from test_scale_parallel_equivalence import equal

def stats(values):
    a=np.asarray(values,float)
    return dict(samples=len(a),mean_ms=float(a.mean()),p50_ms=float(np.median(a)),
                p95_ms=float(np.percentile(a,95)),p99_ms=float(np.percentile(a,99)))
def summarize(rows):
    result={}
    for mode in ('IDEAL','CALIBRATED'):
        group=[x for x in rows if x['mode']==mode]
        result[mode]={}
        for case in ('near_only','both_serial','both_parallel'):
            records=[x for x in group if x['case']==case]
            keys=sorted(set.intersection(*(set(x['timings']) for x in records)))
            result[mode][case]={k:stats([x['timings'][k] for x in records]) for k in keys}
        near=result[mode]['near_only']['total_ms']['mean_ms']
        for label in ('both_serial','both_parallel'):
            dual=result[mode][label]['total_ms']['mean_ms']
            mean=(near+dual)/2
            result[mode][label+'_60_30_estimate']=dict(mean_ms=mean,near_fps=1000/mean,
                wide_fps=500/mean,scope='alternating measured near-only and dual frames; no graph or ROS')
    return result

def run(root,out,repeats):
    frames=sorted(root.rglob('frame_*.ppm'))
    if not frames:raise ValueError('captured Gazebo PPM frames required')
    cv2.setNumThreads(1)
    cv2.cvtColor(np.zeros((8,8,3),np.uint8),cv2.COLOR_BGR2LAB)
    cuda=CudaProjection();cp=cuda.cp
    size,K,_=calibration()
    lens=Lens('nominal',str(Path(__file__).resolve().parents[1]/'config/calibration_nominal_synthetic.json'))
    processors={'near_only':ScaleProcessor(False),'both_serial':ScaleProcessor(False),'both_parallel':ScaleProcessor(True)}
    rows=[]
    try:
        for mode in ('IDEAL','CALIBRATED'):
            active=lens if mode=='CALIBRATED' else None
            intrinsics=lens.K if active else K
            near=GroundBEV(intrinsics,size,.28,35,1.,.8,.0025)
            wide=GroundBEV(intrinsics,size,.28,35,3.,1.5,.005)
            valid=lens.rect_valid if active else np.full(size[::-1],255,np.uint8)
            for path in frames:
                im=cv2.imread(str(path))
                if im is None or im.shape[:2]!=size[::-1]:raise ValueError('invalid captured frame')
                polarity='dark' if 'white_floor' in path.parts else 'bright'
                rect=active.rectify(active.inject(im)) if active else im
                reference=processors['both_serial'].run(near,wide,rect,valid,polarity)
                # Warm GPU map cache and CPU worker threads outside measured intervals.
                a,b,_,_=cuda.frame(im,active,valid,near,wide,False)
                equal(reference,processors['both_parallel'].run(a,b,None,valid,polarity))
                cases=list(processors)
                for rep in range(repeats):
                    for case in cases[rep%3:]+cases[:rep%3]:
                        start=time.perf_counter()
                        a,b,_,_=cuda.frame(im,active,valid,near,None if case=='near_only' else wide,False)
                        projected=time.perf_counter()
                        results=processors[case].run(a,b,None,valid,polarity)
                        end=time.perf_counter()
                        equal(reference[:1] if case=='near_only' else reference,results)
                        timing=dict(projection_ms=(projected-start)*1000,
                                    analysis_wall_ms=(end-projected)*1000,total_ms=(end-start)*1000)
                        for result in results:timing.update(result['timing'])
                        rows.append(dict(mode=mode,frame=str(path.relative_to(root)),case=case,repetition=rep,timings=timing))
                out.write_text(json.dumps(rows,indent=2,allow_nan=False))
        prop=cp.cuda.runtime.getDeviceProperties(cp.cuda.Device().id)
        name=prop['name'].decode() if isinstance(prop['name'],bytes) else str(prop['name'])
        summary=dict(sha=subprocess.check_output(['git','rev-parse','HEAD'],text=True).strip(),
            device=name,platform=platform.machine(),opencv=cv2.__version__,cupy=cp.__version__,
            frames=len(frames),samples=len(rows),exact_parity=True,results=summarize(rows))
        out.with_name('stage_profile_summary.json').write_text(json.dumps(summary,indent=2,allow_nan=False))
        print(json.dumps(summary,indent=2,allow_nan=False))
    finally:
        for p in processors.values():p.close()
if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('frames',type=Path);p.add_argument('output',type=Path)
    p.add_argument('--repeats',type=int,default=2);a=p.parse_args()
    if a.repeats<1:raise ValueError('positive repeat count required')
    a.output.parent.mkdir(parents=True,exist_ok=True);run(a.frames,a.output,a.repeats)
