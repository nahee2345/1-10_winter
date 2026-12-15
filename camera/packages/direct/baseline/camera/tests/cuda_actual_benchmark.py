"""Required hardware test: actual CUDA launch and exact reference comparison."""
import argparse,json,sys,time,statistics,platform
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'scripts'))
import cv2,numpy as np
from cuda_projection import CudaProjection
from lens_pipeline import Lens,calibration
from ground_bev import GroundBEV
from scale_pipeline import ScaleProcessor
from test_scale_parallel_equivalence import equal

def run(root,out,repeats):
    cv2.setNumThreads(1)
    cv2.cvtColor(np.zeros((8,8,3),np.uint8),cv2.COLOR_BGR2LAB)
    cuda=CudaProjection();cp=cuda.cp
    size,K,_=calibration()
    lens=Lens('nominal',str(Path(__file__).resolve().parents[1]/'config/calibration_nominal_synthetic.json'))
    processor=ScaleProcessor(False)
    frames=sorted(root.rglob('frame_*.ppm'))
    if not frames:raise ValueError('actual Gazebo PPM frames required')
    records=[]
    try:
        for mode in ('IDEAL','CALIBRATED'):
            active=lens if mode=='CALIBRATED' else None
            intrinsics=lens.K if active else K
            near=GroundBEV(intrinsics,size,.28,35,1.,.8,.0025)
            wide=GroundBEV(intrinsics,size,.28,35,3.,1.5,.005)
            valid=lens.rect_valid if active else np.full(size[::-1],255,np.uint8)
            for path in frames:
                im=cv2.imread(str(path))
                if im is None or im.shape[:2]!=size[::-1]:raise ValueError('invalid actual frame')
                polarity='dark' if 'white_floor' in path.parts else 'bright'
                raw=active.inject(im) if active else im;rect=active.rectify(raw) if active else raw
                a,b,raw_gpu,rect_gpu=cuda.frame(im,active,valid,near,wide,True)
                np.testing.assert_array_equal(raw_gpu,raw);np.testing.assert_array_equal(rect_gpu,rect)
                for p,q in ((a,near),(b,wide)):
                    image,mask=q.project(rect,valid)
                    np.testing.assert_array_equal(p.im,image);np.testing.assert_array_equal(p.mask,mask)
                for i in range(repeats):
                    results={};times={}
                    for backend in (('cpu','cuda') if i%2==0 else ('cuda','cpu')):
                        start=time.perf_counter()
                        if backend=='cpu':
                            x=active.rectify(active.inject(im)) if active else im
                            results[backend]=processor.run(near,wide,x,valid,polarity)
                        else:
                            a,b,_,_=cuda.frame(im,active,valid,near,wide,False)
                            results[backend]=processor.run(a,b,None,valid,polarity)
                        times[backend]=(time.perf_counter()-start)*1000
                    equal(results['cpu'],results['cuda'])
                    records.append(dict(mode=mode,frame=str(path.relative_to(root)),repetition=i,cpu_ms=times['cpu'],cuda_ms=times['cuda']))
                    out.write_text(json.dumps(records,indent=2))
        prop=cp.cuda.runtime.getDeviceProperties(cp.cuda.Device().id)
        summary=dict(device=prop['name'].decode() if isinstance(prop['name'],bytes) else str(prop['name']),
            platform=platform.machine(),cupy=cp.__version__,cuda_runtime=cp.cuda.runtime.runtimeGetVersion(),samples=len(records))
        for backend in ('cpu','cuda'):
            a=np.array([r[backend+'_ms'] for r in records])
            summary[backend]=dict(p50_ms=float(np.median(a)),p95_ms=float(np.percentile(a,95)),p99_ms=float(np.percentile(a,99)),throughput_equivalent_fps=1000/float(a.mean()))
        out.with_name('cuda_summary.json').write_text(json.dumps(summary,indent=2))
        print(json.dumps(summary,indent=2))
    finally:processor.close()
if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('frames',type=Path);p.add_argument('output',type=Path);p.add_argument('--repeats',type=int,default=3)
    a=p.parse_args()
    if a.repeats<1:raise ValueError('positive repeats required')
    a.output.parent.mkdir(parents=True,exist_ok=True);run(a.frames,a.output,a.repeats)
