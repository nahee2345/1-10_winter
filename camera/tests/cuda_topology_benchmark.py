"""Actual hardware parity and paired full-scale timing for CUDA topology."""
import argparse,json,sys,time,subprocess
from functools import partial
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'scripts'))
import cv2,numpy as np
from cuda_projection import CudaProjection
from cuda_topology import CudaThinner
from ground_bev import GroundBEV
from lens_pipeline import Lens,calibration
from lane_topology import thin
from scale_pipeline import ScaleProcessor,analyse_scale
from test_scale_parallel_equivalence import equal

def stress(gpu):
    cases=[]
    # Exhaustive 3x3 patterns including borders and disconnected pieces.
    for k in range(512):
        cases.append(np.array([(k>>i)&1 for i in range(9)],np.uint8).reshape(3,3))
    for seed in range(20):
        rng=np.random.default_rng(seed);a=np.zeros((97,129),np.uint8)
        for _ in range(6):
            p=rng.integers([0,0],[129,97],size=(4,2)).astype(np.int32)
            cv2.polylines(a,[p],False,255,int(rng.integers(1,18)))
        cases.append(a)
    for a in cases:np.testing.assert_array_equal(gpu(a),thin(a))
    return len(cases)

def stats(values):
    a=np.asarray(values,float)
    return dict(samples=len(a),mean_ms=float(a.mean()),p50_ms=float(np.median(a)),
                p95_ms=float(np.percentile(a,95)),p99_ms=float(np.percentile(a,99)))
def run(root,out,repeats,segmentation=False,tracking=False,fused=False,rolling=False,paired_thinning=False,cropped_thinning=False,overlap=False,components_gpu=False,tracking_gpu=False,batch_components=False,compact_tracker=False,paired_components=False,joint_components=False,rank_components=False):
    if rank_components:joint_components=True
    if joint_components:paired_components=True
    if paired_components:compact_tracker=True
    if compact_tracker:batch_components=True
    if batch_components and tracking_gpu:raise ValueError('batch comparison requires native tracker')
    if batch_components:components_gpu=True
    if tracking_gpu:components_gpu=True
    if components_gpu:overlap=True
    if overlap:cropped_thinning=True
    if cropped_thinning:paired_thinning=True
    if paired_thinning:rolling=True
    if rolling:fused=True
    frames=sorted(root.rglob('frame_*.ppm'))
    if not frames:raise ValueError('actual captured PPM files required')
    cv2.setNumThreads(1);cv2.cvtColor(np.zeros((8,8,3),np.uint8),cv2.COLOR_BGR2LAB)
    cuda=CudaProjection();gpu=CudaThinner(cuda.cp)
    stress_count=stress(gpu);print('exact synthetic skeleton cases:',stress_count,flush=True)
    size,K,_=calibration();lens=Lens('nominal',str(Path(__file__).resolve().parents[1]/'config/calibration_nominal_synthetic.json'))
    workers={'cpu_topology':analyse_scale,'cuda_topology':partial(analyse_scale,thinner=gpu)}
    detector_cases=0
    if segmentation or tracking or fused:
        from cuda_segmentation import CudaDetector
        from cuda_segmentation_checks import stress_detector
        detector=CudaDetector(cuda.cp)
        detector_cases=stress_detector(detector)
        print('exact detector stress cases:',detector_cases,flush=True)
        workers={'cpu_segmentation':partial(analyse_scale,thinner=gpu),
                 'cuda_segmentation':partial(analyse_scale,thinner=gpu,detector=detector)}
    if tracking or fused:
        from native_tracker import NativeTracker
        native=NativeTracker()
        workers={'python_tracker':partial(analyse_scale,thinner=gpu,detector=detector),
                 'native_tracker':partial(analyse_scale,thinner=gpu,detector=detector,tracker=native)}
    if fused:
        workers={'separate':partial(analyse_scale,thinner=gpu,detector=detector,tracker=native),
                 'fused':partial(analyse_scale,thinner=gpu,detector=detector,tracker=native)}
    if rolling:
        from cuda_window_checks import compare_windows
        roll_detector=CudaDetector(cuda.cp,rolling=True,lut=detector.lut)
        window_cases=compare_windows(detector,roll_detector)
        print('exact rolling window cases:',window_cases,flush=True)
        workers={'direct_window':workers['fused'],'rolling_window':workers['fused']}
    else:window_cases=0
    if paired_thinning:
        from cuda_paired_thinning_checks import compare_pairs
        pair_gpu=CudaThinner(cuda.cp,paired=True)
        pair_cases=compare_pairs(gpu,pair_gpu)
        print('exact paired thinning cases:',pair_cases,flush=True)
        workers={'separate_thinning':partial(analyse_scale,thinner=gpu,detector=roll_detector,tracker=native),
                 'paired_thinning':partial(analyse_scale,thinner=pair_gpu,detector=roll_detector,tracker=native)}
    else:pair_cases=0
    if cropped_thinning:
        crop_gpu=CudaThinner(cuda.cp,paired=True,cropped=True)
        crop_cases=compare_pairs(gpu,crop_gpu)
        print('exact cropped thinning cases:',crop_cases,flush=True)
        workers['cropped_thinning']=partial(analyse_scale,thinner=crop_gpu,detector=roll_detector,tracker=native)
    else:crop_cases=0
    if overlap:
        workers={'barrier':workers['cropped_thinning'],'overlap':workers['cropped_thinning']}
    if components_gpu:
        from cuda_components import CudaComponents
        from cuda_component_checks import compare_components
        component_backend=CudaComponents(cuda.cp)
        component_cases=compare_components(component_backend)
        print('exact component filter cases:',component_cases,flush=True)
        workers={'cpu_components':workers['overlap'],'gpu_components':partial(workers['overlap'],finisher=component_backend.finish)}
        component_backend.boundary_cpu_checks=component_backend.thickness_calls=0
    else:component_cases=0
    if tracking_gpu:
        from cuda_tracker import CudaTracker
        from cuda_tracker_checks import compare_tracker
        tracker_backend=CudaTracker(cuda.cp)
        tracker_cases=compare_tracker(tracker_backend,native)
        print('exact CUDA tracking cases:',tracker_cases,flush=True)
        workers={'native_tracker':workers['gpu_components'],'gpu_tracker':partial(workers['gpu_components'],tracker=tracker_backend)}
    else:tracker_cases=0
    if batch_components:
        batch_backend=CudaComponents(cuda.cp,batched=True)
        batch_cases=compare_components(batch_backend)
        from cuda_batch_checks import compare_batches
        rank_cases=compare_batches(component_backend,batch_backend)
        print('batch component and rank cases:',batch_cases,rank_cases,flush=True)
        workers={'separate_components':workers['gpu_components'],
                 'batched_components':partial(workers['gpu_components'],finisher=batch_backend.finish)}
    else:batch_cases=rank_cases=0
    if compact_tracker:
        from test_compact_tracker import compare_compact
        compact=NativeTracker(compact=True)
        compact_cases=compare_compact(native,compact)
        print('compact tracker exact cases:',compact_cases,flush=True)
        workers={'native_tracker':workers['batched_components'],
                 'compact_tracker':partial(workers['batched_components'],tracker=compact)}
    else:compact_cases=0
    if paired_components:
        from test_component_packing import compare_packing
        pair_components=CudaComponents(cuda.cp,batched=True,paired=True)
        packed_cases=compare_packing(pair_components.labels)
        print('exact paired component filter cases:',packed_cases,flush=True)
        workers={'separate_labels':workers['compact_tracker'],
                 'paired_labels':partial(workers['compact_tracker'],finisher=pair_components.finish)}
    else:packed_cases=0
    if joint_components:
        from test_joint_components import compare_joint
        joint=CudaComponents(cuda.cp,batched=True,paired=True,joint=True)
        joint_cases=compare_joint(joint.labels,joint.batch.mixed)
        print('joint color exact cases:',joint_cases,flush=True)
        workers={'per_color_batch':workers['paired_labels'],
                 'joint_color_batch':partial(workers['paired_labels'],finisher=joint.finish)}
    else:joint_cases=0
    if rank_components:
        from test_rank_decision import compare_rank,test_bracket
        rank_backend=CudaComponents(cuda.cp,batched=True,paired=True,joint=True,rank_only=True)
        rank_decision_cases=compare_rank(rank_backend);bracket_cases=test_bracket()
        print('exact rank decision cases:',rank_decision_cases,bracket_cases,flush=True)
        rank_backend.decision.calls=rank_backend.decision.precise=0
        workers={'full_rank':workers['joint_color_batch'],
                 'bounded_rank':partial(workers['joint_color_batch'],finisher=rank_backend.finish)}
    else:rank_decision_cases=bracket_cases=0
    processors={'near_only':ScaleProcessor(False),'both_parallel':ScaleProcessor(True)}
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
                reference=processors['both_parallel'].run(near,wide,rect,valid,polarity)
                a,b,_,_=cuda.frame(im,active,valid,near,wide,False,detector=roll_detector if rolling else detector if fused else None,polarity=polarity)
                equal(reference,processors['both_parallel'].run(a,b,None,valid,polarity,worker=list(workers.values())[-1]))
                for case,processor in processors.items():
                    dual=wide if case=='both_parallel' else None
                    for rep in range(repeats):
                        measured={}
                        for backend in (list(workers)[rep%len(workers):]+list(workers)[:rep%len(workers)]):
                            start=time.perf_counter()
                            if overlap and (backend=='overlap' or components_gpu):
                                results,_,_,projection_ms=processor.run_projected(cuda.frame,im,active,valid,near,dual,False,roll_detector,polarity,workers[backend])
                                projected=start+projection_ms/1000
                            else:
                                a,b,_,_=cuda.frame(im,active,valid,near,dual,False,detector=roll_detector if paired_thinning else (roll_detector if backend=='rolling_window' else detector) if rolling else detector if fused and backend=='fused' else None,polarity=polarity)
                                projected=time.perf_counter()
                                results=processor.run(a,b,None,valid,polarity,worker=workers[backend])
                            end=time.perf_counter()
                            equal(reference if dual is not None else reference[:1],results)
                            t={'total_ms':(end-start)*1000,'projection_and_precompute_ms':(projected-start)*1000,'analysis_wall_ms':(end-projected)*1000}
                            for result in results:t.update(result['timing'])
                            measured[backend]=t
                        rows.append(dict(mode=mode,frame=str(path.relative_to(root)),case=case,repetition=rep,**measured))
                out.write_text(json.dumps(rows,indent=2,allow_nan=False))
        summary=dict(sha=subprocess.check_output(['git','rev-parse','HEAD'],text=True).strip(),
                     device=str(cuda.cp.cuda.runtime.getDeviceProperties(cuda.cp.cuda.Device().id)['name']),
                     exact_skeleton_cases=stress_count,exact_detector_cases=detector_cases,exact_window_cases=window_cases,exact_paired_thinning_cases=pair_cases,exact_cropped_thinning_cases=crop_cases,exact_component_cases=component_cases,exact_gpu_tracker_cases=tracker_cases,exact_batch_component_cases=batch_cases,exact_batch_rank_cases=rank_cases,exact_compact_tracker_cases=compact_cases,exact_packed_component_cases=packed_cases,exact_joint_cases=joint_cases,exact_rank_decision_cases=rank_decision_cases,rank_bracket_cases=bracket_cases,paired_cases=len(rows),exact_output_parity=True,results={})
        for mode in ('IDEAL','CALIBRATED'):
            summary['results'][mode]={}
            for backend in workers:
                d={}
                for case in processors:
                    items=[r[backend] for r in rows if r['mode']==mode and r['case']==case]
                    d[case]={k:stats([x[k] for x in items]) for k in sorted(items[0])}
                mean=(d['near_only']['total_ms']['mean_ms']+d['both_parallel']['total_ms']['mean_ms'])/2
                d['alternating_estimate']=dict(mean_ms=mean,near_fps=1000/mean,wide_fps=500/mean)
                summary['results'][mode][backend]=d
        if components_gpu:summary['thickness_checks']={'calls':component_backend.thickness_calls,'boundary_cpu_checks':component_backend.boundary_cpu_checks}
        if batch_components:summary['batch_thickness_checks']={'calls':batch_backend.thickness_calls,'boundary_cpu_checks':batch_backend.boundary_cpu_checks}
        if paired_components:summary['paired_component_thickness_checks']={'calls':pair_components.thickness_calls,'boundary_cpu_checks':pair_components.boundary_cpu_checks}
        if rank_components:summary['rank_decisions']={'calls':rank_backend.decision.calls,'precise':rank_backend.decision.precise}
        out.with_name('rank_components_summary.json' if rank_components else 'joint_components_summary.json' if joint_components else 'paired_components_summary.json' if paired_components else 'compact_tracker_summary.json' if compact_tracker else 'cuda_batch_components_summary.json' if batch_components else 'cuda_tracker_summary.json' if tracking_gpu else 'cuda_components_summary.json' if components_gpu else 'cuda_overlap_summary.json' if overlap else 'cuda_cropped_thinning_summary.json' if cropped_thinning else 'cuda_paired_thinning_summary.json' if paired_thinning else 'cuda_rolling_summary.json' if rolling else ('cuda_fused_summary.json' if fused else ('native_tracker_summary.json' if tracking else ('cuda_segmentation_summary.json' if segmentation else 'cuda_topology_summary.json')))).write_text(json.dumps(summary,indent=2))
        print(json.dumps(summary,indent=2))
    finally:
        for p in processors.values():p.close()
if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('frames',type=Path);p.add_argument('output',type=Path)
    p.add_argument('--repeats',type=int,default=2);p.add_argument('--segmentation',action='store_true');p.add_argument('--tracking',action='store_true');p.add_argument('--fused',action='store_true');p.add_argument('--rolling',action='store_true');p.add_argument('--paired-thinning',action='store_true');p.add_argument('--cropped-thinning',action='store_true');p.add_argument('--overlap',action='store_true');p.add_argument('--gpu-components',action='store_true');p.add_argument('--gpu-tracker',action='store_true');p.add_argument('--batch-components',action='store_true');p.add_argument('--compact-tracker',action='store_true');p.add_argument('--paired-components',action='store_true');p.add_argument('--joint-components',action='store_true');p.add_argument('--rank-components',action='store_true');a=p.parse_args()
    if a.repeats<1:raise ValueError('positive repeats required')
    a.output.parent.mkdir(parents=True,exist_ok=True);run(a.frames,a.output,a.repeats,a.segmentation,a.tracking,a.fused,a.rolling,a.paired_thinning,a.cropped_thinning,a.overlap,a.gpu_components,a.gpu_tracker,a.batch_components,a.compact_tracker,a.paired_components,a.joint_components,a.rank_components)
