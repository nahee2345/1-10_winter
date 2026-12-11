"""Analyze actual integrated stationary captures, preserve diagnostic images and timing."""
import argparse,csv,json,sys,time
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'scripts'))
import cv2,numpy as np
from functools import partial
from lens_pipeline import Lens,calibration
from ground_bev import GroundBEV
from self_occlusion import fixture_exclusion
from cuda_projection import CudaProjection
from cuda_segmentation import CudaDetector
from cuda_components import CudaComponents
from cuda_topology import CudaThinner
from native_tracker import NativeTracker
from scale_pipeline import ScaleProcessor,analyse_scale
from directional_tracker import overlay
ROOT=Path(__file__).resolve().parents[1]

def run(root,mode,backend,self_mask=False):
    meta=json.loads((root/'mount.json').read_text())
    rows=list(csv.DictReader((root/'frames.csv').open()))
    valid=[r for r in rows if r['valid']=='1']
    files=[root/r['sample'] for r in valid if r['sample']]
    if len(valid)<2 or len(files)<10:raise RuntimeError('insufficient actual frames')
    def rate(key):
        span=(int(valid[-1][key])-int(valid[0][key]))/1e9
        return (len(valid)-1)/span if span>0 else 0.
    size,K,_=calibration();cv2.setNumThreads(1)
    lens=Lens('nominal',str(ROOT/'config/calibration_nominal_synthetic.json')) if mode=='CALIBRATED' else None
    if lens:K=lens.K
    extent=fixture_exclusion(meta) if self_mask else None
    near=GroundBEV(K,size,meta['height_m'],meta['pitch_deg'],1.,.8,.0025,self_exclusion=extent)
    wide=GroundBEV(K,size,meta['height_m'],meta['pitch_deg'],3.,1.5,.005,self_exclusion=extent)
    mask=lens.rect_valid if lens else np.full(size[::-1],255,np.uint8)
    processor=ScaleProcessor(True);worker=analyse_scale
    if backend=='cuda':
        proj=CudaProjection();det=CudaDetector(proj.cp,rolling=True)
        components=CudaComponents(proj.cp,batched=True,paired=True,joint=True,rank_only=True)
        worker=partial(analyse_scale,thinner=CudaThinner(proj.cp,paired=True,cropped=True),
            detector=det,tracker=NativeTracker(compact=True),finisher=components.finish)
    output=root/(mode.lower()+'_'+backend+('_self_mask' if self_mask else ''));output.mkdir(exist_ok=True)
    results=[]
    try:
        for i,path in enumerate(files):
            im=cv2.imread(str(path))
            if im is None or im.shape[:2]!=size[::-1]:raise RuntimeError('invalid captured sample')
            start=time.perf_counter()
            if backend=='cuda':
                scales,raw,rect,_=processor.run_projected(proj.frame,im,lens,mask,near,wide,True,det,'bright',worker)
            else:
                raw=lens.inject(im) if lens else im
                rect=lens.rectify(raw) if lens else raw
                scales=processor.run(near,wide,rect,mask,'bright')
            elapsed=(time.perf_counter()-start)*1000
            rec=dict(sample=path.name,dual_debug_ms=elapsed)
            for data in scales:
                name=data['scale'];res=near.resolution if name=='near' else wide.resolution
                paths=data['paths']['paths']
                rec[name]=dict(valid_fraction=float(np.mean(data['valid']==255)),
                    white_paths=len(paths),yellow_pixels=int(np.count_nonzero(data['result']['yellow'])),
                    anchors_y_m=[p['anchor_y_m'] for p in paths],
                    observed_length_m=[p['length_m'] for p in paths])
                vis=overlay(data['im'],paths,res)
                if i==0:
                    cv2.imwrite(str(output/(name+'_bev.png')),data['im'])
                    cv2.imwrite(str(output/(name+'_paths.png')),vis)
                    cv2.imwrite(str(output/(name+'_valid.png')),data['valid'])
                    cv2.imwrite(str(output/(name+'_center.png')),data['result']['center'])
                    cv2.imwrite(str(output/(name+'_yellow.png')),data['result']['yellow'])
            if i==0:
                cv2.imwrite(str(output/'camera_raw.png'),raw)
                cv2.imwrite(str(output/'camera_rect.png'),rect)
            results.append(rec)
    finally:processor.close()
    summary=dict(mode=mode,backend=backend,mount=meta,received=len(rows),valid=len(valid),
        sensor_sim_fps=rate('stamp_ns'),sensor_wall_fps=rate('arrival_ns'),samples=len(results),
        sim_60fps_status='PASS' if rate('stamp_ns')>=59 else 'FAIL',
        wall_60fps_status='PASS' if rate('arrival_ns')>=59 else 'FAIL',
        sample_connection_status='PASS' if len(valid)==len(rows) and len(files)>=10 else 'FAIL',
        near_white_observed=sum(x['near']['white_paths']>0 for x in results),
        wide_white_observed=sum(x['wide']['white_paths']>0 for x in results),
        dual_debug_mean_ms=float(np.mean([x['dual_debug_ms'] for x in results])),
        stationary_only=True,full_rate_processing_test=False,ros_test=False,
        self_occlusion_certified=False,self_exclusion_m=extent,results=results)
    (output/'summary.json').write_text(json.dumps(summary,indent=2))
    print(json.dumps(summary,indent=2))
if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('root',type=Path)
    p.add_argument('--mode',choices=['IDEAL','CALIBRATED'],default='IDEAL')
    p.add_argument('--backend',choices=['cpu','cuda'],default='cuda')
    p.add_argument('--self-mask',action='store_true')
    a=p.parse_args();run(a.root,a.mode,a.backend,a.self_mask)
