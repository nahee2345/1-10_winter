"""Offline diagnostic on actual captured pixels; no detector thresholds changed."""
import argparse,json,sys
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'scripts'))
import cv2
import numpy as np
from lens_pipeline import Lens,calibration
from ground_bev import GroundBEV
from self_occlusion import fixture_exclusion
from stripe_detector import detect,component_labels,component_footprints,thickness_pixels
from directional_tracker import trace,overlay
from compact_tracker import prepare_compact
from native_tracker import NativeTracker
from cuda_projection import CudaProjection
from cuda_segmentation import CudaDetector
from cuda_components import CudaComponents
ROOT=Path(__file__).resolve().parents[1]

def components_report(result,valid,res):
    raw=result['center_raw'];filtered=result['center']
    h,w=raw.shape
    n,labels,stats=component_labels(raw)
    pending=component_footprints(raw,res,.03)
    rows=[]
    for k in range(1,n):
        x,y,bw,bh,area=map(int,stats[k])
        region=(labels[y:y+bh,x:x+bw]==k)
        yy,xx=np.nonzero(region)
        if area*res**2<.03*.035:reason='AREA'
        elif (x<max(2,int(np.ceil(.02/res))) or x+bw>w-max(2,int(np.ceil(.02/res)))) and np.mean((xx+x<max(2,int(np.ceil(.02/res))))|(xx+x>=w-max(2,int(np.ceil(.02/res)))))>=.90:reason='LATERAL_EDGE'
        else:reason='LENGTH_OR_THICKNESS'
        record=dict(id=k,area_px=area,x_nearest_m=(h-y-bh+.5)*res,
                    x_farthest_m=(h-y-.5)*res,
                    y_median_m=float(np.median((w/2-xx-x-.5)*res)),
                    kept_pixels=int(np.count_nonzero(filtered[y:y+bh,x:x+bw][region])))
        for px,py,pw,ph,reg,footprint in pending:
            if (px,py,pw,ph)==(x,y,bw,bh) and np.array_equal(reg>0,region):
                thickness=float(2*thickness_pixels(footprint)*res)
                record['thickness_m']=thickness
                reason='PASS' if thickness<=.03*2.1 else 'THICKNESS'
                break
        record['cpu_geometry_reason']=reason
        rows.append(record)
    labels,boxes,anchors,unanchored=prepare_compact(filtered,valid,res,.18)
    paths=trace(filtered,valid,res)['paths']
    anchored={int(box[0]):p.tolist() for box,p in zip(boxes,anchors)}
    paths_by_id={p['component']:p for p in paths}
    n,_,stats=component_labels(((filtered>0)&(valid==255)).astype(np.uint8))
    tracking=[]
    for k in range(1,n):
        x,y,bw,bh,area=map(int,stats[k])
        p=paths_by_id.get(k)
        tracking.append(dict(id=k,area_px=area,
            y_bbox_center_m=(w/2-x-bw/2)*res,x_nearest_m=(h-y-bh+.5)*res,
            anchor_xy_m=anchored.get(k),
            state='TRACKED' if p else 'UNANCHORED' if k in unanchored else 'TRACK_REJECTED',
            length_m=p['length_m'] if p else None))
    return dict(raw_components=rows,filtered_components=tracking,
                path_anchors_y_m=[p['anchor_y_m'] for p in paths])

def strip_report(im,result,valid,res):
    # Evaluation-only bands at the three known straight lane coordinates.
    # These are not passed to any perception function.
    h,w=valid.shape;gray=cv2.cvtColor(im,cv2.COLOR_BGR2GRAY)
    ys=(w/2-np.arange(w)-.5)*res
    xs=(h-np.arange(h)-.5)*res
    records=[]
    for y in (-.45,0.,.45):
        for lo,hi in ((0.,.25),(.25,.5),(.5,1.),(1.,1.8)):
            if lo>=h*res:continue
            band=(abs(ys-y)<=.035)[None,:]&(xs[:,None]>=lo)&(xs[:,None]<hi)
            good=band&(valid==255)
            vals=gray[good]
            records.append(dict(y_m=y,x_m=[lo,hi],valid_pixels=int(good.sum()),
                median_luma=float(np.median(vals)) if vals.size else None,
                p95_luma=float(np.percentile(vals,95)) if vals.size else None,
                raw_px=int(np.count_nonzero(result['center_raw'][good])),
                filtered_px=int(np.count_nonzero(result['center'][good]))))
    return records

def run(root,sample,self_mask=False):
    meta=json.loads((root/'mount.json').read_text())
    image=cv2.imread(str(root/sample))
    size,K,_=calibration()
    if image is None or image.shape[:2]!=size[::-1]:raise ValueError('invalid captured frame')
    cv2.setNumThreads(1)
    extent=fixture_exclusion(meta) if self_mask else None
    out=root/('diagnostics_self_mask' if self_mask else 'diagnostics');out.mkdir(exist_ok=True)
    lens=Lens('nominal',str(ROOT/'config/calibration_nominal_synthetic.json'))
    gpu=CudaProjection();det=CudaDetector(gpu.cp,rolling=True)
    filt=CudaComponents(gpu.cp,batched=True,paired=True,joint=True,rank_only=True)
    native=NativeTracker(compact=True)
    report={}
    for mode in ('IDEAL','CALIBRATED'):
        active=lens if mode=='CALIBRATED' else None
        rect=active.rectify(active.inject(image)) if active else image
        valid=active.rect_valid if active else np.full(size[::-1],255,np.uint8)
        near=GroundBEV(active.K if active else K,size,meta['height_m'],meta['pitch_deg'],1.,.8,.0025,self_exclusion=extent)
        wide=GroundBEV(active.K if active else K,size,meta['height_m'],meta['pitch_deg'],3.,1.5,.005,self_exclusion=extent)
        a,b,_,_=gpu.frame(image,active,valid,near,wide,False,detector=det)
        report[mode]={}
        for name,bev,g in [('near',near,a),('wide',wide,b)]:
            im,mask=bev.project(rect,valid);res=bev.resolution
            cpu=detect(im,mask,res)
            actual=filt.finish(*g.raw_candidates,g.mask==255,res)
            paths=native(actual['center'],g.mask,res)
            info=components_report(cpu,mask,res)
            info['cpu_gpu_pixel_equal']={key:bool(np.array_equal(cpu[key],actual[key])) for key in ('center_raw','center','yellow_raw','yellow')}
            info['self_exclusion_m']=extent
            info['cpu_gpu_bev_equal']=bool(np.array_equal(im,g.im) and np.array_equal(mask,g.mask))
            info['gpu_path_anchors_y_m']=[p['anchor_y_m'] for p in paths['paths']]
            info['straight_band_samples']=strip_report(im,cpu,mask,res)
            report[mode][name]=info
            tiles=[im,cv2.cvtColor(actual['center_raw'],cv2.COLOR_GRAY2BGR),
                   cv2.cvtColor(actual['center'],cv2.COLOR_GRAY2BGR),
                   overlay(g.im,paths['paths'],res)]
            for tile,label in zip(tiles,('BEV','RAW CANDIDATES','FILTERED','TRACKED')):
                tile[:23]=0;cv2.putText(tile,label,(5,17),cv2.FONT_HERSHEY_SIMPLEX,.48,(255,255,255),1)
            cv2.imwrite(str(out/(mode.lower()+'_'+name+'.png')),np.hstack(tiles))
    cv2.imwrite(str(out/'ideal_input.png'),image)
    (out/'report.json').write_text(json.dumps(report,indent=2,allow_nan=False))
    print(json.dumps(report,indent=2,allow_nan=False))

if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('root',type=Path);p.add_argument('--sample',default='frame_0.ppm')
    p.add_argument('--self-mask',action='store_true')
    a=p.parse_args();run(a.root,a.sample,a.self_mask)
