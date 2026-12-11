"""Frame-local control-only projection, same white path detector/tracker as full pipeline."""
import time
from stripe_detector import detect,finish
from directional_tracker import trace

def analyse_control_scale(scale,bev,rect,valid,polarity,detector=detect,tracker=trace,finisher=finish):
    start=time.perf_counter()
    im,mask=bev.project(rect,valid);res=bev.resolution
    t0=time.perf_counter()
    cached=getattr(bev,'raw_candidates',None)
    if cached is None:result=detector(im,mask,res,polarity)
    else:result=finisher(*cached,mask==255,res)
    t1=time.perf_counter()
    paths=tracker(result['center'],mask,res)
    t2=time.perf_counter()
    # Stage71 only consumes these current-frame white stripe paths.
    # No spline, yellow trace, graph, topology or recovery feeds its controller.
    timing={scale+'_bev_ms':(t0-start)*1000,scale+'_segmentation_ms':(t1-t0)*1000,
            scale+'_trace_ms':(t2-t1)*1000,scale+'_ms':(t2-start)*1000}
    return dict(scale=scale,im=im,valid=mask,result=result,paths=paths,timing=timing)
