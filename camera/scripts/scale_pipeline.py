"""Pure frame-local scale processing; no ROS, shared graph or temporal state."""
from concurrent.futures import ThreadPoolExecutor,wait
import time
from stripe_detector import detect,finish
from directional_tracker import trace
from curve_geometry import analyse_paths
from lane_topology import inspect_both,thin
from lane_recovery import recover
from local_lane_graph import observations

def analyse_scale(scale,bev,rect,valid,polarity,thinner=thin,detector=detect,tracker=trace,finisher=finish):
    start=time.perf_counter()
    im,mask=bev.project(rect,valid);res=bev.resolution
    t0=time.perf_counter()
    timing=dict(bev_ms=(t0-start)*1000)
    cached=getattr(bev,'raw_candidates',None)
    if cached is None:result=detector(im,mask,res,polarity)
    else:result=finisher(*cached,mask==255,res)
    t1=time.perf_counter()
    paths=tracker(result['center'],mask,res)
    yellow_paths=tracker(result['yellow'],mask,res,expected_width=.05)
    t2=time.perf_counter()
    white=analyse_paths(paths['paths'],result['center'],mask,res)
    yellow=analyse_paths(yellow_paths['paths'],result['yellow'],mask,res)
    t3=time.perf_counter()
    top=inspect_both(result['center'],result['yellow'],mask,res,thinner)
    t4=time.perf_counter()
    rec=recover(white,yellow,mask,res,topology='TRANSITION' if top['state']=='TRANSITION_SUSPECTED' else 'UNKNOWN')
    obs=observations(white,scale,'WHITE')+observations(yellow,scale,'YELLOW')
    end=time.perf_counter()
    timing.update(segmentation_ms=(t1-t0)*1000,trace_ms=(t2-t1)*1000,
                  spline_ms=(t3-t2)*1000,tracking_spline_ms=(t3-t1)*1000,
                  topology_ms=(t4-t3)*1000,recovery_ms=(end-t4)*1000)
    return dict(scale=scale,im=im,valid=mask,result=result,paths=paths,white=white,
                yellow=yellow,top=top,recovery=rec,observations=obs,
                timing={**{scale+'_'+k:v for k,v in timing.items()},scale+'_ms':(end-start)*1000})

class ScaleProcessor:
    """Two bounded workers, synchronous join per image, no cross-frame backlog."""
    def __init__(self,parallel=False):
        self.pool=ThreadPoolExecutor(max_workers=2,thread_name_prefix='camera-scale') if parallel else None
    def run(self,near,wide,rect,valid,polarity,worker=analyse_scale):
        jobs=[('near',near)]
        if wide is not None:jobs.append(('wide',wide))
        if self.pool is None or len(jobs)==1:
            return [worker(name,bev,rect,valid,polarity) for name,bev in jobs]
        futures=[self.pool.submit(worker,name,bev,rect,valid,polarity) for name,bev in jobs]
        # Always join BOTH workers, including when one raises. Never leak results
        # into the next frame or mutate graph/ROS messages from workers.
        wait(futures)
        return [f.result() for f in futures]
    def run_projected(self,project,image,lens,valid,near,wide,debug,detector,polarity,worker=analyse_scale):
        """Dispatch completed scales while the next projection is being prepared.
        One caller owns the projector; no cross-frame jobs or ROS worker calls.
        Return results, debug images and projection-dispatch wall time.
        """
        start=time.perf_counter()
        if self.pool is None or wide is None:
            a,b,raw,rect=project(image,lens,valid,near,wide,debug,detector=detector,polarity=polarity)
            projected=time.perf_counter()
            results=self.run(a,b,None,valid,polarity,worker)
            return results,raw,rect,(projected-start)*1000
        futures={}
        def ready(name,bev):
            if name not in ('near','wide') or name in futures:
                raise RuntimeError('invalid projection dispatch')
            futures[name]=self.pool.submit(worker,name,bev,None,valid,polarity)
        try:
            _,_,raw,rect=project(image,lens,valid,near,wide,debug,detector=detector,
                                 polarity=polarity,on_prepared=ready)
            projected=time.perf_counter()
            if set(futures)!= {'near','wide'}:raise RuntimeError('missing projected scale')
        finally:
            # Join even if GPU projection or dispatch fails after near submission.
            if futures:wait(list(futures.values()))
        results=[futures[name].result() for name in ('near','wide')]
        return results,raw,rect,(projected-start)*1000
    def close(self):
        if self.pool is not None:self.pool.shutdown(wait=True,cancel_futures=True)
