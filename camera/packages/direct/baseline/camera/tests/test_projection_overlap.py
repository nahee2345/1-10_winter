"""CPU-only scheduling tests: overlap, ordering, failure join and reuse."""
import sys,threading,time
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'scripts'))
from scale_pipeline import ScaleProcessor

def run():
    pool=ScaleProcessor(True);started=threading.Event();released=threading.Event();finished=threading.Event()
    def worker(name,bev,*args):
        if name=='near':
            started.set()
            assert released.wait(2)
            finished.set()
        return name,bev
    def project(image,lens,valid,near,wide,debug,detector,polarity,on_prepared=None):
        if on_prepared:
            on_prepared('near',near)
            assert started.wait(2),'near did not overlap projection'
            released.set()
            on_prepared('wide',wide)
        return near,wide,'raw','rect'
    try:
        a,raw,rect,t=pool.run_projected(project,None,None,None,1,2,False,None,'bright',worker)
        assert a==[('near',1),('wide',2)] and raw=='raw' and rect=='rect' and t>=0
        assert finished.is_set()
        started.clear();released.clear();finished.clear()
        def fail(*args,on_prepared=None,**kwargs):
            on_prepared('near',1);assert started.wait(2)
            released.set()
            raise RuntimeError('projection failed')
        try:pool.run_projected(fail,None,None,None,1,2,False,None,'bright',worker)
        except RuntimeError as e:assert str(e)=='projection failed' and finished.is_set()
        else:raise AssertionError('projection error suppressed')
        joined=threading.Event()
        def bad_worker(name,*args):
            if name=='near':raise ValueError('worker failed')
            time.sleep(.02);joined.set()
        def immediate(*args,on_prepared=None,**kwargs):
            on_prepared('near',1);on_prepared('wide',2)
            return 1,2,None,None
        try:pool.run_projected(immediate,None,None,None,1,2,False,None,'bright',bad_worker)
        except ValueError:assert joined.is_set()
        else:raise AssertionError('worker error suppressed')
        def simple(name,bev,*args):return name,bev
        assert pool.run_projected(immediate,None,None,None,1,2,False,None,'bright',simple)[0]==[('near',1),('wide',2)]
        assert pool.run_projected(project,None,None,None,1,None,False,None,'bright',simple)[0]==[('near',1)]
    finally:pool.close()
    print('overlap dispatch, join, failure and reuse PASS')
if __name__=='__main__':run()
