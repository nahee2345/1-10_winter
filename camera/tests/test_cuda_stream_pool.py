"""CPU fake-runtime test: one stream per thread/device, not per frame."""
import sys,threading
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'scripts'))
from cuda_stream_pool import worker_stream,memory_sample
class Device:
    def __init__(self,device=0):self.id=device
    def __enter__(self):return self
    def __exit__(self,*args):pass
    def synchronize(self):pass
class Stream:
    count=0
    def __init__(self,non_blocking=False):Stream.count+=1
    def __enter__(self):return self
    def __exit__(self,*args):pass
    def synchronize(self):pass
class Runtime:
    @staticmethod
    def memGetInfo():return 100*1024**2,1024**3
class Cuda:
    Device=Device;Stream=Stream;runtime=Runtime()
class Pool:
    def __init__(self):self.total=300*1024**2
    def used_bytes(self):return 10*1024**2
    def total_bytes(self):return self.total
    def free_all_blocks(self):self.total=self.used_bytes()
class Fake:
    cuda=Cuda()
    pool=Pool()
    def get_default_memory_pool(self):return self.pool
def run():
    cp=Fake()
    def worker():
        seen=[]
        for i in range(1000):
            with worker_stream(cp,0) as s:seen.append(s)
        assert len(set(seen))==1
    worker()
    t=threading.Thread(target=worker);t.start();t.join()
    assert Stream.count==2,Stream.count
    with worker_stream(cp,1):pass
    assert Stream.count==3
    assert memory_sample(cp,True)[-1]==290*1024**2
    assert memory_sample(cp,True)[-1]==0
    print('CUDA stream reuse / cache telemetry fake-runtime PASS')
if __name__=='__main__':run()
