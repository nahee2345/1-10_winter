"""Bound CUDA stream allocation by device and worker lifetime."""
import threading
from contextlib import contextmanager

_local=threading.local()

@contextmanager
def worker_stream(cp,device):
    # Each thread owns its stream; never share one concurrently across workers.
    with cp.cuda.Device(device):
        streams=getattr(_local,'streams',None)
        if streams is None:
            streams={};_local.streams=streams
        key=(id(cp),device)
        if key not in streams:streams[key]=cp.cuda.Stream(non_blocking=True)
        stream=streams[key]
        with stream:
            yield stream
            # Host downloads already block; ensure all queued work completed
            # before callers inspect or release cached allocator blocks.
            stream.synchronize()

def memory_sample(cp,trim=False):
    pool=cp.get_default_memory_pool()
    free,total=cp.cuda.runtime.memGetInfo()
    used=pool.used_bytes();cached=pool.total_bytes()
    released=0
    if trim and cached>used and (free<512*1024**2 or cached-used>256*1024**2):
        cp.cuda.Device().synchronize()
        pool.free_all_blocks()
        released=max(0,cached-pool.total_bytes())
        free,total=cp.cuda.runtime.memGetInfo()
        used=pool.used_bytes();cached=pool.total_bytes()
    return free,total,used,cached,released
