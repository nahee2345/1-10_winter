"""Optional camera-only observer: nonblocking mmap snapshot, no actuator interface."""
import os,fcntl,mmap,json,struct,time,math
from collections import deque
import numpy as np

CAPACITY=16*1024*1024
HEADER=struct.Struct("<II")
def finite(v):
    return float(v) if v is not None and math.isfinite(v) else None

def path_xy(p):
    if p is None:return []
    a=np.asarray(p,float)
    if a.ndim!=2 or a.shape[1]!=2 or not np.isfinite(a).all():return []
    return (a+[.1285,0.]).tolist()

def classify(paths,selected):
    # Relative to an actually selected stripe; ambiguous geometry stays unknown.
    out=[]
    a=np.asarray(selected,float)
    for p in paths:
        b=np.asarray(p,float);role="unknown"
        if len(a)>=2 and len(b)>=2 and np.all(np.diff(a[:,0])>0) and np.all(np.diff(b[:,0])>0):
            lo=max(a[0,0],b[0,0]);hi=min(a[-1,0],b[-1,0],lo+.65)
            if hi-lo>=.18:
                x=np.linspace(lo,hi,9);d=np.interp(x,b[:,0],b[:,1])-np.interp(x,a[:,0],a[:,1])
                if np.max(np.abs(d))<=.035:role="current_match"
                elif np.min(d)>.24 and np.max(d)<.70:role="left"
                elif np.max(d)<-.24 and np.min(d)>-.70:role="right"
        out.append(dict(points=p,role=role))
    return out

class CameraPublisher:
    def __init__(self):
        self.fd=None;self.mm=None;self.enabled=False;self.history=deque();self.sent=0;self.skipped=0
        name=os.getenv("TT02_CAMERA_MONITOR_FILE")
        if not name:return
        try:
            self.fd=os.open(name,os.O_RDWR)
            self.mm=mmap.mmap(self.fd,CAPACITY)
            self.enabled=True
        except (OSError,ValueError):self.close()
    def publish(self,seq,stamp,im,scales,c,v,w,state,elapsed,age,ok,guard,branch,bad,*,camera_state=None,camera_speed=None,lidar_reason=None):
        # Never wait for the observer; never encode or resize on control thread.
        now=time.monotonic()
        self.history.append((now,int(seq),bool(ok and v>0 and state in ("TRACKING","RECOVERING_WIDE"))))
        while len(self.history)>1 and self.history[0][0]<now-1:self.history.popleft()
        try:fcntl.flock(self.fd,fcntl.LOCK_EX|fcntl.LOCK_NB)
        except OSError:self.skipped+=1;return
        try:
            arrays=[("original",im)]
            views={}
            for q in scales:
                name=q["scale"]
                arrays.extend([(name,q["im"]),(name+"_white",q["result"]["center"]),(name+"_yellow",q["result"]["yellow"])])
                views[name]=[path_xy(p["points_xy_m"]) for p in q["paths"]["paths"]]
            active=bool(ok and v>0 and state in ("TRACKING","RECOVERING_WIDE"))
            selected=bool((camera_state or state) in ("TRACKING","RECOVERING_WIDE") and (camera_speed if camera_speed is not None else v)>0 and state not in ("STALE_FRAME","COMMAND_REJECTED"))
            n=path_xy(getattr(c,"monitor_near",None)) if selected else []
            f=path_xy(getattr(c,"monitor_wide",None)) if selected else []
            span=now-self.history[0][0]
            meta=dict(sequence=int(seq),stamp_ns=int(stamp),wall=now,active=active,
                near=classify(views.get("near",[]),n or f),wide=classify(views.get("wide",[]),f or n),
                selected_near=n,selected_wide=f,command_k=float(w/v) if active else None,
                target_kmh=float(v)*3.6,steering_deg=math.degrees(math.atan(.257*w/v)) if active else 0.,
                state=str(state),camera_state=str(camera_state or state),camera_target_kmh=finite(camera_speed*3.6 if camera_speed is not None else v*3.6),lidar_reason=lidar_reason,mode=str(getattr(c,"mode","")),reason=str(getattr(c,"mode_reason","")),
                branch_reason=getattr(branch,"reason",None),reseed_reason=getattr(branch,"reseed_reason",None),
                fit_offset_m=finite(getattr(c,"offset",None)),fit_heading_rad=finite(getattr(c,"heading",None)),
                preview_m=finite(getattr(c,"preview_m",None)),lookahead_m=finite(getattr(c,"lookahead_m",None)),
                speed_limit_kmh=finite(getattr(c,"speed_limit_mps",0.)*3.6),
                yellow_clearance_m=finite(getattr(guard,"clearance",None)),yellow_reason=getattr(guard,"reason",None),
                processing_ms=float(elapsed),frame_age_ms=float(age)/1e6,accepted=bool(ok),invalid_received=int(bad),
                input_fps=(int(seq)-self.history[0][1])/span if span>.2 else None,
                control_fps=sum(x[2] for x in list(self.history)[1:])/span if span>.2 else None,
                monitor_skipped=self.skipped, lidar=None,
                overtake_path=getattr(c,'trial_overtake_path',None).tolist() if getattr(c,'trial_overtake_path',None) is not None else None,
                overtake_reason=getattr(c,'trial_overtake_reason',None))
            packed=[];offset=0
            for name,img in arrays:
                a=np.ascontiguousarray(img,dtype=np.uint8)
                packed.append((name,a));meta.setdefault("images",{})[name]=dict(shape=list(a.shape),offset=offset,nbytes=a.nbytes)
                offset+=a.nbytes
            data=json.dumps(meta,allow_nan=False,separators=(",",":")).encode()
            if HEADER.size+len(data)+offset>CAPACITY:self.skipped+=1;return
            self.mm[:HEADER.size]=HEADER.pack(0,0)
            pos=HEADER.size+len(data)
            self.mm[HEADER.size:pos]=data
            for _,a in packed:
                self.mm[pos:pos+a.nbytes]=memoryview(a).cast("B");pos+=a.nbytes
            self.mm[:HEADER.size]=HEADER.pack(len(data),offset);self.sent+=1
        except (OSError,ValueError,TypeError,KeyError,AttributeError,OverflowError):self.skipped+=1
        finally:fcntl.flock(self.fd,fcntl.LOCK_UN)
    def close(self):
        self.enabled=False
        if self.mm is not None:self.mm.close();self.mm=None
        if self.fd is not None:os.close(self.fd);self.fd=None

class CameraReader:
    def __init__(self,name):
        self.fd=os.open(name,os.O_RDONLY);self.mm=mmap.mmap(self.fd,CAPACITY,access=mmap.ACCESS_READ)
        self.last=None
    def read(self):
        try:fcntl.flock(self.fd,fcntl.LOCK_SH|fcntl.LOCK_NB)
        except OSError:return None
        try:
            n,size=HEADER.unpack(self.mm[:HEADER.size])
            if not n or HEADER.size+n+size>CAPACITY:return None
            meta=json.loads(self.mm[HEADER.size:HEADER.size+n])
            if meta["sequence"]==self.last and meta["wall"]==getattr(self,"last_wall",None):return None
            start=HEADER.size+n;raw=self.mm[start:start+size]
            self.last=meta["sequence"];self.last_wall=meta["wall"]
        finally:fcntl.flock(self.fd,fcntl.LOCK_UN)
        imgs={k:np.frombuffer(raw,dtype=np.uint8,count=v["nbytes"],offset=v["offset"]).reshape(v["shape"]) for k,v in meta["images"].items()}
        return meta,imgs
    def close(self):self.mm.close();os.close(self.fd)
