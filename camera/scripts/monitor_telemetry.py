"""Optional best-effort localhost observer. Never commands vehicle."""
import json,math,os,socket

def points(a,limit=80,xoff=0.):
    if a is None:return []
    step=max(1,(len(a)+limit-1)//limit)
    return [[round(float(x)+xoff,4),round(float(y),4)] for x,y in a[::step] if math.isfinite(x) and math.isfinite(y)]

def snapshot(seq,stamp,near,wide,yellow,v,w,state,elapsed,age,ok):
    return dict(kind="camera",sequence=int(seq),stamp_s=float(stamp)/1e9,
        near=[points(p["points_xy_m"],xoff=.1285) for p in near[:8]],
        wide=[points(p["points_xy_m"],xoff=.1285) for p in wide[:8]],
        yellow=points(yellow,300),speed_kmh=float(v)*3.6,yaw_rate=float(w),
        steering_deg=math.degrees(math.atan(.257*w/v)) if v>0 else 0.,
        state=str(state),processing_ms=float(elapsed),frame_age_ms=float(age)/1e6,
        command_accepted=bool(ok),overtake_path=None)

class MonitorTelemetry:
    def __init__(self):
        self.sock=None
        if os.getenv("TT02_MONITOR")=="1":
            try:
                self.sock=socket.socket(socket.AF_INET,socket.SOCK_DGRAM)
                self.sock.setblocking(False)
            except OSError:self.close()
    def publish(self,*args):
        if self.sock is None:return
        try:
            b=json.dumps(snapshot(*args),allow_nan=False,separators=(",",":")).encode()
            if len(b)<60000:self.sock.sendto(b,("127.0.0.1",8766))
        except (OSError,ValueError,TypeError,KeyError,OverflowError):pass
    def close(self):
        if self.sock:self.sock.close()
        self.sock=None
