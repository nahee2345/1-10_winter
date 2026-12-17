"""Local camera-only monitoring server. Encoding runs outside control process."""
import argparse,base64,json,signal,threading,time,sys,traceback
from pathlib import Path
from http.server import BaseHTTPRequestHandler,ThreadingHTTPServer
import cv2,numpy as np
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/"scripts"))
from camera_monitor_io import CameraReader
lock=threading.Lock();stop=threading.Event();worker_ready=threading.Event();latest=None;latest_original=None;worker_error=None;instance_id=''
COLORS={"current_match":(120,230,100),"left":(240,170,70),"right":(200,110,240),"unknown":(220,220,220)}
def overlay(img,white,yellow,paths,selected,res,k):
    a=img.copy()
    a[white>0]=(235,235,235);a[yellow>0]=(0,215,255)
    h,w=a.shape[:2]
    def draw(p,color,width):
        if len(p)<2:return
        q=np.array(p);xy=np.column_stack((w/2-q[:,1]/res-.5,h-.5-(q[:,0]-.1285)/res))
        xy=np.clip(xy,-10000,10000).astype(np.int32)
        cv2.polylines(a,[xy],False,color,width,cv2.LINE_AA)
    for p in paths:draw(p["points"],COLORS[p["role"]],2)
    draw(selected,(75,245,100),5)
    if k is not None:
        s=np.linspace(0,.8,33);x=s if abs(k)<1e-8 else np.sin(k*s)/k
        y=np.zeros_like(s) if abs(k)<1e-8 else (1-np.cos(k*s))/k
        draw(np.column_stack((x,y)).tolist(),(0,165,255),3)
    return a
def jpeg(img,width,quality=78):
    if img.shape[1]>width:img=cv2.resize(img,(width,round(img.shape[0]*width/img.shape[1])),interpolation=cv2.INTER_AREA)
    ok,buf=cv2.imencode(".jpg",img,[cv2.IMWRITE_JPEG_QUALITY,quality])
    if not ok:raise ValueError("JPEG encoding failed")
    return base64.b64encode(buf).decode("ascii")
def worker(path,max_fps):
    global latest,latest_original,worker_error
    reader=CameraReader(path);cv2.setNumThreads(1)
    with lock:worker_error=None;worker_ready.set()
    try:
        while not stop.is_set():
            started=time.monotonic();item=reader.read()
            if item is None:stop.wait(.004);continue
            m,im=item;images={"original":jpeg(im["original"],960)}
            # Publish original independently before optional overlays.
            original_payload=json.dumps(dict(sequence=m["sequence"],wall=m["wall"],images={"original":images["original"]}),separators=(",",":")).encode()
            with lock:latest_original=(original_payload,m["wall"])
            for name,res in (("near",.0025),("wide",.005)):
                if name not in im:continue
                try:
                    images[name]=jpeg(im[name],700)
                    images[name+"_paths"]=jpeg(overlay(im[name],im[name+"_white"],im[name+"_yellow"],m[name],m["selected_"+name],res,m["command_k"]),700)
                except Exception:traceback.print_exc()
            m["images"]=images;m["encoded_wall"]=time.monotonic()
            payload=json.dumps(m,separators=(",",":"),allow_nan=False).encode()
            with lock:latest=(payload,m["wall"])
            stop.wait(max(0.,1/max_fps-(time.monotonic()-started)))
    finally:
        worker_ready.clear();reader.close()
def supervise(path,fps):
    global worker_error
    while not stop.is_set():
        try:worker(path,fps)
        except Exception as exc:
            with lock:worker_error=str(exc)
            traceback.print_exc()
            stop.wait(.5)
        else:break
class Handler(BaseHTTPRequestHandler):
    def do_GET(self):
        if self.path=="/":
            data=Path(__file__).with_name("camera_monitor.html").read_bytes();typ="text/html; charset=utf-8"
        elif self.path=="/health":
            with lock:
                err=worker_error;ready=worker_ready.is_set()
                has_frame=latest is not None and time.monotonic()-latest[1]<.75
            data=json.dumps(dict(server="ok",worker_ready=ready,worker_error=err,frame_ready=has_frame,instance=instance_id)).encode();typ="application/json"
            status=200 if ready and err is None else 503
        elif self.path=="/original":
            with lock:value=latest_original
            data=value[0] if value and time.monotonic()-value[1]<.75 else b"{}";typ="application/json"
        elif self.path=="/frame":
            with lock:value=latest
            data=value[0] if value and time.monotonic()-value[1]<.75 else b"{}";typ="application/json"
        else:self.send_error(404);return
        self.send_response(status if self.path=="/health" else 200);self.send_header("Content-Type",typ);self.send_header("Cache-Control","no-store")
        self.send_header("Content-Length",str(len(data)));self.end_headers()
        try:self.wfile.write(data)
        except OSError:pass
    def log_message(self,*args):pass
def main():
    global instance_id
    p=argparse.ArgumentParser();p.add_argument("file");p.add_argument("--fps",type=int,default=60);p.add_argument("--port",type=int,default=8765);p.add_argument("--instance",default='');a=p.parse_args()
    if not 0<=a.port<=65535:p.error("port must be 0..65535")
    instance_id=a.instance
    if not 1<=a.fps<=60:p.error("fps must be 1..60")
    server=ThreadingHTTPServer(("127.0.0.1",a.port),Handler);server.timeout=.2
    signal.signal(signal.SIGTERM,lambda *_:stop.set());signal.signal(signal.SIGINT,lambda *_:stop.set())
    t=threading.Thread(target=supervise,args=(a.file,a.fps),daemon=True);t.start()
    print(f"Camera monitor: http://127.0.0.1:{server.server_port}",flush=True)
    try:
        while not stop.is_set():server.handle_request()
    finally:stop.set();server.server_close();t.join(timeout=2)
if __name__=="__main__":main()
