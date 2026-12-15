"""Independent read-only local dashboard. No ROS, no control socket."""
import argparse,json,os,signal,socket,subprocess,threading,time
from pathlib import Path
from http.server import BaseHTTPRequestHandler,ThreadingHTTPServer

latest={};lock=threading.Lock();quit_event=threading.Event()
def receiver(sock):
    sock.settimeout(.2)
    while not quit_event.is_set():
        try:
            raw,_=sock.recvfrom(65535)
            data=json.loads(raw)
            if data.get("kind") not in ("camera","lidar"):continue
            data["arrival"]=time.monotonic()
            with lock:latest[data["kind"]]=data
        except (TimeoutError,ValueError,OSError):continue

class Handler(BaseHTTPRequestHandler):
    def do_GET(self):
        if self.path=="/":
            data=Path(__file__).with_name("drive_monitor.html").read_bytes();typ="text/html; charset=utf-8"
        elif self.path=="/state":
            with lock:snap={k:{**v,"age_s":time.monotonic()-v["arrival"]} for k,v in latest.items()}
            data=json.dumps(snap,separators=(",",":")).encode();typ="application/json"
        else:self.send_error(404);return
        self.send_response(200);self.send_header("Content-Type",typ)
        self.send_header("Cache-Control","no-store");self.send_header("Content-Length",str(len(data)));self.end_headers()
        try:self.wfile.write(data)
        except OSError:pass
    def log_message(self,*args):pass

def main():
    p=argparse.ArgumentParser();p.add_argument("ready",type=Path);a=p.parse_args()
    udp=socket.socket(socket.AF_INET,socket.SOCK_DGRAM);udp.bind(("127.0.0.1",8766))
    server=ThreadingHTTPServer(("127.0.0.1",8765),Handler)
    child=None
    signal.signal(signal.SIGTERM,lambda *_:quit_event.set())
    signal.signal(signal.SIGINT,lambda *_:quit_event.set())
    threading.Thread(target=receiver,args=(udp,),daemon=True).start()
    threading.Thread(target=server.serve_forever,daemon=True).start()
    print("Monitor: http://127.0.0.1:8765",flush=True)
    try:
        while not quit_event.wait(.25):
            if child is None and a.ready.is_file():
                cfg=json.loads(a.ready.read_text())
                child=subprocess.Popen([cfg["receiver"]],env={**os.environ,"GZ_PARTITION":cfg["partition"]})
            if child is not None and child.poll() is not None:break
    except KeyboardInterrupt:pass
    finally:
        quit_event.set();server.shutdown();server.server_close();udp.close()
        if child is not None and child.poll() is None:
            child.terminate()
            try:child.wait(timeout=2)
            except subprocess.TimeoutExpired:child.kill();child.wait()
if __name__=="__main__":main()
