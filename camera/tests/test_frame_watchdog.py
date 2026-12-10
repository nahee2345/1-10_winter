import sys
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/"scripts"))
from frame_watchdog import FrameWatchdog
M=1_000_000
def run():
    w=FrameWatchdog()
    assert w.poll(1000*M,0)=="WAITING_IMAGE"
    assert w.begin(990*M,1000*M,0) is None
    assert w.finish(990*M,1010*M,10*M) is None
    assert w.report(1010*M,10*M)["valid_until_ns"]==1140*M
    assert w.begin(990*M,1011*M,11*M)=="DUPLICATE_IMAGE"
    assert w.report(1011*M,11*M)["stamp_ns"] is None
    assert w.begin(989*M,1012*M,12*M)=="OUT_OF_ORDER_IMAGE"
    assert w.begin(1020*M,1012*M,12*M)=="FUTURE_IMAGE"
    assert w.begin(800*M,1012*M,12*M)=="STALE_IMAGE"
    assert w.begin(1020*M,1020*M,20*M) is None
    assert w.finish(1020*M,1180*M,180*M)=="STALE_IMAGE"
    assert w.begin(1181*M,1181*M,181*M) is None
    assert w.finish(1181*M,1181*M,340*M)=="PROCESSING_TIMEOUT"
    assert w.begin(1190*M,1190*M,341*M) is None
    assert w.finish(1190*M,1195*M,346*M) is None
    assert w.poll(1195*M,492*M)=="IMAGE_TIMEOUT" # paused ROS clock
    assert w.begin(10*M,10*M,500*M)=="CLOCK_RESET"
    assert w.begin(20*M,20*M,510*M) is None
    assert w.finish(20*M,25*M,515*M) is None
    assert w.poll(171*M,520*M)=="STALE_IMAGE"
    assert w.report(171*M,520*M)["valid_until_ns"] is None
    assert w.begin(0,172*M,521*M)=="CLOCK_OR_STAMP_UNAVAILABLE"
    print("watchdog startup, delay, duplicates, out-of-order, future, deadline, paused clock and reset checks passed")
if __name__=="__main__":run()
