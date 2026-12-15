"""Read-only telemetry contract, no simulation claim."""
import sys,json
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/"scripts"))
from monitor_telemetry import snapshot,MonitorTelemetry
p={"points_xy_m":[[.3,.45],[1.,.45],[2.,.45]]}
s=snapshot(1,1000000000,[p],[p],[[.4,.5]],2.,.2,"TRACKING",15.,20000000,True)
assert s["near"][0][0]==[.4285,.45] and s["yellow"]==[[.4,.5]]
assert s["speed_kmh"]==7.2 and s["overtake_path"] is None
assert s["stamp_s"]==1 and s["command_accepted"]
json.dumps(s,allow_nan=False)
print("Monitor telemetry coordinates and explicit missing overtaking planner PASS")
