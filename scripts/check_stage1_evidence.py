#!/usr/bin/env python3
"""Evidence completeness only; never an independent physical PASS."""
import json,re,math
from pathlib import Path
root=Path("results/topics")
def read(name):
    p=root/(name+".log")
    return p.read_text(errors="replace") if p.exists() else ""
stats=read("_world_bench_stats")
times=[]
for block in re.findall(r"sim_time\s*\{([^}]*)\}",stats):
    sec=re.search(r"\bsec:\s*(-?\d+)",block)
    nano=re.search(r"\bnsec:\s*(\d+)",block)
    times.append((int(sec.group(1)) if sec else 0)+(int(nano.group(1)) if nano else 0)*1e-9)
duration=max(times)-min(times) if times else 0
errors=[]
if duration<10: errors.append("simulation time coverage below 10s")
if any(b<a for a,b in zip(times,times[1:])): errors.append("simulation time reversed")
pose=read("_world_bench_pose_info")
if "tt02_bumperless" not in pose or "position" not in pose: errors.append("missing model pose")
joint=read("_evaluation_joints")
for axle in ("front","rear"):
    for side in ("left","right"):
        if axle+"_"+side+"_spin" not in joint: errors.append("missing wheel joint "+axle+"_"+side)
for side in ("left","right"):
    if "front_"+side+"_steer" not in joint: errors.append("missing steering joint "+side)
odom=read("_evaluation_odometry")
if "twist" not in odom: errors.append("missing odometry twist")
for axle in ("front","rear"):
    for side in ("left","right"):
        name="_evaluation_contact_"+axle+"_"+side+"_wheel_tire_collision"
        if "collision" not in read(name): errors.append("missing tire contact "+name)
contacts=list(root.glob("_evaluation_contact_base_link_*.log"))
if not contacts: errors.append("missing chassis contact streams")
# Empty contact streams may mean no contact or sensor failure; never infer a pass.
for p in contacts:
    if not p.read_text(errors="replace").strip(): errors.append("unconfirmed contact stream "+p.name)
for p in root.glob("*.log"):
    if re.search(r"\b(?:nan|inf)\b",p.read_text(errors="replace"),re.I): errors.append("nonfinite token "+p.name)
report={"sim_duration_s":duration,"clock_samples":len(times),"contact_streams":[p.name for p in root.glob("_evaluation_contact_*.log")],"errors":errors,"scope":"evidence completeness only; pose stability, actual contact forces, interference and render review outstanding"}
Path("results/evidence_summary.json").write_text(json.dumps(report,indent=2))
print(json.dumps(report,indent=2))
raise SystemExit(bool(errors))
