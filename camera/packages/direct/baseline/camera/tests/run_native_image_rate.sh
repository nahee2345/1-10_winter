#!/usr/bin/env bash
set -euo pipefail
mkdir -p evidence/native
out="$(realpath evidence/native)"
export GZ_PARTITION="camera-native-ci-$$"
export LIBGL_ALWAYS_SOFTWARE=1
export LP_NUM_THREADS=2
g++ -std=c++17 -O2 camera/tests/native_image_rate.cc -o "$out/native_rate" $(pkg-config --cflags --libs gz-transport13 gz-msgs10) -pthread
setsid xvfb-run -a -s '-screen 0 1280x1024x24' gz sim -s -r camera/worlds/camera_fixture.sdf > "$out/gazebo.log" 2>&1 &
sim=$!
trap 'kill -- "-$sim" 2>/dev/null || true; wait "$sim" || true' EXIT
rc=0
timeout 50s "$out/native_rate" > "$out/samples.csv" || rc=$?
echo "$rc" > "$out/exit.txt"
python3 - "$out/samples.csv" <<'PY'
import csv,sys,json
from pathlib import Path
p=Path(sys.argv[1]);a=list(csv.DictReader(p.open()))
s=[int(x['stamp_ns']) for x in a];w=[float(x['wall_s']) for x in a]
report=dict(samples=len(a),wall_span_s=w[-1]-w[0] if len(w)>1 else None,
            sim_span_s=(s[-1]-s[0])/1e9 if len(s)>1 else None)
if len(a)>1 and report['wall_span_s']>0 and report['sim_span_s']>0:
    report.update(wall_fps=(len(a)-1)/report['wall_span_s'],sim_fps=(len(a)-1)/report['sim_span_s'],real_time_factor=report['sim_span_s']/report['wall_span_s'])
p.with_name('summary.json').write_text(json.dumps(report,indent=2))
print(json.dumps(report,indent=2))
PY
exit "$rc"
