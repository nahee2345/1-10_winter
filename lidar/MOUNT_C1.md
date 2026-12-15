# C1 mounting candidate (not fabrication release)
Source: SLAMTEC C1 datasheet v1.0 pp.15,18; https://www.slamtec.com/en/c1/spec
- Rear axle origin, X forward: X=225 mm, Y=0 mm; front axle X=257 mm.
- Nominal ground height: base 75.0 mm, laser 104.8 mm, top 116.3 mm. Initial spawn is 2 mm higher; actual ground height depends on settling.
- Sensor 55.6 x 55.6 x 41.3 mm, 110 g typical, four M2.5 holes on 43 mm square, maximum screw insertion 4 mm.
- 64 x 64 x 3 mm plate, rear side wings; support anchors relative to sensor center (-20,+/-57), (+25,+/-12) mm. These are design coordinates, NOT measured TT-02 screw positions. OpenSCAD plate is a draft; no drilled chassis, bolt length or structural qualification.
- At 104.8 mm scan height, rear support height 13.5 mm and front 10.5 mm from nominal modeled foot surfaces to plate underside. Measure actual mounting plane.
- C1 mass budget: 110 g + estimated 40 g bracket + 50 g installation reserve; original 3 kg target unchanged.
- 100..120 mm supported by this simplified bracket; lower scan planes would require redesign to clear servo/gearbox. Bare chassis height is under the scan plane; cannot assume bare vehicles are detected.
- GPU lidar samples 500 at 10 Hz, range 0.05..12 m ideal. Real C1 black 10% reflectivity range up to 6 m. Optical housing is a simplified open-band envelope; reflectivity, scan motion distortion and noise not validated.
- The existing Jetson proxy (X 95..195 mm, Y -65..15 mm, Z 52.5..97.5 mm relative rear axle) intersects all supported horizontal scan planes. A simple 2D rectangle predicts approximately 91.8 degrees of rear-side azimuth obstruction assuming an opaque box. This is not a measured blind zone. Camera post may add occlusion. Relocate or lower payload / redesign support before claiming 360-degree coverage. Do not treat missing returns as free space.

## Generate and inspect
```bash
git fetch origin
git switch --track origin/production/lidar-c1 # first checkout only
python3 scripts/generate_model.py --mass 3kg --lidar-scan-height-mm 104.8 --lidar-occluders
export GZ_SIM_RESOURCE_PATH="$PWD/models:${GZ_SIM_RESOURCE_PATH:-}"
gz sim worlds/bench.sdf
# separate terminal, after pressing Play:
gz topic -e -t /lidar/c1/scan
```
Use --lidar-occluders to show tentative battery, Jetson, power and camera/post visual outlines. They are not physical collision models. Omit it for the simplified chassis/sensor view. Use worlds/render_bench.sdf for static display; scan is disabled there.
```bash
python3 lidar/test_c1_mount.py
```
Static checks are not a Gazebo runtime PASS. Run with real lidar and full installed equipment, measure the scan mask and blind regions, verify dynamic steering, vibration, mounting clearance and target detection before fabrication or driving.
