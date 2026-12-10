# Camera V9.1 — initial sensor fixture
Status: configuration only; no runtime PASS. Baseline verification SHA 678b330ed9d715aa860833f5f769270d1fed6921.
Hardware selected: e-con e-CAM25_CUONX with supplied M12 lens, AR0234 color global shutter, 1920x1200 at 60 fps.
Source: https://www.e-consystems.com/nvidia-cameras/jetson-orin-nx-cameras/full-hd-ar0234-global-shutter-camera.asp
The manufacturer lists HFOV 104.6 deg and VFOV 61.6 deg. These cannot both be represented by a square-pixel rectilinear camera at 1920:1200: HFOV implies VFOV about 78 deg. Initial Gazebo fixture uses HFOV only; it is NOT a calibrated equivalent of the real lens. Obtain per-mode intrinsics and distortion before equivalence claims. Driver/JetPack and carrier-board compatibility are unresolved.
Mount: initial optical center 0.280 m above ground, 35 deg downward, centered laterally; final installation must fit 0.300 m overall height and measure self-occlusion. No vehicle integration in this fixture.
Run from repository root: gz sim -r camera/worlds/camera_fixture.sdf
Inspect: gz topic -l; gz topic -i -t /camera/image_raw
The fixture is static and tests rendering only. ROS bridge, actual camera processing, motion and vehicle tests are subsequent work.
V9.1 scope: bottom-first directional tracking, color polarity (black/white floor), adaptive illumination, geometric stripe validation, near/wide BEV, 2D spline, lane graph with merge/split anywhere including S-curves, multi-hypothesis restoration from adjacent stripes and yellow edges, uncertainty and stale handling, no ground-truth input. Planner owns maneuvers and drive.
Official 2026 track dimensions: lane width 0.450 m, center stripe 0.030 m, yellow boundary 0.050 m. Inner radius 0.500 m is user-provided historical test condition, not an official limit. Protected verification documents remain unchanged; discrepancies require verification-team review.

## Distorted camera fixture
Default world now emits /camera/sim_ideal, never the perception raw topic.
Run Gazebo, then in sourced ROS Jazzy terminals:
    ros2 run ros_gz_bridge parameter_bridge '/camera/sim_ideal@sensor_msgs/msg/Image[gz.msgs.Image'
    python3 camera/scripts/lens_ros_node.py --ros-args -p profile:=nominal
Outputs: /camera/image_raw (distorted), /camera/image_rect, /camera/rect_valid_mask, /camera/camera_info (raw calibration). Do not rectify twice. Mask pixels below 255 are not fully supported. The ideal topic is simulation plumbing only; never subscribe to it for lane perception.
Profiles are synthetic Brown-Conrady coefficients, not measured e-CAM25 values. Native SDF distortion experiment: gz sim -r camera/worlds/camera_native_distortion.sdf ; topic /camera/native_distorted. Do not combine native distortion with software injection. Renderer mapping and FOV need independent validation before using native frames for perception.
Offline test: python3 camera/tests/test_lens.py (requires OpenCV and NumPy). This tests numerical round-trip, not Gazebo or actual lens calibration. ROS runtime dependencies: rclpy, sensor_msgs, cv_bridge, ros_gz_bridge. No vehicle model changed.

## Independent synthetic image calibration
Run python3 camera/tests/test_synthetic_calibration.py. Local OpenCV 4.13.0 execution of the calibration calculation: 30 training and 8 holdout checkerboard images, RMS 0.3802/0.3824 pixels. Coverage spans 66.6% width and 65.0% height, so peripheral accuracy is NOT certified. Holdout board pose is estimated using solvePnP; reprojection is not absolute metric ground-plane accuracy. k3 fixed at zero for synthetic baseline. For raw captured checkerboard PNGs in train/ and holdout/ directories run python3 camera/scripts/calibrate.py DATA_DIR OUTPUT.json. Real lens calibration must be independent and use measured board and diverse poses. Gazebo capture, edge coverage, BEV metric accuracy and hardware are NOT RUN.
To use the estimated calibration rather than injection parameters for rectification (nominal profile only):
    python3 camera/scripts/lens_ros_node.py --ros-args -p profile:=nominal -p estimated_calibration:=camera/config/calibration_nominal_synthetic.json
The default without this argument is an oracle-coefficient control experiment, not independent calibration. Do not feed ideal images into perception. Do not use the nominal estimate for other profiles or hardware.

## IDEAL-first development (supersedes earlier launch instructions)
Use only one image publisher node at a time. Start the existing camera_fixture.sdf and bridge /camera/sim_ideal as above. Then run:
    python3 camera/scripts/camera_fixture_node.py --ros-args -p mode:=IDEAL
For nominal calibrated comparison:
    python3 camera/scripts/camera_fixture_node.py --ros-args -p mode:=CALIBRATED -p estimated_calibration:=camera/config/calibration_nominal_synthetic.json
DISTORTED mode publishes raw diagnostics only; no metric BEV from unrectified images. REAL is reserved, not implemented. Existing lens files are preserved. BEV uses fixed planar fixture geometry, camera ground projection origin (not rear axle), x forward/y left; near 1m x +/-0.8m at 2.5mm/pixel, wide 3m x +/-1.5m at 5mm/pixel. Unknown pixels have separate validity masks and must not be classified as free. Fixed pose only; no IMU/TF integration or actual vehicle yet. Wide frame target ~30Hz, near every received frame; actual rate not verified. Test: python3 camera/tests/test_ground_bev.py. No runtime results asserted. Prior calibration report requires reproducibility verification before acceptance.

## Stage 5: illumination-adaptive stripe proposals
IDEAL remains default. Set -p floor_polarity:=bright for black floor/white stripe or dark for white floor/black stripe. Automatic polarity classification is not implemented. Local normalized luminance contrast and HSV/Lab neutral/yellow masks feed metric component length/thickness checks. Raw and filtered candidates and timestamped quality diagnostics publish under /camera/debug/. These are stripe proposals, not confirmed lanes; connected bright objects and reflections can still pass, and junctions may fragment. No lane ID, no central-bottom continuity tracking, no LiDAR mask or safety decision yet. Invalid BEV pixels are excluded. No automatic exposure control or physical illumination model yet. Test: python3 camera/tests/test_stripe_detector.py. Synthetic tests and Gazebo runtime are NOT RUN at commit creation. Python prototype; target rates require measurement and eventual optimization.

## Stage 6: frame-local directional tracking
Anchors originate within 0.18 m of the nearest visible row per column; candidates sorted by absolute lateral offset, not asserted as ego lane. Rotating local windows of 40/25/15 mm follow metric 2D paths, check actual pixel support and avoid revisiting. Unanchored components are separately reported, never confirmed. Output /camera/debug/path_candidates (JSON, frame-local) and near/wide path overlays. No persistent IDs, true branch traversal, temporal seed, gap bridging, raw-image side search or final lane confirmation yet; lateral BEV tracking is implemented. Near/wide association and rear-axle transform remain pending. No safety or drive output. Test: python3 camera/tests/test_directional_tracker.py. Runtime and synthetic tests NOT RUN at commit creation. All thresholds provisional.

## Stage 7: metric parametric curve geometry
SciPy CubicSpline on arc-distance knots (nominal 60 mm), sampling <=5 mm in input parameter, no extrapolation. Reject fits outside stripe mask or valid support. Report signed curvature, heading, arc length, curvature derivative, minimum radius, ideal equivalent steering atan(0.257*k), and diagnostic limit ±28 deg. Endpoint 60 mm excluded from peak summary; not a safe feasibility certificate. Camera-ground origin is not rear axle; actual wheel limits, footprint, uncertainty and dynamics remain unresolved. Output /camera/debug/curve_geometry, independent frame-local near/wide candidates. No persistent lane IDs or merge/split yet. Install python3-scipy on Ubuntu; test python3 camera/tests/test_curve_geometry.py. Synthetic test and runtime NOT RUN at commit creation. Fixed values from protected vehicle spec not modified. 
