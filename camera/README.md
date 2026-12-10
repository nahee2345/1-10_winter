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
