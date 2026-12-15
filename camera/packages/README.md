# Camera dual-transport GPU packages

Shared camera pipeline from Stage76, same pinned TT-02 and variable 100 m map, same 1920x1200 RGB camera at simulation update_rate=60. Both packages use Stage75 and the existing experimental 15 km/h ceiling (not a requirement to maintain 15 km/h). Two laps, identical timing guard. Camera only, not LiDAR or physical Jetson.

- direct: standalone Gazebo Harmonic transport and native drive plugin, no ROS setup or ROS image build. Requires standalone Harmonic development libraries, CMake, C++ compiler, CUDA Python environment (CuPy, NumPy, SciPy, OpenCV and existing camera dependencies).
- ros2: Jazzy, ros_gz_bridge, native ROS image subscriber, ROS command guard. Requires ROS 2 Jazzy and corresponding development libraries, plus the same CUDA Python environment compatible with rclpy.
- Use a new clean shell for direct; if .bashrc sources ROS, use bash --noprofile --norc and activate CUDA venv manually.

From repository root:
```bash
bash camera/packages/direct/run.sh normal
bash camera/packages/ros2/run.sh normal
# all four lighting variants
bash camera/packages/direct/run.sh all
bash camera/packages/ros2/run.sh all
```
Use TT02_GUI=0 for headless tests. Each run writes a unique gpu_results directory. Do not run both at once for FPS comparison. Result transport_60in50out.json uses strict receiver input >=60 FPS (sequence delta / receiver arrival interval estimated from monotonic read time minus frame age) and moving accepted output >=50 FPS wall-clock, not simulation time. ROS uses audited guard-accepted output, direct uses native bridge accepted output (not motor feedback). Receiver sequence counts exclude invalid frames; nominal 60 simulation FPS is not a wall-clock guarantee. Geometry/lap checks must also pass. A measured 59.99 is FAIL; no tolerance is applied. CPU CI checks code only, no GPU or full Gazebo result claimed.

```bash
python3 camera/packages/test_transport.py
```
