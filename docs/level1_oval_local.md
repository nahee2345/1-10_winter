# Level 1 — 3-lane oval, local Gazebo

Source: user-provided 2026 자율주행 1.10.pdf, 제10조 및 그림1 (pp.6–7), 제11조.
One driving lane 450 mm, three lanes 1350 mm exclusive of boundary markings. Three solid white centerlines 30 mm thick, yellow outer and inner boundaries 50 mm thick OUTSIDE the 1350 mm road per Fig.1; total marked width 1450 mm. Centerline separation 450 mm. Black floor. No lane-divider interpretation, no extra start markings.

Level1 design selections (not specified by PDF): two 4 m straights, two tangent semicircles, central lane radius 1.0 m, inner 0.55 m, outer 1.45 m, flat 12 x 8 m floor, centerline lap 14.283 m. PDF specifies curvature sufficient at approx 3 km/h, not a numeric radius; actual speed suitability needs testing. PNG is deterministic 2400x1600 at 5 mm/texel, visual only (single flat ground collision). Single TT-02 at bottom straight center heading +X, no obstacles.

Ubuntu 24.04 / ROS2 Jazzy / Gazebo Harmonic. With existing ROS Gazebo installation and development vendors:
```bash
sudo apt install ros-jazzy-ros-gz ros-jazzy-tf2-ros ros-jazzy-gz-sim-vendor ros-jazzy-gz-plugin-vendor ros-jazzy-gz-transport-vendor ros-jazzy-gz-msgs-vendor cmake g++
bash scripts/run_level1_oval.sh
```
Default fixed-arm torque-driven 3kg model (known prior geometry/load baseline). Experimental wishbone is intentionally NOT the default: unresolved 10.57 mm closed-loop anchor error at 3a922d8; `bash scripts/run_level1_oval.sh wishbone` is for debugging only. `native` is native Ackermann baseline. No suspension solution implied by track addition. Local GPU used normally (no forced software rendering).

In a second terminal:
```bash
source /opt/ros/jazzy/setup.bash
ros2 topic list
ros2 topic hz /hardware/camera/image
ros2 topic pub -r 10 /hardware/cmd_vel geometry_msgs/msg/Twist '{linear: {x: 0.3}, angular: {z: 0.0}}'
```
Ctrl-C then publish a stop command. `angular.z` is yaw rate, not steering angle. Camera algorithm must close the loop for a full lap; straight command alone will leave the course. No fabricated lap PASS. Existing sensor/drive topics unchanged. CI checks PNG straight cross-section, SDF, actual Gazebo camera color pixels and LiDAR receipt only; not autonomous lap or 60 FPS.
