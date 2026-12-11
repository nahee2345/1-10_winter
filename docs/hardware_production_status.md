# Single TT-02 hardware production scope

- One vehicle only; no fleet generation.
- Retain the baseline model for regression.
- Use independent wheel rotation and compliant front/rear torque coupling; detailed gear meshes and exact mechanical differential constraints are not required.
- Physical pose is evaluation-only, never autonomy or drivetrain feedback.
- Encoder odometry may differ from physical motion due to slip. Record synchronized position and heading errors; the provisional diagnostic review band is 0.10 m + 20% of travelled distance (not official acceptance). Do not hide excessive errors or weaken other criteria.
- D456 scanning and real component measurement follow Gazebo production; no claim of measured geometry or motor parameters.
- Current completion requires actual physics drive, sensor bridge, and integrated endurance evidence; source registration is not a runtime pass.

## Last observed completed baseline evidence

Run 48688780450: left/right/dynamics/compliant/wishbone/endurance succeeded; legacy torque motion failed. Stage1 run 48688780442 and baseline ROS run 48688780501 succeeded. Combined legacy torque candidate run 48690420402 failed by timeout. The new physics-step controller and encoder-only odometry require their own successful runtime evidence.
