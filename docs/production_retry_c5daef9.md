# c5daef9 follow-up

Run 48743048317: physics short and endurance, Stage1 and both ROS bridge jobs succeeded. Legacy CLI torque/full both failed after encoder reception timed out three times. The prior CLI prototype and its historical failures remain intact; revised torque/full candidates use the physics-step motor controller in a separate direct-duty mode, not velocity tracking. Duty 0.35 for 8 s, original displacement and chassis height criteria retained; independent four-wheel rotation and speed sanity checks added. No production cmd_vel subscription in direct-duty test worlds. No change to geometry, friction or existing acceptance thresholds.

Short path 6.7825 m, final position error 0.2407 m, final heading error 2.5635 deg. Endurance path 52.3180 m, final position error 1.7162 m, final heading error 162.096 deg. Position diagnostic within provisional band; heading requires further sensor-based investigation. New direct-duty trials remain unverified.
