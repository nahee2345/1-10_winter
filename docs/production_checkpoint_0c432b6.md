# Production verification checkpoint — 0c432b6

All 13 CI jobs succeeded at 0c432b66e6a6b9cb7a6f4b372238f3d7a7874abb:
- Hardware integration 10/10: https://github.com/nahee2345/1-10_winter/actions/runs/48745310109
- ROS bridge 2/2: https://github.com/nahee2345/1-10_winter/actions/runs/48745310038
- Stage1 smoke 1/1: https://github.com/nahee2345/1-10_winter/actions/runs/48745310147

Direct duty fixed-arm displacement 14.299 m, min chassis z 0.0330 m, maximum measured wheel speed 70.43 rad/s. Full wishbone direct duty displacement 0.3997 m, min z 0.0170 m, peak wheel rate 20.25 rad/s; low displacement under equal duty remains a load/efficiency concern, not a failed criterion. Short physics path 5.905 m, final position 0.1675 m and heading 1.8024 deg errors. Endurance path 52.297 m, final position error 1.7036 m, heading RMSE 113.34 deg and final heading error 158.26 deg. The position-only provisional band is met; heading drift remains unresolved. Do not conflate a CI pass with localization accuracy or independent final verification.

New work: compare three fixed odometry estimators on identical timestamp samples (rear-wheel differential, 50% steering blend, measured Ackermann steering curvature). Ground truth only evaluates; measured steering joint angles are virtual sensor proxies, not available for confirmed physical hardware. Keep production wheel odometry unchanged pending results and a real steering-feedback decision. Record wrapped and unwrapped angle errors; no fit to the evaluated run. D456 and measured dimensions, friction, motor/servo curves remain deferred. Existing failure evidence and official criteria preserved.
