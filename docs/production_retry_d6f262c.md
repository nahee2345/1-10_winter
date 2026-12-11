# Production retry after d6f262c

Observed (run 48737419699): physics-endurance PASS, 30.348739 m, position RMSE 0.570334 m, final error 0.946893 m, final heading error 65.2925 deg. The final-position diagnostic band was met, but heading drift remains material. Physics short-drive FAIL: right steering last angles -0.04751/-0.06836 rad, below unchanged 0.08 rad magnitude criterion. Legacy full FAIL: encoder timeout; legacy torque FAIL: extreme angular velocities and chassis height criterion. Stage1 and ROS tests PASS at d6f262c.

Changes: persistent 20 Hz Twist publisher for physics short/endurance trials, bounded integral compensation for steering velocity servo, legacy encoder retry with zero-force on timeout, reject implausible wheel rates rather than continue applying saturated torque. The 250 rad/s guard is provisional (no-load reference about 218 rad/s); it is a protective diagnostic, not a relaxation of acceptance. Legacy torque/full remain separate failing candidates until successful rerun. Neither the previous failed evidence nor thresholds are changed. D456 measurement remains deferred. No additional vehicles.

New runtime evidence required before acceptance.