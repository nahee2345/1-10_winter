# 100 m Gazebo 맵
Normal map updated to the approved variable-lane design. All three other lighting worlds retain the original constant-three-lane geometry; no vehicle, camera, bridge or verification rules were changed.

- 100 m reference loop; longest reference straight 19.754806964 m. Individual guides have different lengths.
- Travel direction from the bottom straight is +X. 3→2 after the upper-left corner (reference station 86.1–92.1 m), 2→1 at the upper-right approach (33.56575–35.28850 m), 1→3 before the central corners (41.14381–44.75639 m). Station zero is the beginning of the bottom straight, not spawn.
- Nominal white stripe 30 mm, yellow stripe 50 mm, guide pitch 450 mm outside transitions. Road widths including yellow: 550/1000/1450 mm. Fifth-order taper; spacing necessarily changes during merging/expansion. Stripe cross-section slope compensation is first-order in taper segments.
- C09/C11/C13 inner guide radius 0.50 m; maximum equivalent steering atan(0.257/0.50) = 27.20 degrees.
- Spawn remains (0,0,0.0355), yaw 0, on the right guide of the two-lane bottom straight.

Ubuntu 24.04 / Gazebo Harmonic / ROS2 Jazzy. From repo root:
`bash gazebo_track_3lane/run_map.sh` (map only)
`bash gazebo_track_3lane/run_tt02.sh` (TT-02 included)
`bash gazebo_track_3lane/run_lighting_tt02.sh normal` (same new geometry)
Other profiles bright/dark/mixed use old geometry. No autonomous controller automatically starts.

Local mesh generation succeeded: 20037 stations; road/white/yellow 40070/117854/80140 nondegenerate positive-winding triangles. Independent sampled geometry check passed (valid road polygon, two disjoint simple yellow loops, continuous simple guide routes, no yellow-guide intersections, min sampled radius approximately 0.50 m). Optional reproduce: `python3 gazebo_track_3lane/check_variable_geometry.py` (numpy and shapely required for test only). Gazebo schema/runtime rendering, spawn and driving not verified.
