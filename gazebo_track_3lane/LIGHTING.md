# Lighting worlds (Gazebo Harmonic)
Four world files are available. The duplicate backlight world was removed; bright retains the combined strong overhead and low-angle sunlight settings. Dark, bright and mixed keep the original constant-three-lane model. Normal now uses the separate track_variable_100m model with lane merges/expansion. Materials, vehicle and control code are unchanged. Do not compare lighting across these different geometries as a controlled experiment.

| profile | ambient | directional intensity | other |
|---|---:|---:|---|
| normal | .55 | default 1 | original |
| bright | .95 | 12 overhead + 32 low sun | same strong illumination, warm light from +X at elevation 4 degrees |
| dark | .035 | .045 | unchanged |
| mixed | .045 | .035 | 20 overhead spots, height 3.4 m, intensity 10, inner/outer cone .75/1.25 rad, falloff 1.3 |

Mixed lights lie on the original centerline at arc lengths 2 and 5.5 m of each 10 m block. Pairs leave dark gaps while increasing illumination coverage. A simplified cosine/attenuation/cone calculation at 0.1 m samples predicts central-line coverage at or above the normal illumination proxy: 28.6% old, 77.1% new; below one-quarter normal: 61.4% old, 16.2% new. These are design proxies, not measured lux or Gazebo-rendered pixel statistics. All intensities are relative SDF settings, not calibrated photometry.

From repository root: `bash gazebo_track_3lane/run_lighting_map.sh bright` or `bash gazebo_track_3lane/run_lighting_tt02.sh bright`. Other accepted names: normal, dark, mixed. Existing TT-02 spawn, bench surface and ROS topics unchanged.

Strong directional lighting does not itself implement optical glare, lens flare, sensor saturation or automatic exposure. Existing materials have zero specular. Actual rendering, sensor brightness and autonomous driving remain unverified.
