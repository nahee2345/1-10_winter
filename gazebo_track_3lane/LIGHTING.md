# Lighting worlds (Gazebo Harmonic)
Four world files are available. The duplicate backlight world was removed; bright retains the combined strong overhead and low-angle sunlight settings. All four profiles now use the identical track_variable_100m model with lane merges/expansion. Materials, vehicle and control code are unchanged.

| profile | ambient | directional intensity | other |
|---|---:|---:|---|
| normal | .55 | default 1 | original |
| bright | .95 | 12 overhead + 32 low sun | same strong illumination, warm light from +X at elevation 4 degrees |
| dark | .035 | .045 | unchanged |
| mixed | .045 | .035 | 20 overhead spots, height 3.4 m, intensity 10, inner/outer cone .75/1.25 rad, falloff 1.3 |

Mixed lights are centered laterally on the revised roadway at reference arc lengths 2 and 5.5 m in each 10 m block. The 20 lights retain their previous intensity, height, cone and attenuation settings. A simplified cosine/attenuation/cone calculation at 0.1 m reference stations predicts 79.3% of roadway-center samples at or above the normal illumination proxy and 13.6% below one-quarter normal. These are design proxies, not measured lux or Gazebo-rendered pixel statistics. All intensities are relative SDF settings, not calibrated photometry.

From repository root: `bash gazebo_track_3lane/run_lighting_map.sh bright` or `bash gazebo_track_3lane/run_lighting_tt02.sh bright`. Other accepted names: normal, dark, mixed. Existing TT-02 spawn, bench surface and ROS topics unchanged.

Strong directional lighting does not itself implement optical glare, lens flare, sensor saturation or automatic exposure. Existing materials have zero specular. Actual rendering, sensor brightness and autonomous driving remain unverified.
