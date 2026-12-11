# Lighting worlds (Gazebo Harmonic)
All five world filenames remain available. Bright and backlight now contain byte-identical SDFs (four unique illumination conditions). Normal, dark, geometry, materials, vehicle and control code are unchanged.

| profile | ambient | directional intensity | other |
|---|---:|---:|---|
| normal | .55 | default 1 | original |
| bright / backlight | .95 | 12 overhead + 32 low sun | same strong illumination, warm light from +X at elevation 4 degrees |
| dark | .035 | .045 | unchanged |
| mixed | .045 | .035 | 20 overhead spots, height 3.4 m, intensity 10, inner/outer cone .75/1.25 rad, falloff 1.3 |

Mixed lights lie on the original centerline at arc lengths 2 and 5.5 m of each 10 m block. Pairs leave dark gaps while increasing illumination coverage. A simplified cosine/attenuation/cone calculation at 0.1 m samples predicts central-line coverage at or above the normal illumination proxy: 28.6% old, 77.1% new; below one-quarter normal: 61.4% old, 16.2% new. These are design proxies, not measured lux or Gazebo-rendered pixel statistics. All intensities are relative SDF settings, not calibrated photometry.

From repository root: `bash gazebo_track_3lane/run_lighting_map.sh bright` or `bash gazebo_track_3lane/run_lighting_tt02.sh bright`. Other accepted names: normal, backlight, dark, mixed. Existing TT-02 spawn, bench surface and ROS topics unchanged.

Strong directional lighting does not itself implement optical glare, lens flare, sensor saturation or automatic exposure. Existing materials have zero specular. Actual rendering, sensor brightness and autonomous driving remain unverified.
