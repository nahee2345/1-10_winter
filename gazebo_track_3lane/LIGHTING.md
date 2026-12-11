# Five lighting worlds (Gazebo Harmonic)
The normal SDF and all model/mesh/vehicle files are unchanged. Four additional SDF files share the identical 100 m three-lane geometry. The following are relative SDF illumination parameters, not calibrated lux or measured camera brightness.

| profile | ambient | directional intensity | other |
|---|---:|---:|---|
| normal | .55 | default 1 | original |
| bright | .85 | 2.5 | overhead light |
| backlight | .32 | 18 | warm sunlight from +X, elevation 4 deg; facing the spawn heading |
| dark | .035 | .045 | weak cool illumination |
| mixed | .045 | .035 | twelve local overhead spots, intensity 5 |

From repository root: `bash gazebo_track_3lane/run_lighting_map.sh bright` or `bash gazebo_track_3lane/run_lighting_tt02.sh bright`. Replace bright by normal, backlight, dark or mixed. The latter retains the existing bench vehicle, spawn, surface friction, world name and ROS topics; only scene and world lights are copied. No autonomous controller is started. 

Backlight is directional scene illumination, NOT a validated optical glare simulation. The existing material has zero specular; lens flare, sensor saturation and automatic exposure behavior are not implemented or verified by this SDF alone. Actual Gazebo camera measurements and driving tests remain required. No geometry or algorithm modifications.
