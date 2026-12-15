# Standalone direct Stage73 restoration
The ROS2 package and all previously shared camera files are unchanged. This direct launcher uses its own nested camera snapshot from f10bc3367cc54956c7f68aee7223b2167fd6b14a; historical reports identify this as a likely reproduction point, not a certified successful SHA. Stage71 with Stage73 branch continuity enabled, 11 km/h cap, 3.5 m wide BEV, no Stage74–77 corridor or ROS timing gate. The historical native 150 ms age/command watchdog, ±28 degree steering cap, independent yellow-envelope supervisor, original precision criteria and two-lap requirement remain. Not for physical-vehicle deployment. Camera only.

Native-only changes to snapshot: CMake build using standalone Harmonic targets, removal of ROS vendor discovery from generated experimental drive build, and receiver wall FPS/provenance reporting. No perception, steering, speed planning, map or evaluator changes. The shared FPS auditor is read-only and still requires 60 input / 50 moving outputs per wall second and lap/precision pass. The direct package is not a controlled transport A/B against the current ROS2 controller because the algorithms now differ.

Use a clean shell with the existing CUDA venv:
```bash
bash camera/packages/direct/run.sh normal
bash camera/packages/direct/run.sh all
```
The direct launcher runs syntax, control-only parity and branch continuity synthetic preflight before simulation. Test evidence remains in repository-root gpu_results/direct_60in50out_*; run_summary.json records baseline_source_sha and actual package_commit. The prior local reports have no exact verified execution SHA; actual restored GPU driving and input 60 FPS remain to be tested.
