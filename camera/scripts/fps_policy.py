"""Separate paced CPU integration cadence from real-time GPU throughput."""
import math

def fps_policy(backend,moving_frames,wall_seconds,sim_seconds):
    def rate(seconds):
        if seconds is None or not math.isfinite(seconds) or seconds<=0:return None
        return moving_frames/seconds
    wall=rate(wall_seconds);sim=rate(sim_seconds)
    cpu=backend=='cpu_ci'
    target=40. if cpu else 50.
    measured=sim if cpu else wall
    return dict(fps_target=target,fps_basis='simulation_seconds' if cpu else 'wall_seconds',
                fps_status='PASS' if measured is not None and measured>=target else 'FAIL',
                measured_fps=measured,moving_fps_wall=wall,moving_fps_sim=sim,
                cuda_fps_status='NOT_TESTED' if cpu else ('PASS' if wall is not None and wall>=50. else 'FAIL'))
