"""ADRC takeoff references and the paired Gazebo estimator settings."""

import math
from typing import NamedTuple

from .reference_trajectories import quintic_segment


class SitlProfile(NamedTuple):
    curve: str
    height_reference: int
    baro_noise_m: float

    def px4_env(self):
        # Set both before EKF2 starts. A small barometer noise with GPS as
        # height reference caused a touchdown in the diagnostic simulation.
        return {
            'PX4_PARAM_EKF2_HGT_REF': str(self.height_reference),
            'PX4_PARAM_EKF2_BARO_NOISE': str(self.baro_noise_m),
        }


SITL_PROFILES = {
    'baseline': SitlProfile('quintic', 1, 3.5),
    'baro': SitlProfile('early_lift', 0, 0.1),
}


def early_lift_segment(distance, tau, duration):
    """Add a short lift-off transient to the original quintic displacement.

    For the 1 m, 5 s SITL test, the extra upward acceleration starts at
    3 m/s². The extra displacement and its first three derivatives vanish
    at the end of the climb. The sign follows the NED displacement.
    """
    base = quintic_segment(distance, tau, duration)
    if tau >= 1.0:
        return base
    t = tau * duration
    b = 0.32
    x = 1.0 - tau
    # Differentiate t² (1 - t/T)⁴ exp(-t/b) analytically.
    p = t*t*x**4
    dp = 2*t*x**4 - 4*t*t*x**3/duration
    ddp = 2*x**4 - 16*t*x**3/duration + 12*t*t*x*x/duration**2
    dddp = -24*x**3/duration + 72*t*x*x/duration**2 - 24*t*t*x/duration**3
    k = 1.5 * math.exp(-t / b)
    extra = (p, dp - p/b, ddp - 2*dp/b + p/b**2,
             dddp - 3*ddp/b + 3*dp/b**2 - p/b**3)
    return tuple(v + distance * (k * dv) for v, dv in zip(base, extra))


TAKEOFF_CURVES = {'quintic': quintic_segment, 'early_lift': early_lift_segment}
