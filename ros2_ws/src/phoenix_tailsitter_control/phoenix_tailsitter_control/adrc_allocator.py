"""Hover priority allocation from Tailsitter-control ADRC/43d8d369."""

from dataclasses import dataclass
import math

import numpy as np

from .allocator import AllocationResult
from .alpha_allocator import AlphaTheoryAllocator


@dataclass
class PriorityAllocation(AllocationResult):
    thrust_left_right: np.ndarray
    motor_saturated: bool
    flap_saturated: bool


class PriorityControlAllocator(AlphaTheoryAllocator):
    """Preserve differential thrust before collective, then pitch before roll."""

    def __init__(self, config):
        super().__init__(config)
        self.minimum = config.thrust_min_slip
        self.maximum = config.motor_thrust_coefficient * config.motor_speed_max**2
        self.limits = np.array([config.left_flap_limit, config.right_flap_limit])
        if (not 0.0 <= self.minimum < self.maximum
                or not np.all(np.isfinite(self.limits) & (self.limits > 0.0))):
            raise ValueError('invalid motor or flap limits')

        # TS moment produced by one newton of left-minus-right thrust.
        fx, _, fz = self.aerodynamics.rotation_alpha_to_body @ np.array([
            math.cos(self.alpha_tilde) * (1.0 - config.alpha_c_dt),
            0.0,
            math.sin(self.alpha_tilde) * (config.alpha_c_lt - 1.0),
        ])
        reaction = config.alpha_motor_torque_coefficient / config.motor_thrust_coefficient
        self.roll_gain = (math.cos(config.alpha_thrust_installation_rad) * reaction
                          - config.alpha_motor_arm_y * fz)
        self.yaw_gain = (config.alpha_motor_arm_y * fx
                         - math.sin(config.alpha_thrust_installation_rad) * reaction)
        if abs(self.yaw_gain) < 1e-12:
            raise ValueError('differential thrust has no yaw authority')

    @staticmethod
    def _pitch_first(roll, pitch, target):
        """Solve for normalized flaps on the feasible line of best pitch."""
        fixed = int(np.argmax(np.abs(pitch)))
        free = 1 - fixed
        if abs(pitch[fixed]) < 1e-12:
            if np.max(np.abs(roll)) < 1e-12:
                return np.zeros(2)
            return PriorityControlAllocator._pitch_first(
                np.zeros(2), roll, (0.0, target[0]))

        # Eliminate the flap with greater pitch authority. On the remaining
        # interval roll is affine, so clipping its root gives the optimum.
        capacity = np.sum(np.abs(pitch))
        offset = np.clip(target[1], -capacity, capacity) / pitch[fixed]
        slope = -pitch[free] / pitch[fixed]
        lo, hi = -1.0, 1.0
        if abs(slope) > 1e-12:
            a, b = sorted(((-1.0 - offset) / slope, (1.0 - offset) / slope))
            lo, hi = max(lo, a), min(hi, b)
        gain = roll[free] + roll[fixed] * slope
        x = (target[0] - roll[fixed] * offset) / gain if abs(gain) > 1e-12 else 0.0
        flap = np.zeros(2)
        flap[free] = np.clip(x, lo, hi)
        flap[fixed] = offset + slope * flap[free]
        return np.clip(flap, -1.0, 1.0)

    def allocate(self, total_thrust, desired_moment_ts, velocity_body_ts):
        cfg = self.cfg
        moment = np.asarray(desired_moment_ts, dtype=float)
        velocity = np.asarray(velocity_body_ts, dtype=float)
        if (moment.shape != (3,) or velocity.shape != (3,)
                or not math.isfinite(total_thrust)
                or not np.all(np.isfinite([moment, velocity]))):
            raise ValueError('expected finite thrust, TS moment and body velocity')

        span = self.maximum - self.minimum
        diff = np.clip(moment[2] / self.yaw_gain, -span, span)
        total = np.clip(total_thrust, 2.0 * self.minimum + abs(diff),
                        2.0 * self.maximum - abs(diff))
        thrust = 0.5 * np.array([total + diff, total - diff])
        motor_speed = np.sqrt(thrust / cfg.motor_thrust_coefficient)
        target = moment[:2] - [self.roll_gain * diff, cfg.alpha_c_mu_t * total]

        vx_alpha = self.aerodynamics.rotation_body_to_alpha[0] @ velocity
        speed = max(1e-3, float(np.linalg.norm(velocity)))
        # Normalize each side independently to accommodate asymmetric stops.
        effectiveness = -self.limits * (
            cfg.alpha_c_lt_delta * math.cos(self.alpha_tilde) * thrust
            + cfg.alpha_c_lv_delta * speed * vx_alpha)
        roll = (cfg.alpha_flap_arm_y * math.cos(cfg.alpha_zero_lift_rad)
                * effectiveness * [-1.0, 1.0])
        pitch = cfg.alpha_flap_arm_x * effectiveness
        flap = self.limits * self._pitch_first(roll, pitch, target)

        # Include the small yaw moment induced by flap deflection in the LESO input.
        achieved = self.aerodynamics.compute(velocity, motor_speed, flap).moment_body_ts
        return PriorityAllocation(
            motor_speed, flap, achieved, thrust,
            bool(min(thrust) <= self.minimum + 1e-10 or max(thrust) >= self.maximum - 1e-10),
            bool(np.any(np.abs(flap) >= self.limits - 1e-10)),
        )
