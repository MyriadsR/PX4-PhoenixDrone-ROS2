"""Cascaded low-speed ADRC, with Tailsitter-control and legacy configurations.

Translations are in NED, rotations and moments in TS. No ROS dependencies.
"""

from dataclasses import dataclass
import math

import numpy as np

from .adrc_allocator import PriorityAllocation, PriorityControlAllocator
from .config import PhoenixHoverConfig, TailsitterConfig
from .math_utils import quaternion_to_matrix
from .position_control import force_to_tailsitter_attitude


@dataclass(frozen=True)
class LegacyADRCConfig(PhoenixHoverConfig):
    # Both loops run on the inner-loop clock with an integer rate ratio.
    control_rate_hz: float = 200.0
    position_rate_hz: float = 100.0

    # Bandwidths in rad/s, ordered north, east, down for the outer loop.
    adrc_pos_omega_c: tuple = (2.3, 2.8, 2.5)
    adrc_pos_omega_o: tuple = (13.8, 16.8, 15.0)
    adrc_att_omega_c: float = 9.0
    adrc_att_omega_o: float = 24.75
    thrust_min_slip: float = 0.5  # N per motor
    f_z_up_min: float = 1.5  # N
    tilt_max_deg: float = 45.0


@dataclass(frozen=True)
class ADRCConfig(TailsitterConfig):
    """ADRC/b8958b9 multi-rate simulation with a 4:1 inner/outer clock."""

    control_rate_hz: float = 400.0
    position_rate_hz: float = 100.0
    adrc_pos_omega_c: tuple = (1.85, 2.35, 2.5)
    adrc_pos_omega_o: tuple = (11.1, 14.1, 15.0)
    adrc_att_omega_c: tuple = (6.0, 6.1, 10.2)
    adrc_att_omega_o: tuple = (15.3, 15.555, 26.01)
    thrust_min_slip: float = 0.5
    f_z_up_min: float = 1.5
    tilt_max_deg: float = 45.0


AIRFRAMES = {'tailsitter': ADRCConfig, 'legacy': LegacyADRCConfig}


@dataclass(frozen=True)
class ADRCOutput:
    allocation: PriorityAllocation
    desired_attitude_ts: np.ndarray
    requested_thrust: float
    requested_moment_ts: np.ndarray
    nominal_acceleration_ned: np.ndarray
    disturbance_acceleration_ned: np.ndarray
    disturbance_moment_ts: np.ndarray
    position_dt: float  # Seconds integrated by the velocity LESO, zero on held ticks.


def _vector(value):
    result = np.asarray(value, dtype=float)
    if result.shape != (3,) or not np.all(np.isfinite(result)):
        raise ValueError('expected a finite three-vector')
    return result


def _rk4(state, dynamics, dt):
    """Hold the measurement and previous allocation fixed over the four stages."""
    k1 = dynamics(state)
    k2 = dynamics(state + 0.5 * dt * k1)
    k3 = dynamics(state + 0.5 * dt * k2)
    k4 = dynamics(state + dt * k3)
    return state + dt / 6.0 * (k1 + 2.0 * k2 + 2.0 * k3 + k4)


class CascadedADRCController:
    """Velocity and angular-rate LESOs with SO(3) attitude feedback."""

    def __init__(self, config):
        self.cfg = config
        if not (0 < config.position_rate_hz <= config.control_rate_hz
                and math.isfinite(config.control_rate_hz)):
            raise ValueError('invalid ADRC loop rates')
        ratio = config.control_rate_hz / config.position_rate_hz
        if not ratio.is_integer():
            raise ValueError('position rate must divide the attitude rate')
        self.position_divisor = int(ratio)
        self.allocator = PriorityControlAllocator(config)
        self.inertia = config.inertia_ts
        self.inertia_inv = np.linalg.inv(self.inertia)
        self.gravity = np.array([0.0, 0.0, config.gravity])
        self.thrust_factor = ((1.0 - config.alpha_c_dt)
                              * math.cos(self.allocator.alpha_tilde))
        if not (self.thrust_factor > 0.0 and config.mass > 0.0
                and config.f_z_up_min > 0.0 and 0.0 < config.tilt_max_deg < 90.0):
            raise ValueError('invalid hover force constraints')
        self.tilt_slope = math.tan(math.radians(config.tilt_max_deg))
        self.wc = _vector(config.adrc_pos_omega_c)
        self.wo = _vector(config.adrc_pos_omega_o)
        self.wca = np.broadcast_to(config.adrc_att_omega_c, (3,)).astype(float)
        self.woa = np.broadcast_to(config.adrc_att_omega_o, (3,)).astype(float)
        gains = np.r_[self.wc, self.wo, self.wca, self.woa]
        if not np.all(np.isfinite(gains) & (gains > 0.0)):
            raise ValueError('ADRC bandwidths must be finite and positive')
        self.reset(np.zeros(3), np.zeros(3))

    def reset(self, velocity_ned, omega_ts, init_d_acc=(0, 0, 0), init_d_m=(0, 0, 0)):
        """Seed both second-order observers from measurements on activation."""
        self.translation = np.array([_vector(velocity_ned), _vector(init_d_acc)])
        self.rotation = np.array([_vector(omega_ts), _vector(init_d_m)])
        self.u_act = np.zeros(3)
        self.m_act = np.zeros(3)
        self._ticks_to_position = 0
        self._position_elapsed = 0.0
        self._nominal_delta_v = np.zeros(3)
        self._held_command = None

    def position_command(self, pos, vel, x_ref, v_ref, a_ref, dt, nominal_acceleration):
        def dynamics(state):
            v_hat, d_acc = state
            error = vel - v_hat
            return np.array([nominal_acceleration + d_acc + 2.0 * self.wo * error,
                             self.wo**2 * error])

        self.translation = _rk4(self.translation, dynamics, dt)
        v_hat, d_acc = self.translation
        return (self.wc**2 * (x_ref - pos) + 2.0 * self.wc * (v_ref - v_hat)
                + a_ref - d_acc)

    def force_mapping(self, acceleration, yaw):
        force = self.cfg.mass * (acceleration - self.gravity)
        force[2] = min(force[2], -self.cfg.f_z_up_min)
        horizontal = np.linalg.norm(force[:2])
        limit = -force[2] * self.tilt_slope
        if horizontal > limit:
            force[:2] *= limit / horizontal
        desired_q, magnitude = force_to_tailsitter_attitude(force, yaw)
        return desired_q, magnitude / self.thrust_factor

    def angular_command(self, rotation, desired, omega, omega_d, omega_dot_d, dt):
        gyro = np.cross(omega, self.inertia @ omega)

        def dynamics(state):
            rate_hat, d_moment = state
            error = omega - rate_hat
            # The disturbance state has units of torque (N m).
            return np.array([
                self.inertia_inv @ (self.m_act - gyro + d_moment) + 2.0 * self.woa * error,
                self.inertia @ (self.woa**2 * error),
            ])

        self.rotation = _rk4(self.rotation, dynamics, dt)
        relative = desired.T @ rotation
        skew = 0.5 * (relative - relative.T)
        attitude_error = skew[[2, 0, 1], [1, 2, 0]]
        rate_error = omega - relative.T @ omega_d
        angular_acc = (-self.wca**2 * attitude_error
                       - 2.0 * self.wca * rate_error + omega_dot_d)
        return self.inertia @ angular_acc + gyro - self.rotation[1]

    def step(self, pos, vel, quat, omega, x_ref, v_ref, a_ref, psi_ref=0.0,
             dt=None, omega_d=(0, 0, 0), omega_dot_d=(0, 0, 0)):
        """Compute one allocation from TS-to-NED wxyz and NED trajectory inputs."""
        dt = 1.0 / self.cfg.control_rate_hz if dt is None else dt
        if not math.isfinite(psi_ref) or not 0.0 < dt <= self.cfg.state_timeout_s:
            raise ValueError('invalid heading or control interval')
        pos, vel, omega, x_ref, v_ref, a_ref, omega_d, omega_dot_d = map(
            _vector, (pos, vel, omega, x_ref, v_ref, a_ref, omega_d, omega_dot_d))
        rotation = quaternion_to_matrix(quat)
        # Accumulate the previous allocations over their actual hold times.
        # The outer LESO sees their time average, including the intervening tick.
        self._position_elapsed += dt
        self._nominal_delta_v += self.u_act * dt
        position_dt = 0.0
        if self._ticks_to_position == 0:
            position_dt = self._position_elapsed
            if position_dt > self.cfg.state_timeout_s:
                raise ValueError('position update interval exceeded state timeout')
            acceleration = self.position_command(
                pos, vel, x_ref, v_ref, a_ref, position_dt, self._nominal_delta_v / position_dt)
            self._held_command = self.force_mapping(acceleration, psi_ref)
            self._ticks_to_position = self.position_divisor
            self._position_elapsed = 0.0
            self._nominal_delta_v.fill(0.0)
        self._ticks_to_position -= 1
        desired_q, thrust = self._held_command
        moment = self.angular_command(
            rotation, quaternion_to_matrix(desired_q), omega, omega_d, omega_dot_d, dt)
        allocation = self.allocator.allocate(thrust, moment, rotation.T @ vel)

        # Next tick uses the bounded nominal inputs. Project along measured TS
        # +x so attitude tracking lag is not identified as a translation disturbance.
        self.u_act = (self.gravity + rotation[:, 0] * self.thrust_factor
                      * np.sum(allocation.thrust_left_right) / self.cfg.mass)
        self.m_act = allocation.achieved_moment_ts.copy()
        return ADRCOutput(
            allocation, desired_q.copy(), thrust, moment, self.u_act.copy(),
            self.translation[1].copy(), self.rotation[1].copy(), position_dt,
        )
