"""ROS 2 direct-actuator adapter for low-speed PhoenixDrone Alpha ADRC."""

import math
import time

import numpy as np
import rclpy
from px4_msgs.msg import (
    ActuatorMotors,
    ActuatorServos,
    OffboardControlMode,
    TrajectorySetpoint,
    VehicleAngularVelocity,
    VehicleAttitude,
    VehicleControlMode,
    VehicleLocalPosition,
    VehicleThrustSetpoint,
)
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import Float64MultiArray

from .adrc_control import AIRFRAMES, CascadedADRCController
from .adrc_takeoff import TAKEOFF_CURVES
from .frames import attitude_px4_to_ts, vector_px4_to_ts
from .position_control import resolve_trajectory_reference, tailsitter_heading_from_attitude
from .qos import PX4_INPUT_QOS, PX4_OUTPUT_QOS


class ADRCTailsitterController(Node):
    """Only the active, armed direct-actuator mode may receive allocations."""

    def __init__(self):
        super().__init__('phoenix_adrc_tailsitter_controller')
        airframe = self.declare_parameter('airframe', 'tailsitter').value
        if airframe not in AIRFRAMES:
            raise ValueError(f'unknown airframe: {airframe}')
        config = AIRFRAMES[airframe]
        attitude_rate = self.declare_parameter('attitude_rate_hz', config.control_rate_hz)
        if attitude_rate.value not in (200.0, config.control_rate_hz):
            raise ValueError(f'unsupported attitude_rate_hz for {airframe}')
        position_rate = self.declare_parameter('position_rate_hz', config.position_rate_hz)
        self.cfg = config(control_rate_hz=attitude_rate.value, position_rate_hz=position_rate.value)
        self.controller = CascadedADRCController(self.cfg)
        self.declare_parameter('output_enabled', False)
        self.source = self.declare_parameter('setpoint_source', 'trajectory').value
        self.height = self.declare_parameter('takeoff_height_m', 1.0).value
        self.duration = self.declare_parameter('takeoff_duration_s', 5.0).value
        curve = self.declare_parameter('takeoff_curve', 'quintic').value
        if curve not in TAKEOFF_CURVES:
            raise ValueError(f'unknown takeoff_curve: {curve}')
        self.takeoff_segment = TAKEOFF_CURVES[curve]
        if self.source not in ('trajectory', 'takeoff'):
            raise ValueError('setpoint_source must be trajectory or takeoff')
        if not all(math.isfinite(x) and x > 0 for x in (self.height, self.duration)):
            raise ValueError('takeoff height and duration must be finite and positive')

        self.samples = {}
        self.last_step_ns = None
        self.blocked = False
        self.origin = None
        self.yaw = None
        self.start_ns = None

        for name, msg_type in (
            ('vehicle_attitude', VehicleAttitude),
            ('vehicle_angular_velocity', VehicleAngularVelocity),
            ('vehicle_local_position', VehicleLocalPosition),
            ('vehicle_control_mode', VehicleControlMode),
        ):
            self.create_subscription(
                msg_type, '/fmu/out/' + name,
                self._receiver(name), PX4_OUTPUT_QOS)
        if self.source == 'trajectory':
            self.create_subscription(
                TrajectorySetpoint, '/fmu/in/trajectory_setpoint',
                self._receiver('trajectory_setpoint'), PX4_INPUT_QOS)

        self.mode_pub = self.create_publisher(
            OffboardControlMode, '/fmu/in/offboard_control_mode', PX4_INPUT_QOS)
        self.motor_pub = self.create_publisher(
            ActuatorMotors, '/fmu/in/actuator_motors', PX4_INPUT_QOS)
        self.servo_pub = self.create_publisher(
            ActuatorServos, '/fmu/in/actuator_servos', PX4_INPUT_QOS)
        self.thrust_pub = self.create_publisher(
            VehicleThrustSetpoint, '/fmu/in/vehicle_thrust_setpoint', PX4_INPUT_QOS)
        self.debug_pub = self.create_publisher(
            Float64MultiArray, '/phoenix_tailsitter/adrc_debug', 10)
        self.create_timer(1.0 / self.cfg.control_rate_hz, self._control_tick)
        self.get_logger().info(
            f'ADRC attitude {self.cfg.control_rate_hz:g} Hz, '
            f'position {self.cfg.position_rate_hz:g} Hz, source={self.source}, '
            f'output_enabled={self.get_parameter("output_enabled").value}, '
            f'takeoff_curve={curve}, airframe={airframe}, mass={self.cfg.mass:g} kg, '
            f'motor_max={self.cfg.motor_speed_max:g} rad/s, '
            f'flap_limit={self.cfg.left_flap_limit:g} rad')

    def _receiver(self, name):
        def receive(message):
            self.samples[name] = (time.monotonic_ns(), message)
        return receive

    def _latest(self, name, now_ns, timeout_s):
        sample = self.samples.get(name)
        if sample is None or now_ns - sample[0] > timeout_s * 1e9:
            raise ValueError(f'missing or stale {name}')
        return sample[1]

    def _read_state(self, now_ns):
        timeout = self.cfg.state_timeout_s
        attitude = self._latest('vehicle_attitude', now_ns, timeout)
        rates = self._latest('vehicle_angular_velocity', now_ns, timeout)
        local = self._latest('vehicle_local_position', now_ns, timeout)
        if not (local.xy_valid and local.z_valid and local.v_xy_valid and local.v_z_valid):
            raise ValueError('invalid PX4 local position or velocity')
        pos = np.array([local.x, local.y, local.z])
        vel = np.array([local.vx, local.vy, local.vz])
        quat = attitude_px4_to_ts(attitude.q)
        omega = vector_px4_to_ts(rates.xyz)
        if not np.all(np.isfinite([pos, vel, omega])):
            raise ValueError('non-finite PX4 state')
        return pos, vel, quat, omega, rates.timestamp_sample

    def _reference(self, now_ns, pos, vel, quat):
        if self.last_step_ns is None:
            self.origin = pos.copy()
            self.yaw = tailsitter_heading_from_attitude(quat)
            self.start_ns = now_ns
        if self.source == 'takeoff':
            tau = min(1.0, (now_ns - self.start_ns) * 1e-9 / self.duration)
            displacement = np.array([0.0, 0.0, -self.height])
            offset, speed, accel, _ = self.takeoff_segment(displacement, tau, self.duration)
            return self.origin + offset, speed, accel, self.yaw

        message = self._latest('trajectory_setpoint', now_ns, self.cfg.setpoint_timeout_s)
        ref = resolve_trajectory_reference(message, pos, vel, self.yaw)
        if not np.all(ref.position_mask):
            raise ValueError('ADRC position tracking requires all three NED positions')
        self.yaw = ref.yaw
        return ref.position, ref.velocity, ref.acceleration, ref.yaw

    def _stop(self, reason):
        # Never resume an interrupted takeoff from a newly latched airborne origin.
        if self.last_step_ns is not None:
            self.get_logger().error(f'ADRC output stopped ({reason}). Exit Offboard to reset.')
            self.blocked = True
        self.last_step_ns = None

    def _control_tick(self):
        # Use monotonic elapsed time for the LESOs and receipt timeouts.
        # PX4 message stamps below use the ROS clock, as in the Alpha path.
        now_ns = time.monotonic_ns()
        if not self.get_parameter('output_enabled').value:
            self._stop('output disabled')
            return
        try:
            mode = self._latest('vehicle_control_mode', now_ns, self.cfg.control_mode_timeout_s)
            active = mode.flag_armed and mode.flag_control_offboard_enabled
            if not active:
                self.last_step_ns = None
                self.blocked = False
            if self.blocked:
                return
            if mode.flag_control_termination_enabled or (
                    mode.flag_control_offboard_enabled and mode.flag_control_allocation_enabled):
                raise ValueError('PX4 is not in direct-actuator mode')

            pos, vel, quat, omega, sample_us = self._read_state(now_ns)
            x_ref, v_ref, a_ref, yaw = self._reference(now_ns, pos, vel, quat)
            timestamp_us = self.get_clock().now().nanoseconds // 1000
            if active:
                if self.last_step_ns is None:
                    self.controller.reset(vel, omega)
                    dt = 1.0 / self.cfg.control_rate_hz
                else:
                    dt = (now_ns - self.last_step_ns) * 1e-9
                result = self.controller.step(
                    pos, vel, quat, omega, x_ref, v_ref, a_ref, yaw, dt)
                self._publish_actuators(timestamp_us, sample_us, result.allocation)
                self.last_step_ns = now_ns
                self._publish_debug(result, dt, x_ref - pos, now_ns)

            # Prestream only the heartbeat until both arming and mode are confirmed.
            heartbeat = OffboardControlMode()
            heartbeat.timestamp = timestamp_us
            heartbeat.direct_actuator = True
            self.mode_pub.publish(heartbeat)
        except (ValueError, FloatingPointError, OverflowError) as error:
            self._stop(str(error))
            self.get_logger().warning(f'ADRC waiting ({error})', throttle_duration_sec=2.0)

    def _publish_actuators(self, timestamp_us, sample_us, allocation):
        motors, servos = self.controller.allocator.to_px4_controls(allocation)
        for msg_type, publisher, controls in (
            (ActuatorMotors, self.motor_pub, motors),
            (ActuatorServos, self.servo_pub, servos),
        ):
            message = msg_type()
            message.timestamp = timestamp_us
            message.timestamp_sample = sample_us
            message.control = controls.tolist() + [math.nan] * (msg_type.NUM_CONTROLS - 2)
            publisher.publish(message)

        # The PX4 land detector also consumes collective intent in body FRD.
        thrust = VehicleThrustSetpoint()
        thrust.timestamp = timestamp_us
        thrust.timestamp_sample = sample_us
        collective = float(np.sum(allocation.thrust_left_right) / self.cfg.maximum_total_thrust)
        thrust.xyz = [0.0, 0.0, -collective]
        self.thrust_pub.publish(thrust)

    def _publish_debug(self, result, dt, position_error, tick_ns):
        if self.debug_pub.get_subscription_count() == 0:
            return
        # Sample IDs are PX4 timestamps. Compute receipt ages in the local
        # monotonic clock only, so a DDS timesync reset cannot change them.
        compute_s = (time.monotonic_ns() - tick_ns) * 1e-9
        feedback = [self.samples[name] for name in (
            'vehicle_attitude', 'vehicle_angular_velocity', 'vehicle_local_position')]
        allocation = result.allocation
        message = Float64MultiArray()
        message.data = np.concatenate((
            result.disturbance_acceleration_ned, result.disturbance_moment_ts,
            result.nominal_acceleration_ned, allocation.achieved_moment_ts,
            [allocation.motor_saturated, allocation.flap_saturated, result.requested_thrust],
            result.requested_moment_ts, allocation.thrust_left_right,
            allocation.flap_angle_left_right, position_error, [dt],
            [result.position_dt, feedback[0][1].timestamp_sample,
             feedback[2][1].timestamp_sample, feedback[1][1].timestamp_sample],
            [(tick_ns - received) * 1e-9 for received, _ in feedback],
            [compute_s],
        )).tolist()
        self.debug_pub.publish(message)


def main(args=None):
    rclpy.init(args=args)
    node = ADRCTailsitterController()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
