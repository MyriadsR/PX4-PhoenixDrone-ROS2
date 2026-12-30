"""Read-only PX4 feedback timing probe. No Offboard, actuator or command publishers."""
import json
import math
import time

import numpy as np

from .adrc_control import ADRCConfig


def timing_report(samples, start_ns, end_ns, rate_hz, timeout_s):
    """Replay received sample IDs on an ideal loop clock in the receiver's timebase."""
    if end_ns <= start_ns or not math.isfinite(rate_hz) or rate_hz <= 0.0:
        raise ValueError('invalid capture duration or loop frequency')
    rows = np.asarray(samples, dtype=np.int64).reshape(-1, 2)
    times, stamps = rows.T
    if np.any(np.diff(times) < 0):
        raise ValueError('arrival times must be monotonic')
    mask = (times >= start_ns) & (times < end_ns)
    dt = (end_ns-start_ns)*1e-9
    gaps = np.diff(np.r_[start_ns, times[mask], end_ns])*1e-6
    ticks = start_ns + np.arange(0, end_ns-start_ns, 1e9/rate_hz).astype(np.int64)
    used = np.searchsorted(times, ticks, side='right')-1
    available = used >= 0
    valid = used[available]
    age = ticks[available]-times[valid]
    stale = np.sum(~available) + np.sum(age > timeout_s*1e9)
    ids = stamps[valid]
    return {
        'loop_hz': rate_hz,
        'received_hz': round(float(np.sum(mask)/dt), 3),
        'distinct_sample_hz': round(len(np.unique(stamps[mask]))/dt, 3),
        'max_arrival_gap_ms': round(float(np.max(gaps)), 3),
        'p99_age_since_receipt_ms': (round(float(np.percentile(age, 99))*1e-6, 3)
                                     if len(age) else None),
        'estimated_repeat_pct': (round(float(100*np.mean(np.diff(ids)==0)), 3)
                                 if len(ids) >= 2 else None),
        'missing_or_stale_ticks': int(stale),
        'zero_sample_stamps': int(np.sum(stamps[mask] == 0)),
        'backwards_sample_stamps': int(np.sum(np.diff(stamps[mask]) < 0)),
    }


def main(args=None):
    import rclpy
    from px4_msgs.msg import VehicleAngularVelocity, VehicleAttitude, VehicleLocalPosition
    from .qos import PX4_OUTPUT_QOS

    config = ADRCConfig()
    rclpy.init(args=args)
    node = rclpy.create_node('adrc_feedback_check', enable_rosout=False,
                             start_parameter_services=False)
    try:
        duration = node.declare_parameter('duration_s', 15.0).value
        if not math.isfinite(duration) or duration <= 0:
            raise ValueError('duration_s must be positive')
        topics = {
            'vehicle_attitude': (VehicleAttitude, config.control_rate_hz),
            'vehicle_angular_velocity': (VehicleAngularVelocity, config.control_rate_hz),
            'vehicle_local_position': (VehicleLocalPosition, config.position_rate_hz),
        }
        samples = {name: [] for name in topics}
        for name, (msg_type, _) in topics.items():
            def receive(msg, key=name):
                samples[key].append((time.monotonic_ns(), msg.timestamp_sample))
            node.create_subscription(msg_type, '/fmu/out/' + name, receive, PX4_OUTPUT_QOS)
        # Discovery and PX4 startup are separate from the steady-state measurement.
        discovery = time.monotonic_ns()
        while rclpy.ok() and not all(samples.values()):
            if time.monotonic_ns() - discovery > 15_000_000_000:
                print(json.dumps({'missing_topics': [k for k, v in samples.items() if not v]}))
                return 1
            rclpy.spin_once(node, timeout_sec=.05)
        ready = time.monotonic_ns()
        start = ready + 1_000_000_000
        end = start + int(duration*1e9)
        while rclpy.ok() and time.monotonic_ns() < end:
            rclpy.spin_once(node, timeout_sec=.05)
        if not rclpy.ok():
            return 1
        stats = {name: timing_report(samples[name], start, end, rate, config.state_timeout_s)
                 for name, (_, rate) in topics.items()}
        print(json.dumps({'discovery_s': round((ready-discovery)*1e-9, 3),
                          'duration_s': duration, 'timeout_s': config.state_timeout_s,
                          'ideal_tick_replay': stats}, indent=2))
        return 0 if all(v['received_hz'] > 0 for v in stats.values()) else 1
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
