"""ADRC split-rate scheduling, observer inputs and reactivation."""

from unittest.mock import patch

import numpy as np
import pytest

from phoenix_tailsitter_control.adrc_control import (
    ADRCConfig, CascadedADRCController, LegacyADRCConfig,
)


def step(controller, dt, height=0.0, rate=0.0):
    zero = np.zeros(3)
    return controller.step(
        zero, zero, [1.0, 0.0, 1.0, 0.0], [rate, 0.0, 0.0],
        [0.0, 0.0, -height], zero, zero, dt=dt)


def test_position_hold_keeps_attitude_observer_live():
    controller = CascadedADRCController(LegacyADRCConfig())
    first = step(controller, 0.005)
    held = step(controller, 0.004, height=0.5, rate=0.1)
    assert held.position_dt == 0.0
    assert held.requested_thrust == first.requested_thrust
    np.testing.assert_array_equal(held.desired_attitude_ts, first.desired_attitude_ts)
    np.testing.assert_array_equal(held.disturbance_acceleration_ned,
                                  first.disturbance_acceleration_ned)
    assert held.disturbance_moment_ts[0] != first.disturbance_moment_ts[0]
    updated = step(controller, 0.007, height=0.5)
    assert updated.position_dt == pytest.approx(0.011)
    assert updated.requested_thrust > first.requested_thrust


def test_outer_leso_uses_time_weighted_allocations_and_reset_clears_hold():
    controller = CascadedADRCController(LegacyADRCConfig())
    step(controller, 0.005)
    controller.u_act = np.array([1., 0., 0.])
    step(controller, 0.004)
    controller.u_act = np.array([0., 2., 0.])
    with patch.object(controller, 'position_command', wraps=controller.position_command) as command:
        step(controller, 0.006)
        np.testing.assert_allclose(command.call_args.args[-1], [0.4, 1.2, 0.0])
    controller.reset(np.zeros(3), np.zeros(3))
    restarted = step(controller, 0.005)
    assert restarted.position_dt == pytest.approx(0.005)
    np.testing.assert_array_equal(restarted.disturbance_acceleration_ned, np.zeros(3))


def test_single_rate_and_invalid_divisors():
    controller = CascadedADRCController(ADRCConfig(position_rate_hz=400.0))
    for dt in (0.005, 0.004, 0.006):
        assert step(controller, dt).position_dt == dt
    for rate in (0.0, 150.0, 250.0):
        with pytest.raises(ValueError):
            CascadedADRCController(ADRCConfig(position_rate_hz=rate))


def test_hardware_rate_schedule_and_actual_elapsed_time():
    controller = CascadedADRCController(ADRCConfig())
    assert (controller.cfg.control_rate_hz, controller.cfg.position_rate_hz) == (400., 100.)
    first = step(controller, .0025)
    for dt in (.0024, .0025, .0028):
        held = step(controller, dt, height=.3, rate=.1)
        assert held.position_dt == 0.
        assert held.requested_thrust == first.requested_thrust
        assert held.disturbance_moment_ts[0] != 0.
    updated = step(controller, .0026, height=.3)
    assert updated.position_dt == pytest.approx(.0103)
    assert updated.requested_thrust > first.requested_thrust


def test_200_hz_comparison_keeps_new_aircraft_and_bandwidths():
    cfg = ADRCConfig(control_rate_hz=200.)
    controller = CascadedADRCController(cfg)
    assert cfg.mass == 1.257 and cfg.motor_speed_max == 1885.
    assert cfg.adrc_att_omega_c == ADRCConfig().adrc_att_omega_c
    assert controller.position_divisor == 2
    assert [step(controller, .005).position_dt for _ in range(4)] == [.005, 0., .01, 0.]
