"""Regression checks for the two isolated Gazebo takeoff profiles."""

from pathlib import Path
import runpy

import numpy as np
import pytest

from phoenix_tailsitter_control.adrc_takeoff import (
    SITL_PROFILES, TAKEOFF_CURVES, early_lift_segment,
)
from phoenix_tailsitter_control.reference_trajectories import quintic_segment


def test_curves_and_ekf_settings_switch_together():
    old = SITL_PROFILES['baseline']
    new = SITL_PROFILES['baro']
    assert TAKEOFF_CURVES[old.curve] is quintic_segment
    assert TAKEOFF_CURVES[new.curve] is early_lift_segment
    assert old.px4_env() == {'PX4_PARAM_EKF2_HGT_REF': '1', 'PX4_PARAM_EKF2_BARO_NOISE': '3.5'}
    assert new.px4_env() == {'PX4_PARAM_EKF2_HGT_REF': '0', 'PX4_PARAM_EKF2_BARO_NOISE': '0.1'}


def test_early_lift_matches_sitl_trial_and_holds_target():
    displacement = np.array([0.0, 0.0, -1.0])
    start = early_lift_segment(displacement, 0., 5.)
    np.testing.assert_array_equal(start[:3], [[0, 0, 0], [0, 0, 0], [0, 0, -3]])
    times = np.linspace(0., 5., 501)
    trajectory = np.array([early_lift_segment(displacement, t/5., 5.) for t in times])
    np.testing.assert_array_equal(trajectory[:, :, :2], 0.)
    assert np.all(trajectory[:, 1, 2] <= 1.e-12)
    u = times / 5.
    expected = 10*u**3 - 15*u**4 + 6*u**5 + 1.5*times**2*np.exp(-times/.32)*(1-u)**4
    np.testing.assert_allclose(-trajectory[:, 0, 2], expected, atol=1.e-13)
    np.testing.assert_array_equal(trajectory[-1], quintic_segment(displacement, 1., 5.))
    np.testing.assert_array_equal(trajectory[-1, :3, 2], [-1., 0., 0.])


@pytest.mark.parametrize('t', [.01, .16, .5, 1.1, 2.5, 4.99])
def test_reference_derivatives_are_consistent(t):
    def evaluate(s):
        return np.array(early_lift_segment(-1., s/5., 5.))

    dt = 1.e-5
    numerical = (evaluate(t+dt) - evaluate(t-dt)) / (2*dt)
    np.testing.assert_allclose(numerical[:3], evaluate(t)[1:], rtol=1.e-7, atol=1.e-8)


def test_launch_keeps_saved_ekf_parameters_private(tmp_path):
    """Construct launch actions without starting the simulator or the agent."""
    pytest.importorskip('launch_ros.actions')
    from launch import LaunchContext

    source = Path(__file__).resolve().parents[1] / 'launch/tailsitter_adrc_takeoff.launch.py'
    create_actions = runpy.run_path(str(source))['_launch']
    build = tmp_path / 'build/px4_sitl_default'
    rootfs = build / 'rootfs'
    model = tmp_path / 'Tools/simulation/gz/models/phoenixdrone_alpha'
    for file in (build / 'bin/px4', build / 'etc/init.d-posix/rcS', rootfs / 'gz_env.sh',
                 model / 'worlds/stars_ts.sdf', model / 'model.tailsitter.sdf', model / 'model.catia.sdf',
                 tmp_path / 'bin/MicroXRCEAgent', tmp_path / 'Tools/simulation/gz/worlds/stars_ts.sdf'):
        file.parent.mkdir(parents=True, exist_ok=True)
        file.touch()
    names = ('parameters.bson', 'parameters_backup.bson')
    for name in names:
        (rootfs / name).write_bytes(b'original')

    context = LaunchContext()
    context.launch_configurations.update(
        px4_root=str(tmp_path), agent_prefix=str(tmp_path), headless='true',
        seed='52212', output_enabled='false')
    for profile, airframe, rate in [('baro', 'tailsitter', 'auto'),
                                    ('baseline', 'legacy', 'auto'),
                                    ('baro', 'tailsitter', '200')]:
        context.launch_configurations['profile'] = profile
        context.launch_configurations['airframe'] = airframe
        context.launch_configurations['attitude_rate_hz'] = rate
        previous = set(rootfs.iterdir())
        create_actions(context)
        new_dir, = set(rootfs.iterdir()) - previous
        assert new_dir.name.startswith('adrc-' + profile + '-')
        expected = 'model.catia.sdf' if airframe == 'legacy' else 'model.tailsitter.sdf'
        assert (new_dir / 'models/phoenixdrone_alpha/model.sdf').resolve() == model / expected
        for name in names:
            assert (new_dir / name).read_bytes() == b'original'
            (new_dir / name).write_bytes(b'flight-specific')
            assert (rootfs / name).read_bytes() == b'original'
    context.launch_configurations.update(airframe='legacy', attitude_rate_hz='400')
    with pytest.raises(ValueError, match='unsupported attitude_rate_hz'):
        create_actions(context)
