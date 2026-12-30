"""Timing checks on known sensor clocks without a live connection."""
import pytest
from phoenix_tailsitter_control.adrc_feedback_check import timing_report


def replay(samples, hz=400):
    return timing_report(samples, 0, 1_000_000_000, hz, .10)


def test_higher_and_lower_feedback_frequency():
    high = replay([(t, t//1000+1) for t in range(0, 1_000_000_000, 2_000_000)])
    assert high['distinct_sample_hz'] == 500
    assert high['estimated_repeat_pct'] == high['missing_or_stale_ticks'] == 0
    low = replay([(t, t//1000+1) for t in range(0, 1_000_000_000, 4_000_000)])
    assert low['received_hz'] == 250
    assert low['estimated_repeat_pct'] == pytest.approx(37.5, abs=.2)
    assert low['max_arrival_gap_ms'] == 4.


def test_missing_delayed_and_duplicate_feedback():
    missing = replay([], 100)
    assert missing['estimated_repeat_pct'] is None
    assert missing['missing_or_stale_ticks'] == 100
    assert missing['max_arrival_gap_ms'] == 1000
    delayed = replay([(-10_000, 20), (1_000, 21), (5_000_000, 21), (9_000_000, 19)])
    assert delayed['distinct_sample_hz'] == 2
    assert delayed['backwards_sample_stamps'] == 1
    assert delayed['missing_or_stale_ticks'] > 300
    assert delayed['estimated_repeat_pct'] > 98
    assert delayed['max_arrival_gap_ms'] == 991


def test_active_controller_reports_receipt_ages_without_mixing_clocks():
    from types import SimpleNamespace
    from unittest.mock import Mock, patch
    import numpy as np
    pytest.importorskip('px4_msgs.msg')
    from phoenix_tailsitter_control.adrc_controller_node import ADRCTailsitterController
    from phoenix_tailsitter_control.adrc_control import ADRCConfig, CascadedADRCController

    cfg = ADRCConfig()
    controller = CascadedADRCController(cfg)
    zero = np.zeros(3)
    result = controller.step(zero, zero, [1., 0., 1., 0.], zero, zero, zero, zero)
    tick_ns = 2_000_000_000
    # PX4 clocks can reset or have different epochs. These are IDs, never used as local time.
    node = SimpleNamespace(debug_pub=Mock(), samples={
        'vehicle_attitude': (tick_ns-1_000_000, SimpleNamespace(timestamp_sample=21)),
        'vehicle_angular_velocity': (tick_ns-2_000_000, SimpleNamespace(timestamp_sample=10**15)),
        'vehicle_local_position': (tick_ns-3_000_000, SimpleNamespace(timestamp_sample=7)),
    })
    node.debug_pub.get_subscription_count.return_value = 1
    with patch('time.monotonic_ns', return_value=tick_ns+600_000):
        ADRCTailsitterController._publish_debug(node, result, .0025, zero, tick_ns)
    data = node.debug_pub.publish.call_args.args[0].data
    assert len(data) == 34
    np.testing.assert_allclose(data[25:30], [.0025, .0025, 21, 7, 10**15])
    np.testing.assert_allclose(data[30:], [.001, .002, .003, .0006])


def test_state_timeout_remains_at_100_ms():
    from types import SimpleNamespace
    pytest.importorskip('px4_msgs.msg')
    from phoenix_tailsitter_control.adrc_controller_node import ADRCTailsitterController
    from phoenix_tailsitter_control.adrc_control import ADRCConfig

    node = SimpleNamespace(samples={'vehicle_attitude': (1_000_000_000, 27)})
    timeout = ADRCConfig().state_timeout_s
    assert timeout == .1
    assert ADRCTailsitterController._latest(node, 'vehicle_attitude', 1_100_000_000, timeout) == 27
    with pytest.raises(ValueError, match='missing or stale'):
        ADRCTailsitterController._latest(node, 'vehicle_attitude', 1_100_000_001, timeout)
