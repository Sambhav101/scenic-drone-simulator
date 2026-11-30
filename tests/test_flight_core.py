"""Hand-checkable tests for the pure parts of drone/flight_core.py (no Webots)."""

import math

import pytest

from drone.flight_core import clamp, default_control_config, limit_change, position_hold_commands, wrap_angle


def test_clamp_and_wrap():
    assert clamp(5, -1, 1) == 1 and clamp(-5, -1, 1) == -1 and clamp(0.3, -1, 1) == 0.3
    assert wrap_angle(3 * math.pi / 2) == pytest.approx(-math.pi / 2)


def test_limit_change_moves_at_most_the_step():
    assert limit_change(0.0, 5.0, 0.016) == pytest.approx(0.016)
    assert limit_change(1.0, 1.01, 0.016) == pytest.approx(1.01)


def test_push_toward_a_target_straight_ahead():
    # Drone facing +x (yaw 0), at rest, target 2 m ahead: push_forward = 1.5 * 2 = 3,
    # returned as pitch command -3 (negative = forward), no sideways push.
    pitch, roll = position_hold_commands((0, 0, 8), (0, 0, 0), 0.0, 2, 0, default_control_config())
    assert pitch == pytest.approx(-3) and roll == pytest.approx(0)


def test_push_uses_the_drone_frame():
    # Facing +y (yaw 90 degrees), the same world target at +x is to the drone's right:
    # left error = -2, so roll command = 1.5 * -2 = -3.
    pitch, roll = position_hold_commands((0, 0, 8), (0, 0, 0), math.pi / 2, 2, 0, default_control_config())
    assert pitch == pytest.approx(0, abs=1e-12) and roll == pytest.approx(-3)


def test_combined_push_is_limited_to_the_maximum_tilt():
    # 100 m ahead and 100 m left: each push 150, combined size limited to 8, so each 8 / sqrt(2).
    config = default_control_config()
    pitch, roll = position_hold_commands((0, 0, 8), (0, 0, 0), 0.0, 100, 100, config)
    assert math.hypot(pitch, roll) == pytest.approx(config["max_tilt_command"])
    assert -pitch == pytest.approx(roll)


def test_roll_push_scale_strengthens_only_the_sideways_push():
    config = {**default_control_config(), "roll_push_scale": 50 / 30}
    pitch, roll = position_hold_commands((0, 0, 8), (0, 0, 0), 0.0, 1, 1, config)
    assert pitch == pytest.approx(-1.5) and roll == pytest.approx(1.5 * 50 / 30)
