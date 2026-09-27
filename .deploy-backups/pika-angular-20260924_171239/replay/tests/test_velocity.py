"""Pure velocity adaptation contracts using real ROS message classes."""

from __future__ import annotations

import math

from builtin_interfaces.msg import Time
from geometry_msgs.msg import TwistStamped
import pytest

from pika_realman_replay.velocity import adapt_velocity, relative_delay_sec


def _twist(
    *,
    frame: str = "l/base_link",
    linear: tuple[float, float, float] = (0.0, 0.0, 0.0),
    angular: tuple[float, float, float] = (0.0, 0.0, 0.0),
    stamp: Time | None = None,
) -> TwistStamped:
    message = TwistStamped()
    message.header.frame_id = frame
    if stamp is not None:
        message.header.stamp.sec = stamp.sec
        message.header.stamp.nanosec = stamp.nanosec
    message.twist.linear.x, message.twist.linear.y, message.twist.linear.z = linear
    message.twist.angular.x, message.twist.angular.y, message.twist.angular.z = angular
    return message


def _vector(vector: object) -> tuple[float, float, float]:
    return vector.x, vector.y, vector.z  # type: ignore[attr-defined]


def test_adaptation_maps_under_limit_vectors_into_a_fresh_target_message():
    """Catches returning or mutating the recorded message when no clamp is needed."""
    source_stamp = Time(sec=2, nanosec=9)
    publication_stamp = Time(sec=100, nanosec=25)
    source = _twist(
        linear=(0.3, -0.4, 0.0), angular=(0.0, 0.0, -0.2), stamp=source_stamp
    )

    adapted = adapt_velocity(
        source, "l/base_link", "l/work/pikabase", publication_stamp, 1.0, 0.25
    )

    assert adapted.message is not source
    assert adapted.message.header is not source.header
    assert adapted.message.header.stamp is not source.header.stamp
    assert adapted.message.header.stamp is not publication_stamp
    assert _vector(adapted.message.twist.linear) == pytest.approx((0.3, -0.4, 0.0))
    assert _vector(adapted.message.twist.angular) == pytest.approx((0.0, 0.0, -0.2))
    assert adapted.message.header.frame_id == "l/work/pikabase"
    assert (adapted.message.header.stamp.sec, adapted.message.header.stamp.nanosec) == (100, 25)
    assert adapted.linear_clamped is False
    assert adapted.angular_clamped is False
    assert source.header.frame_id == "l/base_link"
    assert (source.header.stamp.sec, source.header.stamp.nanosec) == (2, 9)


def test_adaptation_proportionally_clamps_linear_and_angular_vectors_independently():
    """Catches component clipping or one vector limit affecting the other vector."""
    adapted = adapt_velocity(
        _twist(linear=(3.0, 4.0, 0.0), angular=(0.0, 0.0, 0.5)),
        "l/base_link",
        "l/work/pikabase",
        Time(sec=100, nanosec=25),
        1.0,
        0.25,
    )

    assert _vector(adapted.message.twist.linear) == pytest.approx((0.6, 0.8, 0.0))
    assert _vector(adapted.message.twist.angular) == pytest.approx((0.0, 0.0, 0.25))
    assert adapted.linear_clamped is True
    assert adapted.angular_clamped is True


def test_adaptation_preserves_vectors_exactly_on_each_limit_boundary():
    """Catches treating a vector exactly at its configured norm limit as clamped."""
    adapted = adapt_velocity(
        _twist(linear=(0.6, 0.8, 0.0), angular=(0.0, 0.0, -0.25)),
        "l/base_link",
        "l/work/pikabase",
        Time(),
        1.0,
        0.25,
    )

    assert _vector(adapted.message.twist.linear) == pytest.approx((0.6, 0.8, 0.0))
    assert _vector(adapted.message.twist.angular) == pytest.approx((0.0, 0.0, -0.25))
    assert adapted.linear_clamped is False
    assert adapted.angular_clamped is False


def test_adaptation_handles_zero_vectors_without_division_or_direction_change():
    """Catches zero-vector division errors or accidental nonzero command output."""
    adapted = adapt_velocity(
        _twist(), "l/base_link", "l/work/pikabase", Time(), 1.0, 0.25
    )

    assert _vector(adapted.message.twist.linear) == (0.0, 0.0, 0.0)
    assert _vector(adapted.message.twist.angular) == (0.0, 0.0, 0.0)
    assert not adapted.linear_clamped
    assert not adapted.angular_clamped


def test_adaptation_rejects_a_record_from_the_wrong_frame():
    """Catches remapping a velocity whose recorded coordinate frame is unverified."""
    with pytest.raises(ValueError, match="frame"):
        adapt_velocity(_twist(frame="r/base_link"), "l/base_link", "l/work/pikabase", Time(), 1.0, 0.25)


@pytest.mark.parametrize("component", ["linear.x", "linear.y", "linear.z", "angular.x", "angular.y", "angular.z"])
@pytest.mark.parametrize("invalid", [math.nan, math.inf, -math.inf])
def test_adaptation_rejects_every_nonfinite_velocity_component(component: str, invalid: float):
    """Catches a NaN or infinity component bypassing the publication boundary."""
    source = _twist()
    vector_name, attribute = component.split(".")
    setattr(getattr(source.twist, vector_name), attribute, invalid)

    with pytest.raises(ValueError, match="finite"):
        adapt_velocity(source, "l/base_link", "l/work/pikabase", Time(), 1.0, 0.25)


@pytest.mark.parametrize("limit", [0, -1.0, math.nan, math.inf, -math.inf, True, False])
def test_adaptation_rejects_invalid_linear_limit(limit: object):
    """Catches accepting a nonpositive, nonfinite, or boolean linear safety limit."""
    with pytest.raises(ValueError, match="linear.*limit"):
        adapt_velocity(_twist(), "l/base_link", "l/work/pikabase", Time(), limit, 0.25)  # type: ignore[arg-type]


@pytest.mark.parametrize("limit", [0, -1.0, math.nan, math.inf, -math.inf, True, False])
def test_adaptation_rejects_invalid_angular_limit(limit: object):
    """Catches accepting a nonpositive, nonfinite, or boolean angular safety limit."""
    with pytest.raises(ValueError, match="angular.*limit"):
        adapt_velocity(_twist(), "l/base_link", "l/work/pikabase", Time(), 1.0, limit)  # type: ignore[arg-type]


def test_relative_delay_keeps_equal_recorded_timestamps_at_zero():
    """Catches delaying a record with the same nanosecond timestamp as the first record."""
    assert relative_delay_sec(7_000_000_001, 7_000_000_001) == 0.0


def test_relative_delay_preserves_integer_nanosecond_precision():
    """Catches millisecond conversion or rounding of positive recorded-time offsets."""
    assert relative_delay_sec(1_000_000_000, 1_000_000_001) == pytest.approx(1e-9)
    assert relative_delay_sec(2, 3_000_000_005) == pytest.approx(3.000000003)


def test_relative_delay_rejects_a_negative_recorded_time_delta():
    """Catches replay scheduling a record before its stream's first timestamp."""
    with pytest.raises(ValueError, match="before"):
        relative_delay_sec(20, 19)
