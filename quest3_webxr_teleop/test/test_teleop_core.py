"""Tests for the ROS-independent teleoperation safety state machine."""

import math

import pytest

from quest3_webxr_teleop.teleop_core import (
    PacketError,
    TeleopConfig,
    TeleopController,
    webxr_to_ros,
)


def packet(
    seq=1,
    position=(0.0, 1.0, -0.5),
    orientation=(0.0, 0.0, 0.0, 1.0),
    trigger=1.0,
    enable=True,
):
    return {
        "version": 2,
        "type": "controller_state",
        "seq": seq,
        "handedness": "right",
        "tracking": True,
        "enable": enable,
        "gain": 1.0,
        "pose": {
            "position": dict(zip(("x", "y", "z"), position)),
            "orientation": dict(zip(("x", "y", "z", "w"), orientation)),
        },
        "buttons": {"trigger": trigger},
    }


def test_webxr_axis_mapping():
    assert webxr_to_ros((1.0, 2.0, 3.0)) == (-3.0, -1.0, 2.0)


def test_first_enabled_sample_only_anchors():
    controller = TeleopController()
    result = controller.process(packet(), 10.0)
    assert not result.enabled
    assert result.reason == "anchored"


def test_motion_is_mapped_and_clamped():
    controller = TeleopController(TeleopConfig(smoothing=1.0))
    controller.process(packet(), 10.0)
    result = controller.process(
        packet(seq=2, position=(0.02, 1.0, -0.5)), 10.02
    )
    assert result.enabled
    assert result.linear == pytest.approx((0.0, -0.08, 0.0))
    assert math.sqrt(sum(v * v for v in result.linear)) <= 0.08


def test_trigger_release_and_watchdog_stop():
    controller = TeleopController(TeleopConfig(smoothing=1.0))
    controller.process(packet(), 1.0)
    moving = controller.process(
        packet(seq=2, position=(0.0, 1.01, -0.5)), 1.02
    )
    assert moving.enabled
    released = controller.process(packet(seq=3, trigger=0.2), 1.04)
    assert not released.enabled
    assert released.reason == "deadman_released"

    controller.process(packet(seq=4), 2.0)
    controller.process(packet(seq=5, position=(0.0, 1.01, -0.5)), 2.02)
    timed_out = controller.command_for_time(2.23)
    assert not timed_out.enabled
    assert timed_out.reason == "watchdog"


def test_estop_latches_until_reset():
    controller = TeleopController()
    controller.process({"type": "estop"}, 1.0)
    assert controller.estop_latched
    assert controller.process(packet(), 1.02).reason == "estop"
    controller.process({"type": "reset_estop"}, 1.03)
    assert not controller.estop_latched


@pytest.mark.parametrize(
    "bad_position",
    [
        (float("nan"), 0.0, 0.0),
        (float("inf"), 0.0, 0.0),
        (1000000.0, 0.0, 0.0),
    ],
)
def test_bad_pose_is_rejected(bad_position):
    controller = TeleopController()
    with pytest.raises(PacketError):
        controller.process(packet(position=bad_position), 1.0)


def test_direct_twist_is_limited():
    controller = TeleopController()
    result = controller.process(
        {
            "version": 2,
            "type": "twist",
            "seq": 1,
            "enable": True,
            "gain": 1.0,
            "linear": {"x": 100.0, "y": 0.0, "z": 0.0},
            "angular": {"x": 0.0, "y": 0.0, "z": 100.0},
        },
        1.0,
    )
    assert result.linear == (0.08, 0.0, 0.0)
    assert result.angular == (0.0, 0.0, 0.3)
