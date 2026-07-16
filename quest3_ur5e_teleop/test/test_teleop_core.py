"""Tests for the ROS-independent teleoperation safety state machine."""

import math

import pytest

from quest3_ur5e_teleop.teleop_core import (
    PacketError,
    TeleopConfig,
    TeleopController,
    webxr_to_ros,
)
from quest3_ur5e_teleop.gripper import (
    GripperConfig,
    SerialGripper,
    trigger_to_position,
)


def packet(
    seq=1,
    position=(0.0, 1.0, -0.5),
    orientation=(0.0, 0.0, 0.0, 1.0),
    trigger=1.0,
    squeeze=1.0,
    enable=True,
    timestamp_ms=None,
):
    result = {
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
        "buttons": {"trigger": trigger, "squeeze": squeeze},
    }
    if timestamp_ms is not None:
        result["timestamp_ms"] = timestamp_ms
    return result


def test_webxr_axis_mapping():
    assert webxr_to_ros((1.0, 2.0, 3.0)) == (-3.0, -1.0, 2.0)


def test_trigger_maps_to_proportional_gripper_position():
    assert trigger_to_position(0.0, 0.05, 0, 255) == 0
    assert trigger_to_position(0.05, 0.05, 0, 255) == 0
    assert trigger_to_position(1.0, 0.05, 0, 255) == 255
    assert trigger_to_position(0.525, 0.05, 0, 255) == pytest.approx(128, abs=1)


def test_trigger_mapping_allows_reversed_gripper_limits():
    assert trigger_to_position(0.0, 0.05, 255, 0) == 255
    assert trigger_to_position(1.0, 0.05, 255, 0) == 0


class DummyLogger:
    def info(self, message):
        pass

    def warning(self, message):
        pass

    def error(self, message):
        pass


def test_gripper_set_position_updates_state_without_toggle(monkeypatch):
    config = GripperConfig(enabled=True, position_min_delta=3)
    gripper = SerialGripper(config, DummyLogger())
    sent = []
    gripper._serial = object()
    monkeypatch.setattr(gripper, "_robotiq_move", sent.append)

    assert gripper.set_position(128, force=True)
    assert sent == [128]
    assert gripper.position == 128
    assert gripper.closed is True

    assert not gripper.set_position(129)
    assert sent == [128]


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
    assert result.linear == pytest.approx((0.0, -0.02, 0.0))
    assert math.sqrt(sum(v * v for v in result.linear)) <= 0.08


def test_pose_delta_linear_feedforward_reduces_fast_motion_lag():
    controller = TeleopController(
        TeleopConfig(
            smoothing=1.0,
            max_linear_speed=10.0,
            linear_velocity_feedforward=0.04,
        )
    )
    controller.process(packet(timestamp_ms=1000.0), 10.0)
    slow = controller.process(
        packet(seq=2, position=(0.01, 1.0, -0.5), timestamp_ms=1020.0),
        10.02,
    )
    fast = controller.process(
        packet(seq=3, position=(0.03, 1.0, -0.5), timestamp_ms=1040.0),
        10.04,
    )

    assert slow.linear == pytest.approx((0.0, -0.03, 0.0))
    assert fast.linear == pytest.approx((0.0, -0.07, 0.0))


def test_base_yaw_offset_rotates_linear_and_angular_together():
    controller = TeleopController(
        TeleopConfig(
            smoothing=1.0,
            base_yaw_offset=math.pi / 2.0,
            max_angular_speed=1.0,
        )
    )
    controller.process(packet(), 10.0)
    half_angle = math.pi / 8.0
    result = controller.process(
        packet(
            seq=2,
            position=(0.02, 1.0, -0.5),
            orientation=(math.sin(half_angle), 0.0, 0.0, math.cos(half_angle)),
        ),
        10.02,
    )
    assert result.linear == pytest.approx((0.02, 0.0, 0.0))
    assert result.angular == pytest.approx((math.pi / 4.0, 0.0, 0.0))


def test_squeeze_release_and_watchdog_stop():
    controller = TeleopController(TeleopConfig(smoothing=1.0))
    controller.process(packet(), 1.0)
    moving = controller.process(
        packet(seq=2, position=(0.0, 1.01, -0.5)), 1.02
    )
    assert moving.enabled
    released = controller.process(packet(seq=3, squeeze=0.2), 1.04)
    assert not released.enabled
    assert released.reason == "deadman_released"

    controller.process(packet(seq=4), 2.0)
    controller.process(packet(seq=5, position=(0.0, 1.01, -0.5)), 2.02)
    timed_out = controller.command_for_time(2.23)
    assert not timed_out.enabled
    assert timed_out.reason == "watchdog"


def test_rotation_from_controller_pose_delta():
    controller = TeleopController(
        TeleopConfig(smoothing=1.0, max_angular_speed=1.0)
    )
    controller.process(packet(), 1.0)
    half_angle = math.pi / 8.0
    result = controller.process(
        packet(
            seq=2,
            orientation=(0.0, math.sin(half_angle), 0.0, math.cos(half_angle)),
        ),
        1.02,
    )
    assert result.enabled
    assert result.angular == pytest.approx((0.0, 0.0, math.pi / 4.0))


def test_pose_delta_angular_feedforward_reduces_fast_rotation_lag():
    half_angle_1 = math.pi / 16.0
    half_angle_2 = math.pi / 8.0
    controller = TeleopController(
        TeleopConfig(
            smoothing=1.0,
            max_angular_speed=10.0,
            angular_velocity_feedforward=0.04,
        )
    )
    controller.process(packet(timestamp_ms=1000.0), 10.0)
    slow = controller.process(
        packet(
            seq=2,
            orientation=(0.0, math.sin(half_angle_1), 0.0, math.cos(half_angle_1)),
            timestamp_ms=1020.0,
        ),
        10.02,
    )
    fast = controller.process(
        packet(
            seq=3,
            orientation=(0.0, math.sin(half_angle_2), 0.0, math.cos(half_angle_2)),
            timestamp_ms=1040.0,
        ),
        10.04,
    )

    assert slow.angular[2] > math.pi / 8.0
    assert fast.angular[2] > math.pi / 4.0


def test_velocity_mode_uses_client_timestamp_when_available():
    controller = TeleopController(
        TeleopConfig(control_mode="velocity", smoothing=1.0)
    )
    controller.process(packet(timestamp_ms=1000.0), 10.0)
    result = controller.process(
        packet(seq=2, position=(0.02, 1.0, -0.5), timestamp_ms=1020.0),
        10.5,
    )
    assert result.enabled
    assert result.linear == pytest.approx((0.0, -0.08, 0.0))


def test_estop_latches_until_reset():
    controller = TeleopController()
    controller.process({"type": "estop"}, 1.0)
    assert controller.estop_latched
    assert controller.process(packet(), 1.02).reason == "estop"
    controller.process({"type": "reset_estop"}, 1.03)
    assert not controller.estop_latched


def test_base_calibration_from_identity_controller_orientation():
    controller = TeleopController()
    result = controller.process(
        {
            "version": 2,
            "type": "calibrate_base",
            "seq": 1,
            "handedness": "right",
            "gain": 1.0,
            "pose": {
                "position": {"x": 0.0, "y": 0.0, "z": 0.0},
                "orientation": {"x": 0.0, "y": 0.0, "z": 0.0, "w": 1.0},
            },
        },
        1.0,
    )
    assert result.reason == "base_calibrated"
    assert controller.base_yaw_offset == pytest.approx(0.0)
    assert controller.base_calibration == "yaw"


def test_three_point_base_calibration_maps_vectors_directly():
    controller = TeleopController(TeleopConfig(smoothing=1.0))
    result = controller.process(
        {
            "version": 2,
            "type": "calibrate_base_points",
            "seq": 1,
            "handedness": "right",
            "gain": 1.0,
            "points": {
                "origin": {"x": 0.0, "y": 0.0, "z": 0.0},
                "x": {"x": 1.0, "y": 0.0, "z": 0.0},
                "y": {"x": 0.0, "y": 1.0, "z": 0.0},
            },
        },
        1.0,
    )
    assert result.reason == "base_points_calibrated"
    assert controller.base_calibration == "three_point"

    controller.process(packet(position=(0.0, 0.0, 0.0), seq=2), 2.0)
    moved = controller.process(packet(position=(0.02, 0.0, 0.0), seq=3), 2.02)
    assert moved.linear == pytest.approx((0.02, 0.0, 0.0))


def test_three_point_base_calibration_matches_legacy_mapping_when_points_match():
    controller = TeleopController(TeleopConfig(smoothing=1.0))
    controller.process(
        {
            "version": 2,
            "type": "calibrate_base_points",
            "seq": 1,
            "handedness": "right",
            "gain": 1.0,
            "points": {
                "origin": {"x": 0.0, "y": 0.0, "z": 0.0},
                "x": {"x": 0.0, "y": 0.0, "z": -1.0},
                "y": {"x": -1.0, "y": 0.0, "z": 0.0},
            },
        },
        1.0,
    )
    controller.process(packet(position=(0.0, 0.0, 0.0), seq=2), 2.0)
    moved = controller.process(packet(position=(0.02, 0.0, 0.0), seq=3), 2.02)
    assert moved.linear == pytest.approx((0.0, -0.02, 0.0))


def test_three_point_base_calibration_rejects_collinear_points():
    controller = TeleopController()
    with pytest.raises(PacketError):
        controller.process(
            {
                "version": 2,
                "type": "calibrate_base_points",
                "seq": 1,
                "handedness": "right",
                "gain": 1.0,
                "points": {
                    "origin": {"x": 0.0, "y": 0.0, "z": 0.0},
                    "x": {"x": 1.0, "y": 0.0, "z": 0.0},
                    "y": {"x": 2.0, "y": 0.0, "z": 0.0},
                },
            },
            1.0,
        )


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
