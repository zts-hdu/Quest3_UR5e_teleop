"""ROS-independent validation and controller-pose to twist conversion."""

from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Any, Mapping, Optional, Sequence, Tuple


Vector3 = Tuple[float, float, float]
Quaternion = Tuple[float, float, float, float]


class PacketError(ValueError):
    """Raised when an incoming teleoperation packet is invalid."""


@dataclass(frozen=True)
class TwistCommand:
    """Validated velocity output and its state-machine reason."""

    linear: Vector3 = (0.0, 0.0, 0.0)
    angular: Vector3 = (0.0, 0.0, 0.0)
    enabled: bool = False
    reason: str = "stopped"


@dataclass
class TeleopConfig:
    """Safety, mapping, and timing configuration."""

    frame_id: str = "base_link"
    hand: str = "right"
    trigger_threshold: float = 0.5
    watchdog_timeout: float = 0.2
    max_linear_speed: float = 0.08
    max_angular_speed: float = 0.3
    linear_scale: float = 1.0
    angular_scale: float = 1.0
    smoothing: float = 0.35
    max_pose_abs: float = 10.0
    min_sample_period: float = 0.004
    max_sample_period: float = 0.1


def _finite_number(value: Any, name: str) -> float:
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise PacketError(f"{name} must be a number")
    result = float(value)
    if not math.isfinite(result):
        raise PacketError(f"{name} must be finite")
    return result


def _object_vector(
    value: Any, keys: Sequence[str], name: str
) -> Tuple[float, ...]:
    if not isinstance(value, Mapping):
        raise PacketError(f"{name} must be an object")
    return tuple(
        _finite_number(value.get(key), f"{name}.{key}") for key in keys
    )


def _norm(vector: Sequence[float]) -> float:
    return math.sqrt(sum(component * component for component in vector))


def _clamp_norm(vector: Vector3, maximum: float) -> Vector3:
    length = _norm(vector)
    if length <= maximum or length <= 1e-12:
        return vector
    scale = maximum / length
    return tuple(  # type: ignore[return-value]
        component * scale for component in vector
    )


def _normalize_quaternion(quaternion: Quaternion) -> Quaternion:
    length = _norm(quaternion)
    if length < 1e-6:
        raise PacketError("pose.orientation quaternion has near-zero norm")
    if not 0.5 <= length <= 1.5:
        raise PacketError("pose.orientation quaternion norm is implausible")
    return tuple(  # type: ignore[return-value]
        component / length for component in quaternion
    )


def _quaternion_conjugate(quaternion: Quaternion) -> Quaternion:
    x, y, z, w = quaternion
    return (-x, -y, -z, w)


def _quaternion_multiply(a: Quaternion, b: Quaternion) -> Quaternion:
    ax, ay, az, aw = a
    bx, by, bz, bw = b
    return (
        aw * bx + ax * bw + ay * bz - az * by,
        aw * by - ax * bz + ay * bw + az * bx,
        aw * bz + ax * by - ay * bx + az * bw,
        aw * bw - ax * bx - ay * by - az * bz,
    )


def _angular_velocity(
    previous: Quaternion, current: Quaternion, dt: float
) -> Vector3:
    # q and -q describe the same rotation. Keep the shortest interpolation.
    if sum(a * b for a, b in zip(previous, current)) < 0.0:
        current = tuple(  # type: ignore[assignment]
            -component for component in current
        )
    delta = _normalize_quaternion(
        _quaternion_multiply(current, _quaternion_conjugate(previous))
    )
    x, y, z, w = delta
    if w < 0.0:
        x, y, z, w = -x, -y, -z, -w
    vector_length = math.sqrt(x * x + y * y + z * z)
    if vector_length < 1e-9:
        return (0.0, 0.0, 0.0)
    angle = 2.0 * math.atan2(vector_length, max(0.0, w))
    scale = angle / (vector_length * dt)
    return (x * scale, y * scale, z * scale)


def webxr_to_ros(vector: Vector3) -> Vector3:
    """Map WebXR (right, up, backward) into ROS (forward, left, up)."""
    x, y, z = vector
    return (-z, -x, y)


class TeleopController:
    """State machine implementing deadman, clutching, limits, and watchdog."""

    def __init__(self, config: Optional[TeleopConfig] = None) -> None:
        """Initialize a stopped controller with an optional configuration."""
        self.config = config or TeleopConfig()
        self.estop_latched = False
        self.last_packet_time: Optional[float] = None
        self.last_sequence: Optional[int] = None
        self._previous_position: Optional[Vector3] = None
        self._previous_orientation: Optional[Quaternion] = None
        self._previous_pose_time: Optional[float] = None
        self._filtered_linear: Vector3 = (0.0, 0.0, 0.0)
        self._filtered_angular: Vector3 = (0.0, 0.0, 0.0)
        self._command = TwistCommand()

    @property
    def command(self) -> TwistCommand:
        """Return the most recently computed command."""
        return self._command

    def stop(self, reason: str = "stopped") -> TwistCommand:
        """Set a zero command and discard the controller anchor."""
        self._clear_anchor()
        self._command = TwistCommand(reason=reason)
        return self._command

    def set_estop(self) -> TwistCommand:
        """Latch the software emergency stop and return a zero command."""
        self.estop_latched = True
        return self.stop("estop")

    def reset_estop(self) -> TwistCommand:
        """Clear the software emergency stop while remaining stopped."""
        self.estop_latched = False
        return self.stop("estop_reset")

    def command_for_time(self, now: float) -> TwistCommand:
        """Return the command, applying the receive watchdog at ``now``."""
        if (
            self.last_packet_time is None
            or now - self.last_packet_time > self.config.watchdog_timeout
        ):
            if self._command.enabled or self._previous_position is not None:
                return self.stop("watchdog")
        return self._command

    def process(self, packet: Any, now: float) -> TwistCommand:
        """Validate and process one decoded JSON packet."""
        if not isinstance(packet, Mapping):
            raise PacketError("packet must be a JSON object")
        packet_type = packet.get("type")

        if packet_type == "estop":
            self.last_packet_time = now
            return self.set_estop()
        if packet_type == "reset_estop":
            self.last_packet_time = now
            return self.reset_estop()
        if packet_type == "controller_state":
            return self._process_controller_state(packet, now)
        if packet_type == "twist":
            return self._process_direct_twist(packet, now)
        raise PacketError(f"unsupported packet type: {packet_type!r}")

    def _validate_common(self, packet: Mapping[str, Any], now: float) -> float:
        version = packet.get("version")
        if version != 2:
            raise PacketError("version must be 2")
        sequence = packet.get("seq")
        if (
            isinstance(sequence, bool)
            or not isinstance(sequence, int)
            or sequence < 0
        ):
            raise PacketError("seq must be a non-negative integer")
        gain = _finite_number(packet.get("gain", 1.0), "gain")
        if not 0.0 <= gain <= 1.0:
            raise PacketError("gain must be between 0 and 1")
        self.last_sequence = sequence
        self.last_packet_time = now
        return gain

    def _process_controller_state(
        self, packet: Mapping[str, Any], now: float
    ) -> TwistCommand:
        gain = self._validate_common(packet, now)
        if self.estop_latched:
            return self.stop("estop")

        if packet.get("handedness") != self.config.hand:
            return self.stop("wrong_hand")
        if packet.get("tracking") is not True:
            return self.stop("tracking_lost")
        if packet.get("enable") is not True:
            return self.stop("disabled")

        buttons = packet.get("buttons")
        if not isinstance(buttons, Mapping):
            raise PacketError("buttons must be an object")
        trigger = _finite_number(buttons.get("trigger"), "buttons.trigger")
        if not 0.0 <= trigger <= 1.0:
            raise PacketError("buttons.trigger must be between 0 and 1")
        if trigger <= self.config.trigger_threshold:
            return self.stop("deadman_released")

        pose = packet.get("pose")
        if not isinstance(pose, Mapping):
            raise PacketError("pose must be an object")
        position = _object_vector(
            pose.get("position"), ("x", "y", "z"), "pose.position"
        )
        if any(
            abs(component) > self.config.max_pose_abs
            for component in position
        ):
            raise PacketError("pose.position is outside the plausible range")
        orientation = _normalize_quaternion(
            _object_vector(
                pose.get("orientation"),
                ("x", "y", "z", "w"),
                "pose.orientation",
            )
        )

        if (
            self._previous_position is None
            or self._previous_orientation is None
            or self._previous_pose_time is None
        ):
            self._set_anchor(position, orientation, now)
            self._command = TwistCommand(reason="anchored")
            return self._command

        dt = now - self._previous_pose_time
        if dt < self.config.min_sample_period:
            return self._command
        if dt > self.config.max_sample_period:
            self._set_anchor(position, orientation, now)
            self._command = TwistCommand(reason="reanchored")
            return self._command

        web_linear = tuple(
            (current - previous) / dt
            for current, previous in zip(position, self._previous_position)
        )
        web_angular = _angular_velocity(
            self._previous_orientation, orientation, dt
        )
        self._set_anchor(position, orientation, now)

        linear = tuple(
            value * self.config.linear_scale * gain
            for value in webxr_to_ros(web_linear)  # type: ignore[arg-type]
        )
        angular = tuple(
            value * self.config.angular_scale * gain
            for value in webxr_to_ros(web_angular)
        )
        linear = _clamp_norm(  # type: ignore[arg-type]
            linear, self.config.max_linear_speed
        )
        angular = _clamp_norm(  # type: ignore[arg-type]
            angular, self.config.max_angular_speed
        )
        linear, angular = self._smooth(linear, angular)
        self._command = TwistCommand(linear, angular, True, "controller")
        return self._command

    def _process_direct_twist(
        self, packet: Mapping[str, Any], now: float
    ) -> TwistCommand:
        gain = self._validate_common(packet, now)
        self._clear_anchor()
        if self.estop_latched:
            return self.stop("estop")
        if packet.get("enable") is not True:
            return self.stop("disabled")
        linear = _object_vector(
            packet.get("linear"), ("x", "y", "z"), "linear"
        )
        angular = _object_vector(
            packet.get("angular"), ("x", "y", "z"), "angular"
        )
        linear = _clamp_norm(
            tuple(value * gain for value in linear),  # type: ignore[arg-type]
            self.config.max_linear_speed,
        )
        angular = _clamp_norm(
            tuple(value * gain for value in angular),  # type: ignore[arg-type]
            self.config.max_angular_speed,
        )
        self._command = TwistCommand(  # type: ignore[arg-type]
            linear, angular, True, "manual"
        )
        return self._command

    def _set_anchor(
        self, position: Vector3, orientation: Quaternion, now: float
    ) -> None:
        self._previous_position = position
        self._previous_orientation = orientation
        self._previous_pose_time = now

    def _clear_anchor(self) -> None:
        self._previous_position = None
        self._previous_orientation = None
        self._previous_pose_time = None
        self._filtered_linear = (0.0, 0.0, 0.0)
        self._filtered_angular = (0.0, 0.0, 0.0)

    def _smooth(
        self, linear: Vector3, angular: Vector3
    ) -> Tuple[Vector3, Vector3]:
        alpha = min(1.0, max(0.0, self.config.smoothing))
        self._filtered_linear = tuple(
            alpha * current + (1.0 - alpha) * previous
            for current, previous in zip(linear, self._filtered_linear)
        )  # type: ignore[assignment]
        self._filtered_angular = tuple(
            alpha * current + (1.0 - alpha) * previous
            for current, previous in zip(angular, self._filtered_angular)
        )  # type: ignore[assignment]
        return self._filtered_linear, self._filtered_angular
