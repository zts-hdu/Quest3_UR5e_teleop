"""ROS 2 node serving WebXR and publishing MoveIt Servo twist commands."""

from __future__ import annotations

from pathlib import Path
import threading
import time
from typing import Any, Dict, Optional

from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import TwistStamped
import rclpy
from rclpy.node import Node

from .gripper import GripperConfig, SerialGripper, trigger_to_position
from .lerobot_recorder import CameraConfig, LeRobotRecorder, RecorderConfig
from .teleop_core import PacketError, TeleopConfig, TeleopController
from .web_server import WebServer


class Quest3WebXRTeleop(Node):
    """Own the web server, safety state machine, and Servo publisher."""

    def __init__(self) -> None:
        """Initialize parameters, publisher, timer, and web server."""
        super().__init__("quest3_ur5e_teleop")
        self._declare_parameters()

        config = TeleopConfig(
            frame_id=str(self.get_parameter("frame_id").value),
            hand=str(self.get_parameter("hand").value),
            control_mode=str(self.get_parameter("control_mode").value),
            deadman_button=str(self.get_parameter("deadman_button").value),
            trigger_threshold=float(self.get_parameter("trigger_threshold").value),
            watchdog_timeout=float(self.get_parameter("watchdog_timeout").value),
            max_linear_speed=float(self.get_parameter("max_linear_speed").value),
            max_angular_speed=float(self.get_parameter("max_angular_speed").value),
            linear_scale=float(self.get_parameter("linear_scale").value),
            angular_scale=float(self.get_parameter("angular_scale").value),
            rotation_enabled=bool(self.get_parameter("rotation_enabled").value),
            base_yaw_offset=float(self.get_parameter("base_yaw_offset").value),
            use_client_timestamps=bool(
                self.get_parameter("use_client_timestamps").value
            ),
            smoothing=float(self.get_parameter("smoothing").value),
            linear_velocity_feedforward=float(
                self.get_parameter("linear_velocity_feedforward").value
            ),
            angular_velocity_feedforward=float(
                self.get_parameter("angular_velocity_feedforward").value
            ),
            linear_deadband=float(self.get_parameter("linear_deadband").value),
            angular_deadband=float(self.get_parameter("angular_deadband").value),
        )
        self._validate_config(config)
        self._controller = TeleopController(config)
        self._gripper = SerialGripper(self._gripper_config(), self.get_logger())
        self._recorder = self._recorder_config()
        self._last_gripper_pressed = False
        self._gripper.start()
        self._lock = threading.Lock()
        self._owner: Optional[str] = None
        self._last_reason = ""

        topic = str(self.get_parameter("command_topic").value)
        self._publisher = self.create_publisher(TwistStamped, topic, 10)
        publish_rate = float(self.get_parameter("publish_rate").value)
        self._timer = self.create_timer(1.0 / publish_rate, self._publish)

        share = Path(get_package_share_directory("quest3_ur5e_teleop"))
        self._server = WebServer(
            host=str(self.get_parameter("server_host").value),
            port=int(self.get_parameter("server_port").value),
            web_root=share / "web",
            packet_callback=self._on_packet,
            disconnect_callback=self._on_disconnect,
            recorder=self._recorder,
            certfile=str(self.get_parameter("certfile").value),
            keyfile=str(self.get_parameter("keyfile").value),
        )
        self._server.start()
        scheme = "https" if self._server.secure else "http"
        port = int(self.get_parameter("server_port").value)
        self.get_logger().info(f"Quest 3 page ready at {scheme}://<PC-IP>:{port}/")
        if not self._server.secure:
            self.get_logger().warning(
                "HTTP mode is for desktop tests only; " "Quest WebXR requires HTTPS."
            )
        self.get_logger().info(
            f"Publishing {topic} in frame {config.frame_id}; "
            f"deadman={config.hand}.{config.deadman_button}>{config.trigger_threshold:.2f}, "
            f"mode={config.control_mode}, rotation={config.rotation_enabled}, "
            f"base_yaw={config.base_yaw_offset:.3f}rad, "
            f"watchdog={config.watchdog_timeout:.3f}s"
        )

    def _declare_parameters(self) -> None:
        self.declare_parameter("server_host", "0.0.0.0")
        self.declare_parameter("server_port", 8443)
        self.declare_parameter("certfile", "")
        self.declare_parameter("keyfile", "")
        self.declare_parameter("command_topic", "/servo_node/delta_twist_cmds")
        self.declare_parameter("frame_id", "base_link")
        self.declare_parameter("hand", "right")
        self.declare_parameter("control_mode", "pose_delta")
        self.declare_parameter("deadman_button", "squeeze")
        self.declare_parameter("publish_rate", 50.0)
        self.declare_parameter("watchdog_timeout", 0.2)
        self.declare_parameter("trigger_threshold", 0.5)
        self.declare_parameter("max_linear_speed", 0.03)
        self.declare_parameter("max_angular_speed", 0.12)
        self.declare_parameter("linear_scale", 1.0)
        self.declare_parameter("angular_scale", 1.0)
        self.declare_parameter("rotation_enabled", True)
        self.declare_parameter("base_yaw_offset", 0.0)
        self.declare_parameter("use_client_timestamps", True)
        self.declare_parameter("smoothing", 0.35)
        self.declare_parameter("linear_velocity_feedforward", 0.02)
        self.declare_parameter("angular_velocity_feedforward", 0.01)
        self.declare_parameter("linear_deadband", 0.002)
        self.declare_parameter("angular_deadband", 0.015)
        self.declare_parameter("gripper_enabled", False)
        self.declare_parameter("gripper_protocol", "robotiq_2f")
        self.declare_parameter("gripper_port", "/dev/ttyUSB0")
        self.declare_parameter("gripper_baudrate", 115200)
        self.declare_parameter("gripper_slave_id", 9)
        self.declare_parameter("gripper_trigger_threshold", 0.5)
        self.declare_parameter("gripper_mode", "toggle")
        self.declare_parameter("gripper_open_position", 0)
        self.declare_parameter("gripper_close_position", 255)
        self.declare_parameter("gripper_position_min_delta", 3)
        self.declare_parameter("gripper_speed", 128)
        self.declare_parameter("gripper_force", 80)
        self.declare_parameter("gripper_min_interval", 0.15)
        self.declare_parameter("gripper_activate_on_start", True)
        self.declare_parameter("gripper_open_on_start", False)
        self.declare_parameter("gripper_serial_open_command", "")
        self.declare_parameter("gripper_serial_close_command", "")
        self.declare_parameter("lerobot_enabled", True)
        self.declare_parameter("lerobot_root", "/home/robot/quest_ur5e_ws/lerobot_datasets")
        self.declare_parameter("lerobot_repo_id", "local/quest3_ur5e")
        self.declare_parameter("lerobot_fps", 30.0)
        self.declare_parameter("lerobot_robot_type", "ur5e_quest3_webxr")
        self.declare_parameter("camera_device", "auto")
        self.declare_parameter("camera_width", 640)
        self.declare_parameter("camera_height", 480)
        self.declare_parameter("camera_fps", 30.0)
        self.declare_parameter("camera_jpeg_quality", 82)

    def _gripper_config(self) -> GripperConfig:
        return GripperConfig(
            enabled=bool(self.get_parameter("gripper_enabled").value),
            protocol=str(self.get_parameter("gripper_protocol").value),
            port=str(self.get_parameter("gripper_port").value),
            baudrate=int(self.get_parameter("gripper_baudrate").value),
            slave_id=int(self.get_parameter("gripper_slave_id").value),
            trigger_threshold=float(
                self.get_parameter("gripper_trigger_threshold").value
            ),
            mode=str(self.get_parameter("gripper_mode").value),
            open_position=int(self.get_parameter("gripper_open_position").value),
            close_position=int(self.get_parameter("gripper_close_position").value),
            position_min_delta=int(
                self.get_parameter("gripper_position_min_delta").value
            ),
            speed=int(self.get_parameter("gripper_speed").value),
            force=int(self.get_parameter("gripper_force").value),
            min_interval=float(self.get_parameter("gripper_min_interval").value),
            activate_on_start=bool(
                self.get_parameter("gripper_activate_on_start").value
            ),
            open_on_start=bool(self.get_parameter("gripper_open_on_start").value),
            serial_open_command=str(
                self.get_parameter("gripper_serial_open_command").value
            ),
            serial_close_command=str(
                self.get_parameter("gripper_serial_close_command").value
            ),
        )

    def _recorder_config(self) -> Optional[LeRobotRecorder]:
        if not bool(self.get_parameter("lerobot_enabled").value):
            return None
        recorder_config = RecorderConfig(
            root=str(self.get_parameter("lerobot_root").value),
            repo_id=str(self.get_parameter("lerobot_repo_id").value),
            fps=float(self.get_parameter("lerobot_fps").value),
            robot_type=str(self.get_parameter("lerobot_robot_type").value),
        )
        camera_config = CameraConfig(
            device=str(self.get_parameter("camera_device").value),
            width=int(self.get_parameter("camera_width").value),
            height=int(self.get_parameter("camera_height").value),
            fps=float(self.get_parameter("camera_fps").value),
            jpeg_quality=int(self.get_parameter("camera_jpeg_quality").value),
        )
        return LeRobotRecorder(recorder_config, camera_config, self.get_logger())

    @staticmethod
    def _validate_config(config: TeleopConfig) -> None:
        if config.hand not in ("left", "right"):
            raise ValueError("hand must be 'left' or 'right'")
        if config.control_mode not in ("pose_delta", "velocity"):
            raise ValueError("control_mode must be 'pose_delta' or 'velocity'")
        if config.deadman_button not in ("trigger", "squeeze"):
            raise ValueError("deadman_button must be 'trigger' or 'squeeze'")
        if config.watchdog_timeout <= 0.0:
            raise ValueError("watchdog_timeout must be positive")
        if config.max_linear_speed <= 0.0:
            raise ValueError("max_linear_speed must be positive")
        if config.max_angular_speed <= 0.0:
            raise ValueError("max_angular_speed must be positive")
        if config.linear_velocity_feedforward < 0.0:
            raise ValueError("linear_velocity_feedforward must be non-negative")
        if config.angular_velocity_feedforward < 0.0:
            raise ValueError("angular_velocity_feedforward must be non-negative")

    def _on_packet(self, client_id: str, packet: Any) -> Dict[str, Any]:
        packet_type = packet.get("type") if isinstance(packet, dict) else None
        with self._lock:
            # Any connected client may always stop the robot.
            if packet_type == "estop":
                command = self._controller.process(packet, time.monotonic())
            else:
                if self._owner is None:
                    self._owner = client_id
                    self.get_logger().info(f"Control acquired by client {client_id[:8]}")
                if self._owner != client_id:
                    return {
                        "type": "error",
                        "code": "busy",
                        "message": ("another browser owns teleoperation control"),
                    }
                try:
                    command = self._controller.process(packet, time.monotonic())
                    self._update_gripper(packet)
                    if (
                        self._recorder is not None
                        and isinstance(packet, dict)
                        and packet.get("type") == "controller_state"
                    ):
                        self._recorder.record_sample(
                            packet, command, bool(self._gripper.closed)
                        )
                except PacketError as error:
                    self._controller.stop("invalid_packet")
                    self.get_logger().warning(f"Rejected packet: {error}")
                    return {
                        "type": "error",
                        "code": "invalid_packet",
                        "message": str(error),
                    }
        return {
            "type": "ack",
            "seq": self._controller.last_sequence,
            "enabled": command.enabled,
            "reason": command.reason,
            "estop": self._controller.estop_latched,
            "gripper_closed": self._gripper.closed,
            "gripper_position": self._gripper.position,
            "base_yaw_offset": self._controller.base_yaw_offset,
            "base_calibration": self._controller.base_calibration,
        }

    def _update_gripper(self, packet: Any) -> None:
        if not self._gripper.enabled:
            return
        if not isinstance(packet, dict) or packet.get("type") != "controller_state":
            return
        if packet.get("handedness") != self._controller.config.hand:
            return
        if packet.get("tracking") is not True or packet.get("enable") is not True:
            return
        if self._controller.estop_latched:
            return
        buttons = packet.get("buttons")
        if not isinstance(buttons, dict):
            return
        try:
            trigger = float(buttons.get("trigger", 0.0))
        except (TypeError, ValueError):
            return
        pressed = trigger > self._gripper.config.trigger_threshold
        mode = self._gripper.config.mode
        try:
            if mode == "hold":
                self._gripper.set_closed(pressed)
            elif mode == "toggle":
                if pressed and not self._last_gripper_pressed:
                    self._gripper.set_closed(not bool(self._gripper.closed), force=True)
            elif mode == "proportional":
                self._gripper.set_position(
                    trigger_to_position(
                        trigger,
                        self._gripper.config.trigger_threshold,
                        self._gripper.config.open_position,
                        self._gripper.config.close_position,
                    )
                )
            else:
                self.get_logger().warning(f"Unsupported gripper mode: {mode}")
        except Exception as error:
            self.get_logger().error(f"Gripper command failed: {error}")
        finally:
            self._last_gripper_pressed = pressed

    def _on_disconnect(self, client_id: str) -> None:
        with self._lock:
            if self._owner == client_id:
                self._controller.stop("disconnected")
                self._owner = None
                self.get_logger().warning(f"Control client {client_id[:8]} disconnected; stopped")

    def _publish(self) -> None:
        with self._lock:
            command = self._controller.command_for_time(time.monotonic())
            frame_id = self._controller.config.frame_id
        message = TwistStamped()
        message.header.stamp = self.get_clock().now().to_msg()
        message.header.frame_id = frame_id
        (
            message.twist.linear.x,
            message.twist.linear.y,
            message.twist.linear.z,
        ) = command.linear
        (
            message.twist.angular.x,
            message.twist.angular.y,
            message.twist.angular.z,
        ) = command.angular
        self._publisher.publish(message)
        if command.reason != self._last_reason:
            self.get_logger().info(f"Teleop state: {command.reason}, enabled={command.enabled}")
            self._last_reason = command.reason

    def destroy_node(self) -> bool:
        """Publish a final zero command and stop the web thread."""
        with self._lock:
            self._controller.stop("shutdown")
        try:
            self._publish()
        except Exception as error:
            self.get_logger().warning(f"Final zero publish skipped during shutdown: {error}")
        self._gripper.stop()
        if self._recorder is not None:
            self._recorder.stop()
        self._server.stop()
        return super().destroy_node()


def main(args: Optional[list[str]] = None) -> None:
    """Run the Quest 3 WebXR ROS node."""
    rclpy.init(args=args)
    node: Optional[Quest3WebXRTeleop] = None
    try:
        node = Quest3WebXRTeleop()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.shutdown()
