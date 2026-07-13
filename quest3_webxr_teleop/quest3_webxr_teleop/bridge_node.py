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

from .teleop_core import PacketError, TeleopConfig, TeleopController
from .web_server import WebServer


class Quest3WebXRTeleop(Node):
    """Own the web server, safety state machine, and Servo publisher."""

    def __init__(self) -> None:
        """Initialize parameters, publisher, timer, and web server."""
        super().__init__("quest3_webxr_teleop")
        self._declare_parameters()

        config = TeleopConfig(
            frame_id=str(self.get_parameter("frame_id").value),
            hand=str(self.get_parameter("hand").value),
            trigger_threshold=float(self.get_parameter("trigger_threshold").value),
            watchdog_timeout=float(self.get_parameter("watchdog_timeout").value),
            max_linear_speed=float(self.get_parameter("max_linear_speed").value),
            max_angular_speed=float(self.get_parameter("max_angular_speed").value),
            linear_scale=float(self.get_parameter("linear_scale").value),
            angular_scale=float(self.get_parameter("angular_scale").value),
            smoothing=float(self.get_parameter("smoothing").value),
        )
        self._validate_config(config)
        self._controller = TeleopController(config)
        self._lock = threading.Lock()
        self._owner: Optional[str] = None
        self._last_reason = ""

        topic = str(self.get_parameter("command_topic").value)
        self._publisher = self.create_publisher(TwistStamped, topic, 10)
        publish_rate = float(self.get_parameter("publish_rate").value)
        self._timer = self.create_timer(1.0 / publish_rate, self._publish)

        share = Path(get_package_share_directory("quest3_webxr_teleop"))
        self._server = WebServer(
            host=str(self.get_parameter("server_host").value),
            port=int(self.get_parameter("server_port").value),
            web_root=share / "web",
            packet_callback=self._on_packet,
            disconnect_callback=self._on_disconnect,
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
            f"deadman={config.hand} trigger>{config.trigger_threshold:.2f}, "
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
        self.declare_parameter("publish_rate", 50.0)
        self.declare_parameter("watchdog_timeout", 0.2)
        self.declare_parameter("trigger_threshold", 0.5)
        self.declare_parameter("max_linear_speed", 5.0)
        self.declare_parameter("max_angular_speed", 5.0)
        self.declare_parameter("linear_scale", 2.0)
        self.declare_parameter("angular_scale", 2.0)
        self.declare_parameter("smoothing", 0.35)

    @staticmethod
    def _validate_config(config: TeleopConfig) -> None:
        if config.hand not in ("left", "right"):
            raise ValueError("hand must be 'left' or 'right'")
        if config.watchdog_timeout <= 0.0:
            raise ValueError("watchdog_timeout must be positive")
        if config.max_linear_speed <= 0.0:
            raise ValueError("max_linear_speed must be positive")
        if config.max_angular_speed <= 0.0:
            raise ValueError("max_angular_speed must be positive")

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
        }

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
        self._publish()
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
