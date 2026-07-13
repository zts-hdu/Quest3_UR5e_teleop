"""Launch the Quest 3 WebXR teleoperation bridge."""

from launch import LaunchDescription
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch.substitutions import LaunchConfiguration
from launch.actions import DeclareLaunchArgument


def generate_launch_description():
    """Create launch arguments and the bridge node action."""
    return LaunchDescription(
        [
            DeclareLaunchArgument("certfile", default_value=""),
            DeclareLaunchArgument("keyfile", default_value=""),
            DeclareLaunchArgument("frame_id", default_value="base_link"),
            DeclareLaunchArgument("hand", default_value="right"),
            DeclareLaunchArgument("server_port", default_value="8443"),
            Node(
                package="quest3_webxr_teleop",
                executable="quest3_webxr_bridge",
                name="quest3_webxr_teleop",
                output="screen",
                parameters=[
                    {
                        "certfile": LaunchConfiguration("certfile"),
                        "keyfile": LaunchConfiguration("keyfile"),
                        "frame_id": LaunchConfiguration("frame_id"),
                        "hand": LaunchConfiguration("hand"),
                        "server_port": ParameterValue(
                            LaunchConfiguration("server_port"), value_type=int
                        ),
                    }
                ],
            ),
        ]
    )
