"""Launch the Quest 3 WebXR teleoperation bridge."""

from launch import LaunchDescription
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from launch_ros.parameter_descriptions import ParameterValue
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch.actions import DeclareLaunchArgument


def generate_launch_description():
    """Create launch arguments and the bridge node action."""
    return LaunchDescription(
        [
            DeclareLaunchArgument("certfile", default_value=""),
            DeclareLaunchArgument("keyfile", default_value=""),
            DeclareLaunchArgument(
                "config_file",
                default_value=PathJoinSubstitution(
                    [
                        FindPackageShare("quest3_ur5e_teleop"),
                        "config",
                        "teleop.yaml",
                    ]
                ),
            ),
            DeclareLaunchArgument("frame_id", default_value="base_link"),
            DeclareLaunchArgument("hand", default_value="right"),
            DeclareLaunchArgument("server_port", default_value="8443"),
            DeclareLaunchArgument("gripper_enabled", default_value="false"),
            DeclareLaunchArgument("gripper_port", default_value="/dev/ttyUSB0"),
            DeclareLaunchArgument("gripper_protocol", default_value="robotiq_2f"),
            DeclareLaunchArgument("gripper_baudrate", default_value="115200"),
            DeclareLaunchArgument("gripper_slave_id", default_value="9"),
            DeclareLaunchArgument("gripper_trigger_threshold", default_value="0.05"),
            DeclareLaunchArgument("gripper_mode", default_value="proportional"),
            DeclareLaunchArgument("gripper_open_position", default_value="0"),
            DeclareLaunchArgument("gripper_close_position", default_value="255"),
            DeclareLaunchArgument("gripper_position_min_delta", default_value="4"),
            DeclareLaunchArgument("gripper_speed", default_value="128"),
            DeclareLaunchArgument("gripper_force", default_value="80"),
            DeclareLaunchArgument("gripper_min_interval", default_value="0.05"),
            DeclareLaunchArgument("gripper_serial_open_command", default_value=""),
            DeclareLaunchArgument("gripper_serial_close_command", default_value=""),
            DeclareLaunchArgument("lerobot_enabled", default_value="true"),
            DeclareLaunchArgument(
                "lerobot_root",
                default_value="/home/robot/quest_ur5e_ws/lerobot_datasets",
            ),
            DeclareLaunchArgument("lerobot_repo_id", default_value="local/quest3_ur5e"),
            DeclareLaunchArgument("lerobot_fps", default_value="30.0"),
            DeclareLaunchArgument("camera_device", default_value="auto"),
            DeclareLaunchArgument("camera_width", default_value="640"),
            DeclareLaunchArgument("camera_height", default_value="480"),
            DeclareLaunchArgument("camera_fps", default_value="30.0"),
            Node(
                package="quest3_ur5e_teleop",
                executable="quest3_ur5e_bridge",
                name="quest3_ur5e_teleop",
                output="screen",
                parameters=[
                    LaunchConfiguration("config_file"),
                    {
                        "certfile": LaunchConfiguration("certfile"),
                        "keyfile": LaunchConfiguration("keyfile"),
                        "frame_id": LaunchConfiguration("frame_id"),
                        "hand": LaunchConfiguration("hand"),
                        "gripper_enabled": ParameterValue(
                            LaunchConfiguration("gripper_enabled"),
                            value_type=bool,
                        ),
                        "gripper_port": LaunchConfiguration("gripper_port"),
                        "gripper_protocol": LaunchConfiguration("gripper_protocol"),
                        "gripper_baudrate": ParameterValue(
                            LaunchConfiguration("gripper_baudrate"),
                            value_type=int,
                        ),
                        "gripper_slave_id": ParameterValue(
                            LaunchConfiguration("gripper_slave_id"),
                            value_type=int,
                        ),
                        "gripper_trigger_threshold": ParameterValue(
                            LaunchConfiguration("gripper_trigger_threshold"),
                            value_type=float,
                        ),
                        "gripper_mode": LaunchConfiguration("gripper_mode"),
                        "gripper_open_position": ParameterValue(
                            LaunchConfiguration("gripper_open_position"),
                            value_type=int,
                        ),
                        "gripper_close_position": ParameterValue(
                            LaunchConfiguration("gripper_close_position"),
                            value_type=int,
                        ),
                        "gripper_position_min_delta": ParameterValue(
                            LaunchConfiguration("gripper_position_min_delta"),
                            value_type=int,
                        ),
                        "gripper_speed": ParameterValue(
                            LaunchConfiguration("gripper_speed"),
                            value_type=int,
                        ),
                        "gripper_force": ParameterValue(
                            LaunchConfiguration("gripper_force"),
                            value_type=int,
                        ),
                        "gripper_min_interval": ParameterValue(
                            LaunchConfiguration("gripper_min_interval"),
                            value_type=float,
                        ),
                        "gripper_serial_open_command": LaunchConfiguration(
                            "gripper_serial_open_command"
                        ),
                        "gripper_serial_close_command": LaunchConfiguration(
                            "gripper_serial_close_command"
                        ),
                        "lerobot_enabled": ParameterValue(
                            LaunchConfiguration("lerobot_enabled"),
                            value_type=bool,
                        ),
                        "lerobot_root": LaunchConfiguration("lerobot_root"),
                        "lerobot_repo_id": LaunchConfiguration("lerobot_repo_id"),
                        "lerobot_fps": ParameterValue(
                            LaunchConfiguration("lerobot_fps"), value_type=float
                        ),
                        "camera_device": LaunchConfiguration("camera_device"),
                        "camera_width": ParameterValue(
                            LaunchConfiguration("camera_width"), value_type=int
                        ),
                        "camera_height": ParameterValue(
                            LaunchConfiguration("camera_height"), value_type=int
                        ),
                        "camera_fps": ParameterValue(
                            LaunchConfiguration("camera_fps"), value_type=float
                        ),
                        "server_port": ParameterValue(
                            LaunchConfiguration("server_port"), value_type=int
                        ),
                    }
                ],
            ),
        ]
    )
