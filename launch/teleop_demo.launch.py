"""Launch the assessment arena, robot and ROS bridge for both front jaws."""

from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import AnyLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    """Reuse the tested robot launch and add the jaw position command bridge."""
    arena_launch = Path(__file__).resolve().with_name("assessment.launch.xml")
    return LaunchDescription([
        DeclareLaunchArgument(
            "spawn_objects", default_value="false",
            description="Spawn the coursework objects for contact trials.",
        ),
        IncludeLaunchDescription(
            AnyLaunchDescriptionSource(str(arena_launch)),
            launch_arguments={"spawn_objects": LaunchConfiguration("spawn_objects")}.items(),
        ),
        Node(
            package="ros_gz_bridge",
            executable="parameter_bridge",
            name="jaw_command_bridge",
            arguments=["/gripper/position_cmd@std_msgs/msg/Float64]gz.msgs.Double"],
            output="screen",
        ),
    ])
