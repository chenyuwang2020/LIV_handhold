from launch import LaunchDescription
from launch.substitutions import PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    return LaunchDescription([
        Node(
            package="mvs_ros_driver",
            executable="grabImgWithTrigger",
            name=f"{side}_camera",
            output="screen",
            parameters=[{
                "config_file": PathJoinSubstitution([
                    FindPackageShare("mvs_ros_driver"),
                    "config",
                    f"{side}_camera_trigger.yaml",
                ])
            }],
        )
        for side in ("left", "right")
    ])
