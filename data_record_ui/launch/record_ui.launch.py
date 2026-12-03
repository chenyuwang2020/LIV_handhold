from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    defaults = {
        "bag_dir": "~/bags",
        "camera_topic": "/left_camera/image",
        "lidar_topic": "/livox/lidar",
        "imu_topic": "/livox/imu",
        "lidar_config": "",
    }
    return LaunchDescription([
        *[
            DeclareLaunchArgument(name, default_value=value)
            for name, value in defaults.items()
        ],
        Node(
            package="data_record_ui",
            executable="record_ui.py",
            name="data_record_ui",
            output="screen",
            parameters=[{
                name: ParameterValue(LaunchConfiguration(name), value_type=str)
                for name in defaults
            }],
        ),
    ])
