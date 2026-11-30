import os
from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node


def generate_launch_description():
    sensors_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory('rosbot'), 'launch/sensors_launch.py')),
    )

    return LaunchDescription([
        sensors_launch,
        Node(package='llm_bridge_robot', executable='llm_client', output='screen'),
        Node(package='arm_control', executable='ik_node', output='screen'),
        Node(package='llm_bridge_robot', executable='arm_action_server', output='screen'),
    ])
