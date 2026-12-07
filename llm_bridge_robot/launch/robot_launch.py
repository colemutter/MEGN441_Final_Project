import os
from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node


def generate_launch_description():
    sensors_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory('rosbot'), 'launch/sensors_launch.py')),
    )

    # Same as: ros2 launch rosbot_nav bringup_launch.py map:=... params_file:=... use_sim_time:=false
    nav_path = get_package_share_directory('rosbot_nav')
    nav_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(nav_path, 'launch/bringup_launch.py')),
        launch_arguments={
            'map': os.path.join(nav_path, 'maps/Robo_Lab.yaml'),
            'params_file': os.path.join(nav_path, 'params/nav2_params.yaml'),
            'use_sim_time': 'false',
        }.items(),
    )

    # Depth camera for block_detector (publishes /depth_cam/color/... and /depth_cam/depth/...)
    camera_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory('orbbec_camera'), 'launch/dabai_dcw.launch.py')),
        launch_arguments={'camera_name': 'depth_cam',
                          'depth_registration': 'true',
                          'align_mode': 'HW'}.items(),
    )

    # Same as: ros2 launch nav2_bringup rviz_launch.py
    rviz_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory('nav2_bringup'), 'launch/rviz_launch.py')),
    )

    return LaunchDescription([
        sensors_launch,
        TimerAction(period=5.0, actions=[nav_launch]),  # give the sensors 5 s to start
        TimerAction(period=15.0, actions=[rviz_launch]),  # give nav 10 s more to settle
        #Node(package='llm_bridge_robot', executable='llm_client', output='screen'),
        camera_launch,
        Node(package='block_detector', executable='block_detector', name='block_detector', output='screen'),
        Node(package='arm_control', executable='ik_node', output='screen'),
        Node(package='llm_bridge_robot', executable='arm_action_server', output='screen'),
        Node(package='llm_bridge_robot', executable='motion_action_server', output='screen'),
    ])
