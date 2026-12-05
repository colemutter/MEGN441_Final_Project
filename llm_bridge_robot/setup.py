from setuptools import setup

package_name = 'llm_bridge_robot'

setup(
    name=package_name,
    version='0.0.1',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', ['launch/robot_launch.py']),
    ],
    install_requires=['setuptools'],
    entry_points={
        'console_scripts': [
            'llm_client = llm_bridge_robot.llm_client:main',
            'llm_action_manager = llm_bridge_robot.llm_action_manager:main',
            'arm_action_server = llm_bridge_robot.arm_action_server:main',
            'motion_action_server = llm_bridge_robot.motion_action_server:main',
        ],
    },
)
