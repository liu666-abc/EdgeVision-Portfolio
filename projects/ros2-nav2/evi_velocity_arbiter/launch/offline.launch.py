from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(package='evi_velocity_arbiter', executable='arbiter', namespace='evi_offline'),
        Node(package='evi_safety_supervisor', executable='supervisor', namespace='evi_offline'),
    ])
