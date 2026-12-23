from launch import LaunchDescription
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from launch.substitutions import PathJoinSubstitution


def generate_launch_description():
    ns = 'evi_output_bench'
    params = PathJoinSubstitution([FindPackageShare('evi_output_guard'), 'config', 'guard.yaml'])
    return LaunchDescription([
        Node(package='evi_velocity_arbiter', executable='arbiter', namespace=ns),
        Node(package='evi_safety_supervisor', executable='supervisor', namespace=ns,
             remappings=[('cmd_vel', 'guarded')]),
        Node(package='evi_output_guard', executable='guard', namespace=ns, parameters=[params]),
    ])
