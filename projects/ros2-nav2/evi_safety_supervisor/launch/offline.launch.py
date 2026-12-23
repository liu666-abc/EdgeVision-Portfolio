from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    package = 'evi_safety_supervisor'
    config = Path(get_package_share_directory(package)) / 'config' / 'safety.yaml'
    return LaunchDescription([Node(package=package, executable='supervisor',
                                   namespace='evi_offline', parameters=[str(config)])])
