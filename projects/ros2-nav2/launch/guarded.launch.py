import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, SetRemap
from launch.actions import GroupAction


def generate_launch_description(mapping=False):
    use_sim_time = LaunchConfiguration("use_sim_time", default="false")
    map_file = LaunchConfiguration("map")
    params_file = LaunchConfiguration("params")
    usart_port = LaunchConfiguration("usart_port", default="/dev/ttyACM0")

    wheeltec_dir = get_package_share_directory("turn_on_wheeltec_robot")
    wheeltec_launch_dir = os.path.join(wheeltec_dir, "launch")
    if mapping:
        slam_params = os.path.join(get_package_share_directory("wheeltec_slam_toolbox"),
                                   "config", "mapper_params_online_async.yaml")
    else:
        nav2_launch_dir = os.path.join(get_package_share_directory("wheeltec_nav2"), "launch")

    common_params = {
        "usart_port_name": usart_port,
        "serial_baud_rate": 115200,
        "robot_frame_id": "base_footprint",
        "odom_frame_id": "odom_combined",
        "cmd_vel": "cmd_vel",
        "akm_cmd_vel": "none",
        "product_number": 0,
        "odom_x_scale": 1.051,
        "odom_y_scale": 1.0,
        "odom_z_scale_positive": 1.0,
        "odom_z_scale_negative": 1.0,
        "car_mode": "mini_akm",
        "ranger_avoid_flag": False,
        "ultrasonic_avoid": False,
    }

    base_node = Node(
        package="turn_on_wheeltec_robot",
        executable="wheeltec_robot_node",
        output="screen",
        parameters=[common_params],
        remappings=[('/cmd_vel', '/evi_drive/guard_output')],
    )
    joint_state_publisher = Node(
        package="joint_state_publisher",
        executable="joint_state_publisher",
        name="joint_state_publisher",
    )

    return LaunchDescription(
        [
            *([] if mapping else [
                DeclareLaunchArgument("map"),
                DeclareLaunchArgument("params"),
                DeclareLaunchArgument("use_sim_time", default_value="false"),
            ]),
            DeclareLaunchArgument("usart_port", default_value="/dev/ttyACM0"),
            Node(package='evi_velocity_arbiter', executable='arbiter'),
            Node(package='evi_safety_supervisor', executable='supervisor',
                 remappings=[('cmd_vel','/evi_drive/guarded')]),
            Node(package='evi_output_guard', executable='guard', namespace='evi_drive',
                 parameters=[os.path.join(get_package_share_directory('evi_output_guard'),
                                          'config', 'guard.yaml')]),
            base_node,
            joint_state_publisher,
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(wheeltec_launch_dir, "imu_processor.launch.py")
                )
            ),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(wheeltec_launch_dir, "wheeltec_ekf.launch.py")
                ),
                launch_arguments={
                    "carto_slam": "false",
                    "robot_nav": "false",
                }.items(),
            ),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(
                        wheeltec_launch_dir,
                        "robot_mode_description.launch.py",
                    )
                ),
                launch_arguments={"car_mode": "mini_akm"}.items(),
            ),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(wheeltec_launch_dir, "wheeltec_lidar.launch.py")
                )
            ),
            Node(package="slam_toolbox", executable="async_slam_toolbox_node",
                 name="slam_toolbox", output="screen", parameters=[slam_params],
                 remappings=[("odom", "odom_combined")]) if mapping else GroupAction(actions=[
                SetRemap(src='/cmd_vel', dst='/cmd_vel_nav'),
                IncludeLaunchDescription(
                    PythonLaunchDescriptionSource(
                        os.path.join(nav2_launch_dir, "bringup_launch.py")
                    ),
                    launch_arguments={
                        "map": map_file,
                        "params_file": params_file,
                        "use_sim_time": use_sim_time,
                        "autostart": "true",
                        "use_composition": "False",
                    }.items(),
                ),
            ]),
        ]
    )
