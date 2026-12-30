import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, GroupAction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    bring_up_dir = get_package_share_directory('cod_bringup')

    declare_use_sim_time = DeclareLaunchArgument('use_sim_time', default_value='false')
    declare_enable_chassis = DeclareLaunchArgument('enable_chassis', default_value='true')
    declare_nav2_params_file = DeclareLaunchArgument(
        'nav2_params_file',
        default_value=os.path.join(bring_up_dir, 'params', 'lab_avoid_params.yaml'),
    )

    use_sim_time = LaunchConfiguration('use_sim_time')
    enable_chassis = LaunchConfiguration('enable_chassis')
    nav2_params_file = LaunchConfiguration('nav2_params_file')

    load_nodes = GroupAction(
        actions=[
            Node(
                package='cpp_lidar_filter',
                executable='lidar_filter_node',
                name='my_lidar_filter',
                output='screen',
                parameters=[{
                    'input_topic': '/livox/lidar',
                    'output_topic': '/livox/lidar_filtered',
                    'min_x': -0.44, 'max_x': 0.44,
                    'min_y': -0.40, 'max_y': 0.40,
                    'min_z': -0.15, 'max_z': 0.40,
                    'negative': True,
                    'leaf_size': 0.05,
                }],
            ),
            Node(
                package='small_point_lio',
                executable='small_point_lio_node',
                name='small_point_lio',
                output='screen',
                parameters=[
                    PathJoinSubstitution([FindPackageShare('small_point_lio'), 'config', 'mid360.yaml'])
                ],
            ),
            Node(
                package='tf2_ros',
                executable='static_transform_publisher',
                name='map_to_odom',
                arguments=['--x', '0.0', '--y', '0.0', '--z', '0.0',
                           '--roll', '0.0', '--pitch', '0.0', '--yaw', '0.0',
                           '--frame-id', 'map', '--child-frame-id', 'odom'],
            ),
            Node(
                package='tf2_ros',
                executable='static_transform_publisher',
                name='base_link_to_livox_frame',
                arguments=['--x', '0.0', '--y', '0.0', '--z', '0.0',
                           '--roll', '0.0', '--pitch', '0.0', '--yaw', '0.0',
                           '--frame-id', 'base_link', '--child-frame-id', 'livox_frame'],
            ),
            Node(
                package='fake_vel_transform',
                executable='fake_vel_transform_node',
                output='screen',
                parameters=[{'use_sim_time': use_sim_time, 'spin_speed': 0.0}],
            ),
            Node(
                condition=IfCondition(enable_chassis),
                package='cod_serial_ul26',
                executable='cod_serial',
                output='screen',
                parameters=[{
                    'port': '/dev/chassis',
                    'baudrate': 115200,
                    'cmd_vel_topic': 'aft_cmd_vel',
                    'protocol': 'ascii',
                    'max_xy_mps': 0.30,
                    'max_wz_rad_s': 0.20,
                    'cmd_timeout_s': 0.40,
                    'lidar_yaw_offset_deg': 180.0,
                }],
            ),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(os.path.join(bring_up_dir, 'launch', 'navigation_launch.py')),
                launch_arguments={
                    'use_sim_time': 'false',
                    'autostart': 'true',
                    'params_file': nav2_params_file,
                    'use_composition': 'False',
                    'use_respawn': 'False',
                    'container_name': 'nav2_container',
                }.items(),
            ),
        ]
    )

    return LaunchDescription([
        declare_use_sim_time,
        declare_enable_chassis,
        declare_nav2_params_file,
        load_nodes,
    ])
