import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():

    pkg_share = get_package_share_directory('agv_localization')
    params_file = os.path.join(pkg_share, 'config', 'localization_operation_params.yaml')
    default_map = os.path.join(pkg_share, 'maps', 'map_lab.yaml')

    use_sim_time = LaunchConfiguration('use_sim_time')
    map_file = LaunchConfiguration('map')

    declare_use_sim_time = DeclareLaunchArgument(
        'use_sim_time',
        default_value='false',
        description='Use the /clock topic instead of the system clock')

    declare_map = DeclareLaunchArgument(
        'map',
        default_value=default_map,
        description='Full path to the map yaml to localize against')

    map_server = Node(
            package='nav2_map_server',
            executable='map_server',
            name='map_server',
            output='screen',
            parameters=[{'yaml_filename': map_file,
                         'use_sim_time': use_sim_time}]
        )

    amcl = Node(
            package='nav2_amcl',
            executable='amcl',
            name='amcl',
            output='screen',
            parameters=[params_file, {'use_sim_time': use_sim_time,
                                      'set_initial_pose': True,
                                      'initial_pose': {
                                      'x': 0.0,
                                      'y': 0.0,
                                      'z': 0.0,
                                      'yaw': -1.5708  # -90 deg
                                    }}])

    lifecycle = Node(
            package='nav2_lifecycle_manager',
            executable='lifecycle_manager',
            name='lifecycle_manager_localization',
            output='screen',
            parameters=[{
                'autostart': True,
                'use_sim_time': use_sim_time,
                'node_names': ['map_server', 'amcl']
            }]
        )

    return LaunchDescription([
        declare_use_sim_time,
        declare_map,
        map_server,
        amcl,
        lifecycle
    ])
