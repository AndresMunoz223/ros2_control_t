import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():

    pkg_share = get_package_share_directory('agv_localization')

    declare_use_sim_time = DeclareLaunchArgument(
        'use_sim_time',
        default_value='false',
        description='Use the /clock topic instead of the system clock')

    slam_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            os.path.join(
                get_package_share_directory('slam_toolbox'),
                'launch',
                'online_async_launch.py'
            )
        ]),
        launch_arguments=[
            ('slam_params_file', os.path.join(pkg_share, 'config', 'mapper_operation_params_online_async.yaml')),
            ('use_sim_time', LaunchConfiguration('use_sim_time'))
        ],
    )

    return LaunchDescription([
        declare_use_sim_time,
        slam_launch
    ])
