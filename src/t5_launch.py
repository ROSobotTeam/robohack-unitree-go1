import os
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, ExecuteProcess, GroupAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from ament_index_python.packages import get_package_share_directory
from launch_ros.actions import SetRemap


def generate_launch_description():
    src_dir = '/opt/go1/src'
    slam_params = os.path.join(src_dir, 'slam_params.yaml')
    nav2_params = os.path.join(src_dir, 'nav2_params.yaml')

    odom_node = ExecuteProcess(
        cmd=['python3', os.path.join(src_dir, 't5_lidar_odom.py'), '--ros-args',
             '-p', 'use_sim_time:=true', '-p', 'publish_rate:=40.0'],
        output='screen'
    )

    slam_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory('slam_toolbox'),
                'launch',
                'online_async_launch.py'
            )
        ),
        launch_arguments={
            'use_sim_time': 'true',
            'slam_params_file': slam_params,
        }.items()
    )

    nav2_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory('nav2_bringup'),
                'launch',
                'navigation_launch.py'
            )
        ),
        launch_arguments={
            'use_sim_time': 'true',
            'params_file': nav2_params,
        }.items()
    )

    aruco_node = ExecuteProcess(
        cmd=['python3', os.path.join(src_dir, 'aruco_node.py'), '--ros-args', '-p', 'use_sim_time:=true'],
        output='screen'
    )

    # Both path tracking and Nav2 recovery motions pass through the /clock-based limiter.
    nav2_with_remaps = GroupAction([
        SetRemap(src='cmd_vel_smoothed', dst='/t5/cmd_vel_requested'),
        SetRemap(src='behavior_server:cmd_vel', dst='/t5/cmd_vel_requested'),
        nav2_launch,
    ])
    limiter = ExecuteProcess(
        cmd=['python3', os.path.join(src_dir, 'cmd_vel_limiter.py'),
             '--ros-args', '-p', 'use_sim_time:=true'],
        output='screen',
    )

    return LaunchDescription([
        odom_node,
        slam_launch,
        nav2_with_remaps,
        limiter,
        aruco_node,
    ])
