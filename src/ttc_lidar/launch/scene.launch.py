#!/usr/bin/env python3

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, TimerAction, DeclareLaunchArgument
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg = get_package_share_directory('ttc_lidar')
    use_sim_time = LaunchConfiguration('use_sim_time')

    bringup = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg, 'launch', 'bringup.launch.py')),
        launch_arguments={'use_sim_time': use_sim_time}.items(),
    )

    # patrol obstacle — delayed so gz + bridge are up first
    patrol = TimerAction(
        period=5.0,
        actions=[Node(
            package='ttc_lidar',
            executable='obstacle_patrol.py',
            name='obstacle_patrol',
            output='screen',
            parameters=[{'use_sim_time': use_sim_time}],
        )],
    )

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        bringup,
        patrol,
    ])
