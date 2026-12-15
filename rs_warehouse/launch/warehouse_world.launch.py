#!/usr/bin/env python3

import os

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():

    warehouse = get_package_share_directory('rs_warehouse')

    world_file = LaunchConfiguration(
        'world_file',
        default=os.path.join(
            warehouse,
            'worlds',
            'warehouse_world.sdf'
        )
    )

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory('ros_gz_sim'),
                'launch',
                'gz_sim.launch.py'
            )
        ),
        launch_arguments={
            'gz_args': ['-r -v 4 ', world_file]
        }.items()
    )

    return LaunchDescription([
        gazebo
    ])