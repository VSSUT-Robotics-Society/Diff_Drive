#!/usr/bin/env python3

import os
import xacro

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import TimerAction
from launch_ros.actions import Node


def generate_launch_description():

    diff_drive_description_pkg_path = get_package_share_directory(
        'diff_drive_description'
    )

    # Robot spawn position
    spawn_x = '0.0'
    spawn_y = '0.0'
    spawn_z = '0.5'
    spawn_yaw = '0.0'

    # Process Xacro
    xacro_file = os.path.join(
        diff_drive_description_pkg_path,
        'urdf',
        'models',
        'gz_robot.urdf.xacro'
    )

    robot_description = xacro.process_file(
        xacro_file,
        mappings={
            'mesh_path': diff_drive_description_pkg_path
        }
    ).toxml()

    # Robot State Publisher
    rsp_node = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='screen',
        parameters=[{
            'use_sim_time': True,
            'robot_description': robot_description,
        }]
    )

    # Spawn robot in Gazebo
    spawn_robot = Node(
        package='ros_gz_sim',
        executable='create',
        name='spawn_robot',
        output='screen',
        parameters=[{
            'use_sim_time': True
        }],
        arguments=[
            '-name', 'diff_drive',
            '-topic', '/robot_description',
            '-x', spawn_x,
            '-y', spawn_y,
            '-z', spawn_z,
            '-Y', spawn_yaw
        ],
    )

    # Delay spawning to allow Gazebo and robot_description to initialize
    delayed_spawn = TimerAction(
        period=2.0,
        actions=[spawn_robot]
    )

    # Gazebo Bridge Configuration
    bridge_config = os.path.join(
        diff_drive_description_pkg_path,
        'config',
        'bridge.yaml'
    )

    bridge_node = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='diff_drive_bridge',
        output='screen',
        parameters=[{
            'config_file': bridge_config,
            'use_sim_time': True,
        }]
    )

    return LaunchDescription([
        rsp_node,
        delayed_spawn,
        bridge_node
    ])