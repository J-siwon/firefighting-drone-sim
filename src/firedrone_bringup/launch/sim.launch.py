# Copyright 2026 team1-1a
# Licensed under the Apache License, Version 2.0
"""
sim.launch.py
=============
Base launch: starts Gazebo Harmonic with the fire world and the ros_gz bridge.
Other launch files include this and add nodes on top.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (AppendEnvironmentVariable,
                            IncludeLaunchDescription)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node


def generate_launch_description():
    desc_share = get_package_share_directory('firedrone_description')
    bringup_share = get_package_share_directory('firedrone_bringup')
    ros_gz_sim_share = get_package_share_directory('ros_gz_sim')

    world_path = os.path.join(desc_share, 'worlds', 'fire_world.sdf')
    bridge_yaml = os.path.join(bringup_share, 'config', 'firedrone_bridge.yaml')

    # Make model:// URIs in the world resolve to our models directory
    set_resource_path = AppendEnvironmentVariable(
        name='GZ_SIM_RESOURCE_PATH',
        value=os.path.join(desc_share, 'models'))

    # Start Gazebo (gz sim) with the world, running (-r)
    gz_sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(ros_gz_sim_share, 'launch', 'gz_sim.launch.py')),
        launch_arguments={'gz_args': f'-r {world_path}'}.items(),
    )

    # ROS <-> Gazebo bridge
    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='firedrone_bridge',
        parameters=[{'config_file': bridge_yaml}],
        output='screen',
    )

    return LaunchDescription([set_resource_path, gz_sim, bridge])
