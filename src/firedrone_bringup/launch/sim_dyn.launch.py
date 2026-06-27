# Copyright 2026 team1-1a
# Licensed under the Apache License, Version 2.0
"""
sim_dyn.launch.py  (DYNAMICS base)
==================================
Gazebo (dynamics world, X3-based drone) + ros_gz bridge + auto-enable.
The multicopter controller must be ENABLED before it will spin the motors, so we
publish /drone/enable=true a few seconds after startup.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (AppendEnvironmentVariable, ExecuteProcess,
                            IncludeLaunchDescription, TimerAction)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node


def generate_launch_description():
    desc_share = get_package_share_directory('firedrone_description')
    bringup_share = get_package_share_directory('firedrone_bringup')
    ros_gz_sim_share = get_package_share_directory('ros_gz_sim')

    world_path = os.path.join(desc_share, 'worlds', 'fire_world_dyn.sdf')
    bridge_yaml = os.path.join(bringup_share, 'config', 'firedrone_dyn_bridge.yaml')

    set_resource_path = AppendEnvironmentVariable(
        name='GZ_SIM_RESOURCE_PATH',
        value=os.path.join(desc_share, 'models'))

    gz_sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(ros_gz_sim_share, 'launch', 'gz_sim.launch.py')),
        launch_arguments={'gz_args': f'-r {world_path}'}.items(),
    )

    bridge = Node(
        package='ros_gz_bridge', executable='parameter_bridge',
        name='firedrone_bridge',
        parameters=[{'config_file': bridge_yaml}], output='screen')

    # Enable the multicopter controller (spin up motors) after Gazebo is ready
    enable = TimerAction(period=6.0, actions=[
        ExecuteProcess(
            cmd=['ros2', 'topic', 'pub', '--once', '/drone/enable',
                 'std_msgs/msg/Bool', '{data: true}'],
            output='screen'),
    ])

    return LaunchDescription([set_resource_path, gz_sim, bridge, enable])
