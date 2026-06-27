# Copyright 2026 team1-1a
# Licensed under the Apache License, Version 2.0
"""
drone_world.launch.py  (Phase 1)
================================
Gazebo + bridge + a scripted flight demo (no camera/AI). Use this to verify the
kinematic drone takes off and flies forward via /cmd_vel.

  ros2 launch firedrone_bringup drone_world.launch.py
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node


def generate_launch_description():
    bringup_share = get_package_share_directory('firedrone_bringup')

    sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(bringup_share, 'launch', 'sim.launch.py')))

    # give Gazebo a few seconds to spawn before commanding flight
    flight = TimerAction(period=5.0, actions=[
        Node(package='firedrone_control', executable='flight_demo',
             name='flight_demo', output='screen'),
    ])

    return LaunchDescription([sim, flight])
