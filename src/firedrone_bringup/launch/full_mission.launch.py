# Copyright 2026 team1-1a
# Licensed under the Apache License, Version 2.0
"""
full_mission.launch.py  (Phases 2-4)
====================================
Gazebo + bridge + perception + control + mission state machine.
Runs the whole autonomous mission: search -> detect -> approach -> spray -> done.

  ros2 launch firedrone_bringup full_mission.launch.py
  # optional: open the detector debug view
  ros2 run rqt_image_view rqt_image_view /fire_detector/debug_image
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription,
                            TimerAction)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    bringup_share = get_package_share_directory('firedrone_bringup')

    rqt_arg = DeclareLaunchArgument(
        'rqt', default_value='false',
        description='Open rqt_image_view on the detector debug image')

    sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(bringup_share, 'launch', 'sim.launch.py')))

    # start the ROS nodes a bit after Gazebo so topics exist
    nodes = TimerAction(period=5.0, actions=[
        Node(package='firedrone_perception', executable='fire_detector',
             name='fire_detector', output='screen'),
        Node(package='firedrone_control', executable='drone_controller',
             name='drone_controller', output='screen'),
        Node(package='firedrone_control', executable='spray_controller',
             name='spray_controller', output='screen'),
        Node(package='firedrone_control', executable='mission_manager',
             name='mission_manager', output='screen'),
        Node(package='rqt_image_view', executable='rqt_image_view',
             name='rqt_image_view', arguments=['/fire_detector/debug_image'],
             condition=IfCondition(LaunchConfiguration('rqt'))),
    ])

    return LaunchDescription([rqt_arg, sim, nodes])
