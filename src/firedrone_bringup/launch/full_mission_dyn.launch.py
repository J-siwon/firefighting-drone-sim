# Copyright 2026 team1-1a
# Licensed under the Apache License, Version 2.0
"""
full_mission_dyn.launch.py  (DYNAMICS full mission)
===================================================
Dynamics sim (X3 multicopter, real thrust) + bridge + auto-enable + perception +
control + mission + spray with RECOIL. Runs the whole autonomous mission with real
flight dynamics: search -> detect -> approach -> spray (with shake) -> done.

  ros2 launch firedrone_bringup full_mission_dyn.launch.py
  ros2 launch firedrone_bringup full_mission_dyn.launch.py rqt:=true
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

    # sim_dyn already includes gz + bridge + auto-enable (enable fires at 6s)
    sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(bringup_share, 'launch', 'sim_dyn.launch.py')))

    # start nodes after the controller is enabled (~6s), so TAKEOFF has thrust
    nodes = TimerAction(period=8.0, actions=[
        Node(package='firedrone_perception', executable='fire_detector',
             name='fire_detector', output='screen'),
        Node(package='firedrone_control', executable='drone_controller',
             name='drone_controller', output='screen',
             parameters=[{'takeoff_alt': 6.0}]),
        Node(package='firedrone_control', executable='spray_controller',
             name='spray_controller', output='screen',
             parameters=[{
                 'water_topic': '/model/firedrone_dyn/water_jet/cmd',
                 'fire_model': 'fire_source',
                 'recoil_enable': True,
                 'recoil_model': 'firedrone_dyn',
                 'recoil_force': 20.0,
                 'recoil_torque': 3.0,
             }]),
        Node(package='firedrone_control', executable='mission_manager',
             name='mission_manager', output='screen',
             parameters=[{'takeoff_alt': 6.0}]),
        Node(package='rqt_image_view', executable='rqt_image_view',
             name='rqt_image_view', arguments=['/fire_detector/debug_image'],
             condition=IfCondition(LaunchConfiguration('rqt'))),
    ])

    return LaunchDescription([rqt_arg, sim, nodes])
