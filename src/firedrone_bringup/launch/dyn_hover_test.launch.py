# Copyright 2026 team1-1a
# Licensed under the Apache License, Version 2.0
"""
dyn_hover_test.launch.py  (DYNAMICS flight check)
=================================================
Brings up the dynamics sim, enables the controller, then runs flight_demo to
verify the X3-based drone actually takes off and flies (real thrust dynamics,
spinning rotors).

  ros2 launch firedrone_bringup dyn_hover_test.launch.py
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
            os.path.join(bringup_share, 'launch', 'sim_dyn.launch.py')))

    # start flight after enable (enable fires at 6s)
    flight = TimerAction(period=9.0, actions=[
        Node(package='firedrone_control', executable='flight_demo',
             name='flight_demo', output='screen'),
    ])

    return LaunchDescription([sim, flight])
