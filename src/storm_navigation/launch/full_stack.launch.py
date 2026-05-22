"""
full_stack.launch.py — Lancia tutto in un colpo solo: Gazebo + robot + RViz + Nav2 + TEB.

Comodita': un singolo comando per avviare l'intero stack di simulazione e navigazione.

Uso:
  ros2 launch storm_navigation full_stack.launch.py

Argomenti opzionali:
  world: nome del world Gazebo (default: map_a)
  map: nome della mappa Nav2 (default: labirinto/map_a)
"""

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, DeclareLaunchArgument, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    desc_share = get_package_share_directory('storm_description')
    nav_share = get_package_share_directory('storm_navigation')

    world_arg = DeclareLaunchArgument(
        'world', default_value='map_a',
        description='Gazebo world file (without .world extension)'
    )
    map_arg = DeclareLaunchArgument(
        'map', default_value='labirinto/map_a',
        description='Nav2 map file relative to maps/ (without .yaml extension)'
    )

    # 1. Gazebo + robot + RViz
    sim_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(desc_share, 'launch', 'sim.launch.py')),
        launch_arguments={
            'world': LaunchConfiguration('world'),
        }.items(),
    )

    # 2. Nav2 + TEB (lanciato con 5s di delay per dare tempo a Gazebo di partire)
    nav_launch = TimerAction(
        period=5.0,
        actions=[
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(nav_share, 'launch', 'navigation.launch.py')
                ),
                launch_arguments={
                    'map': LaunchConfiguration('map'),
                }.items(),
            )
        ]
    )

    return LaunchDescription([
        world_arg,
        map_arg,
        sim_launch,
        nav_launch,
    ])
