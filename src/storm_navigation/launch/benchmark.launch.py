"""
benchmark.launch.py — Lancia l'intero stack + il benchmark automatico di TEB.

Fa partire:
  1. Gazebo + robot + RViz (sim.launch.py)
  2. Nav2 + TEB + odom_to_tf (navigation.launch.py)
  3. benchmark_runner: dopo che Nav2 e' attivo, invia automaticamente il robot
     al goal (centro labirinto) per N volte, salvando le metriche in un CSV e
     riportando il robot allo spawn dopo ogni run.

USO:
  ros2 launch storm_navigation benchmark.launch.py

  # Personalizzazioni:
  ros2 launch storm_navigation benchmark.launch.py n_runs:=20 goal_x:=0.31 goal_y:=-0.62

Il CSV viene salvato in:
  <package_source>/results/teb_runs_<timestamp>.csv   (se scrivibile)
  oppure in ~/storm_results/teb_runs_<timestamp>.csv  (fallback)
"""

import os
from datetime import datetime
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, DeclareLaunchArgument, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    desc_share = get_package_share_directory('storm_description')
    nav_share = get_package_share_directory('storm_navigation')

    # CSV di output: cartella results nella HOME dell'utente (sempre scrivibile,
    # indipendente dal path del repo)
    results_dir = os.path.expanduser('~/storm_results')
    os.makedirs(results_dir, exist_ok=True)
    timestamp = datetime.now().strftime('%Y-%m-%d_%H-%M-%S')
    default_csv = os.path.join(results_dir, f'teb_runs_{timestamp}.csv')

    # --- Argomenti ---
    args = [
        DeclareLaunchArgument('world', default_value='map_a'),
        DeclareLaunchArgument('map', default_value='labirinto/map_a'),
        DeclareLaunchArgument('n_runs', default_value='10'),
        DeclareLaunchArgument('goal_x', default_value='0.31'),
        DeclareLaunchArgument('goal_y', default_value='-0.62'),
        DeclareLaunchArgument('goal_yaw', default_value='0.0'),
        DeclareLaunchArgument('timeout_s', default_value='120.0'),
        DeclareLaunchArgument('output_csv', default_value=default_csv),
    ]

    # 1. Simulazione
    sim_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(desc_share, 'launch', 'sim.launch.py')),
        launch_arguments={'world': LaunchConfiguration('world')}.items(),
    )

    # 2. Nav2 (dopo 5s)
    nav_launch = TimerAction(
        period=5.0,
        actions=[
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(nav_share, 'launch', 'navigation.launch.py')
                ),
                launch_arguments={'map': LaunchConfiguration('map')}.items(),
            )
        ]
    )

    # 3. Benchmark runner (dopo 12s: lascia tempo a Nav2 di diventare active)
    benchmark = TimerAction(
        period=12.0,
        actions=[
            Node(
                package='storm_navigation',
                executable='benchmark_runner',
                name='benchmark_runner',
                output='screen',
                parameters=[{
                    'use_sim_time': True,
                    'n_runs': LaunchConfiguration('n_runs'),
                    'goal_x': LaunchConfiguration('goal_x'),
                    'goal_y': LaunchConfiguration('goal_y'),
                    'goal_yaw': LaunchConfiguration('goal_yaw'),
                    'timeout_s': LaunchConfiguration('timeout_s'),
                    'world': LaunchConfiguration('world'),
                    'output_csv': LaunchConfiguration('output_csv'),
                    'start_x': -2.3,
                    'start_y': -3.0,
                    'start_z': 0.5,
                    'start_yaw': 1.57,
                }],
            )
        ]
    )

    return LaunchDescription(args + [sim_launch, nav_launch, benchmark])
