"""
navigation.launch.py — Avvia Nav2 stack con TEB local planner per STORM robot.

Lancia:
  - static_transform_publisher (map -> odom, ancoraggio mappa al frame odom)
  - odom_to_tf (workaround per pubblicare odom->base_footprint)
  - map_server (carica la mappa indicata)
  - controller_server (TEB local planner)
  - planner_server (NavFn / A*)
  - behavior_server (spin, backup, wait, drive_on_heading)
  - bt_navigator (orchestratore Behavior Tree)
  - lifecycle_manager (attiva nodi nell'ordine corretto)

Argomenti:
  map: nome della mappa in maps/ (default: 'labirinto/map_a')
  map_origin_x, map_origin_y, map_origin_yaw: posizione del robot nel frame map
    al momento dello spawn (default coerenti con spawn di map_a)
"""

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, TimerAction, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from nav2_common.launch import RewrittenYaml


def launch_setup(context, *args, **kwargs):
    pkg_share = get_package_share_directory('storm_navigation')
    map_arg = LaunchConfiguration('map').perform(context)

    # Risolve il path completo della mappa
    map_yaml = os.path.join(pkg_share, 'maps', map_arg + '.yaml')
    params_file = os.path.join(pkg_share, 'config', 'nav2_params.yaml')

    # Inietta yaml_filename nel file dei parametri (override a runtime)
    configured_params = RewrittenYaml(
        source_file=params_file,
        param_rewrites={'yaml_filename': map_yaml},
        convert_types=True,
    )

    # ----- 1. TF statico map -> odom -----
    # Coerente con la posizione di spawn del robot in sim.launch.py:
    # x=-2.3, y=-3.0, yaw=1.57
    static_tf = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='static_tf_map_odom',
        arguments=[
            '--x', LaunchConfiguration('map_origin_x').perform(context),
            '--y', LaunchConfiguration('map_origin_y').perform(context),
            '--z', '0.0',
            '--yaw', LaunchConfiguration('map_origin_yaw').perform(context),
            '--pitch', '0.0',
            '--roll', '0.0',
            '--frame-id', 'map',
            '--child-frame-id', 'odom',
        ],
        output='screen',
        parameters=[{'use_sim_time': True}],
    )

    # ----- 2. Odom-to-TF bridge -----
    odom_to_tf = Node(
        package='storm_navigation',
        executable='odom_to_tf',
        name='odom_to_tf',
        output='screen',
        parameters=[{'use_sim_time': True}],
    )

    # ----- 3. Map server -----
    map_server = Node(
        package='nav2_map_server',
        executable='map_server',
        name='map_server',
        output='screen',
        parameters=[configured_params],
    )

    # ----- 4. Controller (TEB) -----
    controller_server = Node(
        package='nav2_controller',
        executable='controller_server',
        name='controller_server',
        output='screen',
        parameters=[configured_params],
        remappings=[('cmd_vel', '/model/storm/cmd_vel')],
    )

    # ----- 5. Planner (A*) -----
    planner_server = Node(
        package='nav2_planner',
        executable='planner_server',
        name='planner_server',
        output='screen',
        parameters=[configured_params],
    )

    # ----- 6. Behaviors -----
    behavior_server = Node(
        package='nav2_behaviors',
        executable='behavior_server',
        name='behavior_server',
        output='screen',
        parameters=[configured_params],
    )

    # ----- 7. BT Navigator -----
    bt_navigator = Node(
        package='nav2_bt_navigator',
        executable='bt_navigator',
        name='bt_navigator',
        output='screen',
        parameters=[configured_params],
    )

    # ----- 8. Lifecycle Manager -----
    lifecycle_manager = TimerAction(
        period=3.0,
        actions=[
            Node(
                package='nav2_lifecycle_manager',
                executable='lifecycle_manager',
                name='lifecycle_manager_navigation',
                output='screen',
                parameters=[configured_params],
            )
        ]
    )

    return [
        static_tf,
        odom_to_tf,
        map_server,
        controller_server,
        planner_server,
        behavior_server,
        bt_navigator,
        lifecycle_manager,
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'map', default_value='labirinto/map_a',
            description='Map name relative to maps/ (without .yaml extension)'
        ),
        DeclareLaunchArgument(
            'map_origin_x', default_value='-2.3',
            description='Robot X position in map frame at spawn'
        ),
        DeclareLaunchArgument(
            'map_origin_y', default_value='-3.0',
            description='Robot Y position in map frame at spawn'
        ),
        DeclareLaunchArgument(
            'map_origin_yaw', default_value='1.57',
            description='Robot yaw in map frame at spawn (radians)'
        ),
        OpaqueFunction(function=launch_setup),
    ])
