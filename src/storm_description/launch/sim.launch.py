"""
sim.launch.py — Gazebo Ignition + STORM robot + bridge ROS<->GZ + RViz.

Lancia:
  - Gazebo Ignition con la mappa selezionata (default: map_a)
  - robot_state_publisher (TF interna del robot)
  - spawn del robot all'origine dello spawn (-2.3, -3.0, yaw=1.57 per map_a)
  - parameter_bridge (clock, cmd_vel, scan, odom, ecc.)
  - RViz2 con configurazione di default per visualizzare navigazione

Argomenti opzionali:
  world: nome del world file in worlds/ (senza estensione). Default: map_a
  use_rviz: 'true'/'false'. Default: true
"""

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, DeclareLaunchArgument
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch.conditions import IfCondition
from launch_ros.actions import Node
import xacro


def generate_launch_description():
    pkg_share = get_package_share_directory('storm_description')

    # Argomenti
    world_arg = DeclareLaunchArgument(
        'world', default_value='map_a',
        description='World file name (without .world extension)'
    )
    use_rviz_arg = DeclareLaunchArgument(
        'use_rviz', default_value='true',
        description='Whether to start RViz2'
    )

    world_name = LaunchConfiguration('world')
    use_rviz = LaunchConfiguration('use_rviz')

    # URDF processato con xacro
    xacro_file = os.path.join(pkg_share, 'urdf', 'storm_robot.urdf.xacro')
    robot_description_config = xacro.process_file(xacro_file).toxml()

    # World path costruito a runtime sulla base dell'argomento
    world_path = PythonExpression([
        "'", os.path.join(pkg_share, 'worlds'), "/' + '", world_name, "' + '.world'"
    ])

    # Gazebo Ignition
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            os.path.join(get_package_share_directory('ros_gz_sim'),
                         'launch', 'gz_sim.launch.py')
        ]),
        launch_arguments={'gz_args': ['-r ', world_path]}.items(),
    )

    # Spawn del robot
    spawn_robot = Node(
        package='ros_gz_sim',
        executable='create',
        arguments=[
            '-topic', 'robot_description',
            '-name', 'storm',
            '-x', '-2.3',
            '-y', '-3.0',
            '-z', '0.5',
            '-Y', '1.57',
        ],
        output='screen',
    )

    # robot_state_publisher: pubblica TF interna del robot
    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='screen',
        parameters=[{
            'robot_description': robot_description_config,
            'use_sim_time': True,
        }],
        remappings=[
            ('/joint_states', '/model/storm/joint_states'),
        ],
    )

    # Topic ground truth: dipende dal nome del world.
    # Ignition pubblica la posa esatta dei modelli su /world/<world>/dynamic_pose/info
    ground_truth_topic = PythonExpression([
        "'/world/' + '", world_name, "' + '/dynamic_pose/info'"
    ])

    # Bridge ROS <-> Gazebo
    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        parameters=[{'use_sim_time': True}],
        arguments=[
            '/clock@rosgraph_msgs/msg/Clock[ignition.msgs.Clock',
            '/model/storm/cmd_vel@geometry_msgs/msg/Twist]ignition.msgs.Twist',
            '/model/storm/scan@sensor_msgs/msg/LaserScan[ignition.msgs.LaserScan',
            '/model/storm/joint_states@sensor_msgs/msg/JointState[ignition.msgs.Model',
            '/model/storm/odometry@nav_msgs/msg/Odometry[ignition.msgs.Odometry',
            # Ground truth pose del robot (Pose_V -> TFMessage), per TF senza drift
            [ground_truth_topic, '@tf2_msgs/msg/TFMessage[ignition.msgs.Pose_V'],
        ],
        remappings=[
            ('/model/storm/odometry', '/odom'),
            ('/model/storm/scan', '/scan'),
            # Rinomina il topic ground truth in qualcosa di fisso e indipendente dal world
            (ground_truth_topic, '/ground_truth_pose'),
        ],
        output='screen'
    )

    # RViz con config preimpostata
    rviz_config = os.path.join(pkg_share, 'config', 'storm_nav.rviz')
    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        arguments=['-d', rviz_config],
        parameters=[{'use_sim_time': True}],
        condition=IfCondition(use_rviz),
    )

    return LaunchDescription([
        world_arg,
        use_rviz_arg,
        gazebo,
        robot_state_publisher,
        spawn_robot,
        bridge,
        rviz_node,
    ])
