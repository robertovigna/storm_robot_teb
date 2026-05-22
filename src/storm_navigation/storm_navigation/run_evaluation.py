#!/usr/bin/env python3
"""
run_evaluation.py — Orchestra esecuzione automatica degli scenari di test
e raccolta metriche.

Per ogni scenario in scenarios.yaml:
  1. Pubblica il goal su /goal_pose
  2. Lancia il nodo evaluator con goal/start/timeout corretti
  3. Attende che l'evaluator termini (success o timeout)
  4. Salva la riga di metriche nel CSV
  5. Aspetta qualche secondo, poi ripete per n_runs volte
  6. Passa allo scenario successivo

ATTENZIONE: prima di lanciare questo script:
  - Avvia full_stack.launch.py (Gazebo + RViz + Nav2)
  - Aspetta che Nav2 dica "Managed nodes are active"
  - Per ora il robot non viene resettato tra una run e l'altra, va riportato
    manualmente allo spawn (o si lancia uno scenario 'reset' che lo fa).
    In futuro si puo' automatizzare via il service /world/<world>/set_pose.

Uso:
  ros2 run storm_navigation run_evaluation --ros-args \\
      -p scenarios_file:=<path-to-scenarios.yaml> \\
      -p output_csv:=/tmp/teb_results.csv
"""

import os
import time
import subprocess
import yaml
from datetime import datetime

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped


def yaw_to_quat_z_w(yaw):
    """Yaw -> quaternione (z, w). Per yaw puro, x e y restano 0."""
    import math
    return math.sin(yaw / 2.0), math.cos(yaw / 2.0)


class GoalPublisher(Node):
    def __init__(self):
        super().__init__('goal_publisher_helper')
        self.pub = self.create_publisher(PoseStamped, '/goal_pose', 10)

    def publish_goal(self, x, y, yaw):
        msg = PoseStamped()
        msg.header.frame_id = 'map'
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.pose.position.x = float(x)
        msg.pose.position.y = float(y)
        msg.pose.position.z = 0.0
        qz, qw = yaw_to_quat_z_w(yaw)
        msg.pose.orientation.x = 0.0
        msg.pose.orientation.y = 0.0
        msg.pose.orientation.z = qz
        msg.pose.orientation.w = qw
        # Pubblica piu' volte per essere certi che arrivi
        for _ in range(3):
            self.pub.publish(msg)
            time.sleep(0.2)


def run_evaluator_blocking(scenario, run_idx, output_csv):
    """Lancia il nodo evaluator come subprocess e aspetta che termini."""
    label = f"{scenario['name']}_run{run_idx}"
    cmd = [
        'ros2', 'run', 'storm_navigation', 'evaluator',
        '--ros-args',
        '-p', f"output_csv:={output_csv}",
        '-p', f"run_label:={label}",
        '-p', f"goal_x:={scenario['goal']['x']}",
        '-p', f"goal_y:={scenario['goal']['y']}",
        '-p', f"start_x:={scenario['start']['x']}",
        '-p', f"start_y:={scenario['start']['y']}",
        '-p', f"timeout_s:={scenario['timeout_s']}",
    ]
    print(f"  -> Launching evaluator: {label}")
    subprocess.run(cmd)


def main():
    rclpy.init()
    helper = GoalPublisher()

    # Parametri da CLI
    helper.declare_parameter('scenarios_file', '')
    helper.declare_parameter('output_csv', '/tmp/teb_results.csv')

    sc_file = helper.get_parameter('scenarios_file').value
    output_csv = helper.get_parameter('output_csv').value

    if not sc_file:
        # Default: cerca in share del package
        from ament_index_python.packages import get_package_share_directory
        sc_file = os.path.join(
            get_package_share_directory('storm_navigation'),
            'config', 'scenarios.yaml'
        )

    print(f"Loading scenarios from: {sc_file}")
    with open(sc_file) as f:
        data = yaml.safe_load(f)

    print(f"Output CSV: {output_csv}")
    print(f"Found {len(data['scenarios'])} scenarios.")
    print("=" * 60)

    for sc in data['scenarios']:
        print(f"\n>>> SCENARIO: {sc['name']} ({sc.get('description', '')})")
        print(f"    Start: ({sc['start']['x']}, {sc['start']['y']}, yaw={sc['start']['yaw']})")
        print(f"    Goal:  ({sc['goal']['x']}, {sc['goal']['y']}, yaw={sc['goal']['yaw']})")
        print(f"    Repetitions: {sc['n_runs']}, Timeout per run: {sc['timeout_s']}s")

        for i in range(sc['n_runs']):
            print(f"\n  Run {i + 1}/{sc['n_runs']}")
            # Pubblica il goal
            helper.publish_goal(sc['goal']['x'], sc['goal']['y'], sc['goal']['yaw'])
            time.sleep(1.0)
            # Avvia l'evaluator (blocking)
            run_evaluator_blocking(sc, i + 1, output_csv)
            # Pausa tra run
            print(f"  [Run completed. Waiting 5s before next run...]")
            time.sleep(5.0)

    print("\n" + "=" * 60)
    print(f"All scenarios completed. Results: {output_csv}")
    helper.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
