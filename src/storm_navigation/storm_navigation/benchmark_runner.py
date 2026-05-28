#!/usr/bin/env python3
"""
benchmark_runner.py — Orchestratore automatico per il benchmark di TEB.

Esegue automaticamente, per N volte (default 10):
  1. Invia il robot a un goal fisso (centro labirinto) tramite l'action NavigateToPose
  2. Registra 7 metriche durante la navigazione (collisioni, tempo, path, smoothness, ...)
  3. Quando il goal e' raggiunto (o scaduto il timeout), salva la riga di metriche nel CSV
  4. Riporta il robot allo spawn iniziale tramite il servizio Ignition set_pose
  5. Ripete

Usa l'action client di Nav2 (non topic /goal_pose), il che risolve il problema del
"primo goal perso" e fornisce feedback affidabile sul completamento.

Il reset della posa avviene chiamando il servizio Ignition Transport
/world/<world>/set_pose tramite il comando `ign service`, eseguito come subprocess
(non esiste un'interfaccia ROS diretta per quel servizio).

USO:
  Avvia prima la simulazione completa:
      ros2 launch storm_navigation full_stack.launch.py
  Poi (o automaticamente dal launch) lancia questo nodo:
      ros2 run storm_navigation benchmark_runner --ros-args \\
          -p n_runs:=10 \\
          -p goal_x:=0.31 -p goal_y:=-0.62 \\
          -p output_csv:=<path>/results/teb_runs.csv
"""

import math
import csv
import os
import time
import subprocess
from datetime import datetime

import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import Twist, PoseStamped
from nav2_msgs.action import NavigateToPose


SAFETY_DISTANCE = 0.18       # m, sotto questa soglia conta una "collisione"


def yaw_to_quat(yaw):
    return math.sin(yaw / 2.0), math.cos(yaw / 2.0)


class BenchmarkRunner(Node):
    def __init__(self):
        super().__init__('benchmark_runner')

        # --- Parametri ---
        self.declare_parameter('n_runs', 10)
        self.declare_parameter('goal_x', 0.31)
        self.declare_parameter('goal_y', -0.62)
        self.declare_parameter('goal_yaw', 0.0)
        self.declare_parameter('start_x', -2.3)
        self.declare_parameter('start_y', -3.0)
        self.declare_parameter('start_z', 0.5)
        self.declare_parameter('start_yaw', 1.57)
        self.declare_parameter('timeout_s', 120.0)
        self.declare_parameter('world', 'map_a')
        self.declare_parameter('robot_model', 'storm')
        self.declare_parameter('output_csv', '/tmp/teb_runs.csv')

        self.n_runs = int(self.get_parameter('n_runs').value)
        self.goal_x = float(self.get_parameter('goal_x').value)
        self.goal_y = float(self.get_parameter('goal_y').value)
        self.goal_yaw = float(self.get_parameter('goal_yaw').value)
        self.start_x = float(self.get_parameter('start_x').value)
        self.start_y = float(self.get_parameter('start_y').value)
        self.start_z = float(self.get_parameter('start_z').value)
        self.start_yaw = float(self.get_parameter('start_yaw').value)
        self.timeout = float(self.get_parameter('timeout_s').value)
        self.world = self.get_parameter('world').value
        self.robot_model = self.get_parameter('robot_model').value
        self.output_csv = self.get_parameter('output_csv').value

        # Crea la cartella del CSV se non esiste
        os.makedirs(os.path.dirname(self.output_csv), exist_ok=True)

        # --- Action client Nav2 ---
        self.nav_client = ActionClient(self, NavigateToPose, 'navigate_to_pose')

        # --- Subscriptions per metriche ---
        self.create_subscription(Odometry, '/odom', self.on_odom, 30)
        self.create_subscription(LaserScan, '/scan', self.on_scan, 10)
        self.create_subscription(Twist, '/model/storm/cmd_vel', self.on_cmd, 30)

        # Stato metriche (reset a ogni run)
        self.reset_metrics()

        self.get_logger().info(
            f"BenchmarkRunner pronto. {self.n_runs} run verso "
            f"({self.goal_x:.2f}, {self.goal_y:.2f}). Output: {self.output_csv}"
        )

        # Avvia la sequenza dopo un attimo (lascia stabilizzare i subscriber)
        self.run_idx = 0
        self.create_timer(3.0, self.start_sequence_once)
        self._started = False

    # ----------------------------------------------------------------
    # Gestione metriche
    # ----------------------------------------------------------------
    def reset_metrics(self):
        self.t_start = None
        self.last_pose = None
        self.path_length = 0.0
        self.collisions = 0
        self.in_collision = False
        self.clearances = []
        self.angular_accels = []
        self.last_omega = None
        self.last_omega_t = None

    def on_odom(self, msg: Odometry):
        x = msg.pose.pose.position.x
        y = msg.pose.pose.position.y
        t = self.now_s()
        if self.last_pose is not None:
            self.path_length += math.hypot(x - self.last_pose[0], y - self.last_pose[1])
        self.last_pose = (x, y, t)

    def on_scan(self, msg: LaserScan):
        valid = [r for r in msg.ranges if math.isfinite(r) and r > 0.01]
        if not valid:
            return
        d_min = min(valid)
        self.clearances.append(d_min)
        if d_min < SAFETY_DISTANCE:
            if not self.in_collision:
                self.collisions += 1
                self.in_collision = True
        else:
            self.in_collision = False

    def on_cmd(self, msg: Twist):
        t = self.now_s()
        omega = msg.angular.z
        if self.last_omega is not None and self.last_omega_t is not None:
            dt = t - self.last_omega_t
            if dt > 1e-3:
                self.angular_accels.append((omega - self.last_omega) / dt)
        self.last_omega = omega
        self.last_omega_t = t

    def now_s(self):
        return self.get_clock().now().nanoseconds * 1e-9

    # ----------------------------------------------------------------
    # Sequenza principale
    # ----------------------------------------------------------------
    def start_sequence_once(self):
        if self._started:
            return
        self._started = True
        self.get_logger().info("Attendo l'action server navigate_to_pose...")
        self.nav_client.wait_for_server()
        self.get_logger().info("Action server pronto. Inizio benchmark.")
        self.run_next()

    def run_next(self):
        if self.run_idx >= self.n_runs:
            self.get_logger().info(
                f"BENCHMARK COMPLETATO: {self.n_runs} run salvate in {self.output_csv}"
            )
            rclpy.shutdown()
            return

        self.run_idx += 1
        self.get_logger().info(f"=== RUN {self.run_idx}/{self.n_runs} ===")
        self.reset_metrics()
        self.t_start = self.now_s()

        goal_msg = NavigateToPose.Goal()
        goal_msg.pose.header.frame_id = 'map'
        goal_msg.pose.header.stamp = self.get_clock().now().to_msg()
        goal_msg.pose.pose.position.x = self.goal_x
        goal_msg.pose.pose.position.y = self.goal_y
        qz, qw = yaw_to_quat(self.goal_yaw)
        goal_msg.pose.pose.orientation.z = qz
        goal_msg.pose.pose.orientation.w = qw

        send_future = self.nav_client.send_goal_async(goal_msg)
        send_future.add_done_callback(self.on_goal_response)

    def on_goal_response(self, future):
        goal_handle = future.result()
        if not goal_handle.accepted:
            self.get_logger().warn("Goal rifiutato! Salvo come fallito e proseguo.")
            self.finish_run(success=False)
            return
        self._goal_handle = goal_handle
        result_future = goal_handle.get_result_async()
        result_future.add_done_callback(self.on_result)

        # Timer di timeout
        self._timeout_timer = self.create_timer(self.timeout, self.on_timeout)

    def on_timeout(self):
        self.get_logger().warn(f"TIMEOUT ({self.timeout}s). Annullo il goal.")
        self._timeout_timer.cancel()
        if hasattr(self, '_goal_handle'):
            self._goal_handle.cancel_goal_async()
        self.finish_run(success=False)

    def on_result(self, future):
        # status 4 = SUCCEEDED
        status = future.result().status
        if hasattr(self, '_timeout_timer'):
            self._timeout_timer.cancel()
        success = (status == 4)
        if success:
            self.get_logger().info("GOAL RAGGIUNTO.")
        else:
            self.get_logger().warn(f"Goal terminato con status {status} (non success).")
        self.finish_run(success=success)

    # ----------------------------------------------------------------
    # Fine run: salva metriche, resetta posa, prossima run
    # ----------------------------------------------------------------
    def finish_run(self, success: bool):
        elapsed = self.now_s() - self.t_start if self.t_start else 0.0
        euclid = math.hypot(self.goal_x - self.start_x, self.goal_y - self.start_y)
        path_eff = (euclid / self.path_length) if self.path_length > 0 else 0.0
        smooth = ((sum(a * a for a in self.angular_accels) / len(self.angular_accels)) ** 0.5
                  if self.angular_accels else 0.0)
        clearance = (sum(self.clearances) / len(self.clearances)) if self.clearances else 0.0

        row = {
            'run': self.run_idx,
            'timestamp': datetime.now().isoformat(timespec='seconds'),
            'success': int(success),
            'time_to_goal_s': f"{elapsed:.2f}" if success else "",
            'path_length_m': f"{self.path_length:.3f}",
            'euclid_distance_m': f"{euclid:.3f}",
            'path_efficiency': f"{path_eff:.3f}",
            'collisions': self.collisions,
            'mean_clearance_m': f"{clearance:.3f}",
            'smoothness_jerk_rmsd': f"{smooth:.3f}",
        }

        write_header = not os.path.exists(self.output_csv)
        with open(self.output_csv, 'a', newline='') as f:
            w = csv.DictWriter(f, fieldnames=list(row.keys()))
            if write_header:
                w.writeheader()
            w.writerow(row)

        self.get_logger().info(f"Metriche run {self.run_idx} salvate: {row}")

        # Reset posa del robot allo spawn
        self.reset_robot_pose()

        # Pausa e prossima run (timer one-shot, non blocca lo spin)
        self._next_timer = self.create_timer(2.0, self._trigger_next)

    def _trigger_next(self):
        self._next_timer.cancel()
        self.run_next()

    def reset_robot_pose(self):
        """Teletrasporta il robot allo spawn via servizio Ignition set_pose."""
        qz, qw = yaw_to_quat(self.start_yaw)
        req = (
            f'name: "{self.robot_model}", '
            f'position: {{x: {self.start_x}, y: {self.start_y}, z: {self.start_z}}}, '
            f'orientation: {{x: 0, y: 0, z: {qz}, w: {qw}}}'
        )
        cmd = [
            'ign', 'service', '-s', f'/world/{self.world}/set_pose',
            '--reqtype', 'ignition.msgs.Pose',
            '--reptype', 'ignition.msgs.Boolean',
            '--timeout', '3000',
            '--req', req,
        ]
        try:
            result = subprocess.run(cmd, capture_output=True, text=True, timeout=5)
            if result.returncode == 0:
                self.get_logger().info("Robot riportato allo spawn.")
            else:
                self.get_logger().warn(f"Reset posa fallito: {result.stderr.strip()}")
        except Exception as e:
            self.get_logger().warn(f"Errore nel reset posa: {e}")
        # Lascia stabilizzare la fisica dopo il teletrasporto
        time.sleep(1.5)


def main():
    rclpy.init()
    node = BenchmarkRunner()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass


if __name__ == '__main__':
    main()
