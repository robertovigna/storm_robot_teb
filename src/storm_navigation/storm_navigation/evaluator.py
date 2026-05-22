#!/usr/bin/env python3
"""
evaluator.py — Nodo ROS 2 per la valutazione quantitativa delle performance di navigazione.

Si subscriba ai topic chiave di Nav2 e Gazebo per calcolare 7 metriche durante
una run di navigazione:

  1) Success rate          : il goal e' stato raggiunto entro il timeout?
  2) Collisioni            : numero di volte che min(/scan) < SAFETY_DISTANCE
  3) Tempo al goal         : secondi dal goal received al goal reached
  4) Lunghezza path        : metri percorsi vs distanza euclidea ideale (efficiency ratio)
  5) Smoothness            : std-dev del jerk angolare (variazione di accelerazione)
  6) Clearance media       : distanza media dai muri durante navigazione
  7) Recovery triggered    : numero di volte che behavior_server ha eseguito spin/backup

Le metriche vengono salvate in un CSV alla fine della run.

Uso (standalone):
  ros2 run storm_navigation evaluator --ros-args -p output_csv:=/tmp/run01.csv \\
      -p run_label:=TEB_corridor -p goal_x:=-2.3 -p goal_y:=-1.0
"""

import math
import csv
import time
from collections import deque

import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import Twist, PoseStamped
from action_msgs.msg import GoalStatusArray


SAFETY_DISTANCE = 0.18  # m, soglia sotto la quale si conta una "collisione"
GOAL_REACHED_DISTANCE = 0.20  # m, soglia per considerare il goal raggiunto


def yaw_from_quat(q):
    """Estrae yaw da quaternione."""
    siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
    cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny_cosp, cosy_cosp)


class Evaluator(Node):
    def __init__(self):
        super().__init__('evaluator')

        # Parametri
        self.declare_parameter('output_csv', '/tmp/teb_eval.csv')
        self.declare_parameter('run_label', 'run_default')
        self.declare_parameter('goal_x', 0.0)
        self.declare_parameter('goal_y', 0.0)
        self.declare_parameter('start_x', -2.3)
        self.declare_parameter('start_y', -3.0)
        self.declare_parameter('timeout_s', 120.0)

        self.output_csv = self.get_parameter('output_csv').value
        self.run_label = self.get_parameter('run_label').value
        self.goal_x = float(self.get_parameter('goal_x').value)
        self.goal_y = float(self.get_parameter('goal_y').value)
        self.start_x = float(self.get_parameter('start_x').value)
        self.start_y = float(self.get_parameter('start_y').value)
        self.timeout = float(self.get_parameter('timeout_s').value)

        # Stato
        self.t_start = self.get_clock().now().nanoseconds * 1e-9
        self.last_pose = None     # (x, y, yaw, time)
        self.path_length = 0.0
        self.collisions = 0
        self.in_collision = False  # debounce
        self.clearances = []       # distanza minima al muro a ogni scan
        self.angular_accels = []   # storia per smoothness
        self.last_omega = None
        self.last_omega_t = None
        self.recovery_count = 0
        self.last_recovery_active = False
        self.success = False
        self.reached_at = None

        # Subscriptions
        self.create_subscription(Odometry, '/odom', self.on_odom, 30)
        self.create_subscription(LaserScan, '/scan', self.on_scan, 10)
        self.create_subscription(Twist, '/model/storm/cmd_vel', self.on_cmd, 30)
        # behavior_server pubblica feedback delle recovery sul topic seguente
        # (usiamo il count delle transizioni 'STATUS_EXECUTING')
        try:
            self.create_subscription(
                GoalStatusArray, '/behavior_server/_action/status',
                self.on_recovery_status, 10
            )
        except Exception:
            pass  # se il topic non esiste, niente da fare

        # Timer di monitoraggio
        self.timer = self.create_timer(0.5, self.tick)

        self.get_logger().info(
            f"Evaluator started. Goal=({self.goal_x:.2f}, {self.goal_y:.2f}). "
            f"Timeout={self.timeout}s. Output={self.output_csv}"
        )

    # --------------- callbacks ---------------

    def on_odom(self, msg: Odometry):
        # NOTA: pose in frame odom; usiamo come "spazio percorso" senza preoccuparci della TF map,
        # tanto il delta cumulato e' invariante.
        x = msg.pose.pose.position.x
        y = msg.pose.pose.position.y
        yaw = yaw_from_quat(msg.pose.pose.orientation)
        t = self.get_clock().now().nanoseconds * 1e-9
        if self.last_pose is not None:
            dx = x - self.last_pose[0]
            dy = y - self.last_pose[1]
            self.path_length += math.hypot(dx, dy)
        self.last_pose = (x, y, yaw, t)

    def on_scan(self, msg: LaserScan):
        # Filtra inf/NaN
        valid = [r for r in msg.ranges if math.isfinite(r) and r > 0.01]
        if not valid:
            return
        d_min = min(valid)
        self.clearances.append(d_min)
        # Conteggio collisioni (debounce: una collisione = un evento sotto soglia,
        # poi finche' non torna sopra non riconta)
        if d_min < SAFETY_DISTANCE:
            if not self.in_collision:
                self.collisions += 1
                self.in_collision = True
        else:
            self.in_collision = False

    def on_cmd(self, msg: Twist):
        # Smoothness: misuriamo variazione di velocita' angolare (proxy del jerk)
        t = self.get_clock().now().nanoseconds * 1e-9
        omega = msg.angular.z
        if self.last_omega is not None and self.last_omega_t is not None:
            dt = t - self.last_omega_t
            if dt > 1e-3:
                domega_dt = (omega - self.last_omega) / dt
                self.angular_accels.append(domega_dt)
        self.last_omega = omega
        self.last_omega_t = t

    def on_recovery_status(self, msg: GoalStatusArray):
        # Contiamo le transizioni a EXECUTING (status code 2 = STATUS_EXECUTING)
        currently_active = any(s.status == 2 for s in msg.status_list)
        if currently_active and not self.last_recovery_active:
            self.recovery_count += 1
        self.last_recovery_active = currently_active

    # --------------- loop principale ---------------

    def tick(self):
        if self.last_pose is None:
            return

        x, y, _, _ = self.last_pose
        # Distanza al goal in coordinate odom (assumendo che start_x/y sia coerente con (0,0) di odom
        # NON e' il caso esatto, ma per goal a meno di pochi metri questa approssimazione e' ok.
        # In versione piu' rigorosa si farebbe TF map->base_footprint.
        dist_to_goal = math.hypot(x - (self.goal_x - self.start_x),
                                  y - (self.goal_y - self.start_y))

        elapsed = self.get_clock().now().nanoseconds * 1e-9 - self.t_start

        if dist_to_goal < GOAL_REACHED_DISTANCE and not self.success:
            self.success = True
            self.reached_at = elapsed
            self.get_logger().info(f"GOAL REACHED in {elapsed:.2f}s")
            self.save_and_exit()
            return

        if elapsed > self.timeout:
            self.get_logger().warn(f"TIMEOUT after {elapsed:.2f}s")
            self.save_and_exit()
            return

    # --------------- output ---------------

    def save_and_exit(self):
        # Compute final metrics
        euclid_distance = math.hypot(self.goal_x - self.start_x,
                                     self.goal_y - self.start_y)
        path_efficiency = (euclid_distance / self.path_length) if self.path_length > 0 else 0.0
        smoothness_std = (
            (sum(a * a for a in self.angular_accels) / len(self.angular_accels)) ** 0.5
            if self.angular_accels else 0.0
        )
        mean_clearance = sum(self.clearances) / len(self.clearances) if self.clearances else 0.0
        time_to_goal = self.reached_at if self.success else float('nan')

        row = {
            'run_label': self.run_label,
            'success': int(self.success),
            'time_to_goal_s': f"{time_to_goal:.3f}" if self.success else "",
            'path_length_m': f"{self.path_length:.3f}",
            'euclid_distance_m': f"{euclid_distance:.3f}",
            'path_efficiency': f"{path_efficiency:.3f}",
            'collisions': self.collisions,
            'mean_clearance_m': f"{mean_clearance:.3f}",
            'smoothness_jerk_rmsd': f"{smoothness_std:.3f}",
            'recoveries_triggered': self.recovery_count,
        }

        # Append al CSV (header se nuovo file)
        write_header = False
        try:
            with open(self.output_csv, 'r'):
                pass
        except FileNotFoundError:
            write_header = True

        with open(self.output_csv, 'a', newline='') as f:
            writer = csv.DictWriter(f, fieldnames=list(row.keys()))
            if write_header:
                writer.writeheader()
            writer.writerow(row)

        self.get_logger().info(f"Metrics saved to {self.output_csv}")
        for k, v in row.items():
            self.get_logger().info(f"  {k}: {v}")

        rclpy.shutdown()


def main():
    rclpy.init()
    node = Evaluator()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass


if __name__ == '__main__':
    main()
