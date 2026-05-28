#!/usr/bin/env python3
"""
odom_to_tf.py — Pubblica la TF odom->base_footprint usando la posa "ground truth"
di Gazebo Ignition, invece dell'odometria calcolata dalle ruote.

MOTIVAZIONE:
L'odometria del plugin DiffDrive di Ignition (calcolata dalla rotazione delle ruote)
accumula un errore di deriva (drift), specialmente nell'orientamento, quando il robot
compie manovre di rotazione. Questo drift fa sì che il laser scan venga proiettato in
posizioni errate sul costmap, generando "ostacoli fantasma" che bloccano il global
planner.

SOLUZIONE:
In simulazione abbiamo accesso alla posa ESATTA del robot (ground truth), che Ignition
pubblica su /world/<world>/dynamic_pose/info come ignition.msgs.Pose_V. Il
ros_gz_bridge converte questo in tf2_msgs/msg/TFMessage. Questo nodo legge quella posa
e la ripubblica come TF odom->base_footprint, eliminando completamente il drift.

NOTA SUI FRAME:
La ground truth di Gazebo è espressa nel frame "world" di Ignition, che per costruzione
coincide con il frame "map" di Nav2 (il robot viene spawnato nel world e la mappa è
stata generata da quello stesso world). Per questo motivo, quando si usa questo nodo, la
TF statica map->odom deve essere l'IDENTITA' (0,0,0), non più (-2.3,-3.0,yaw=1.57).

Il messaggio TFMessage bridged contiene una lista di transform, uno per ogni link del
modello. A noi interessa solo quello del corpo principale del robot, identificato da
child_frame_id == 'storm' (il nome del modello). Lo ripubblichiamo come
odom->base_footprint.
"""

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import TransformStamped
from tf2_msgs.msg import TFMessage
from tf2_ros import TransformBroadcaster


class GroundTruthToTF(Node):
    def __init__(self):
        super().__init__('odom_to_tf')

        # Nome del modello robot in Gazebo (il frame_id che cerchiamo nel Pose_V)
        self.declare_parameter('robot_model_name', 'storm')
        self.robot_name = self.get_parameter('robot_model_name').value

        # Topic ground truth bridged da Ignition (Pose_V -> TFMessage).
        # Nel sim.launch.py viene rimappato da /world/<world>/dynamic_pose/info
        # al nome fisso /ground_truth_pose, indipendente dal world.
        self.declare_parameter('ground_truth_topic', '/ground_truth_pose')
        gt_topic = self.get_parameter('ground_truth_topic').value

        self.br = TransformBroadcaster(self)
        self.sub = self.create_subscription(TFMessage, gt_topic, self.cb, 30)

        self.get_logger().info(
            f"odom_to_tf (ground-truth mode) started. "
            f"Reading model '{self.robot_name}' pose from '{gt_topic}', "
            f"publishing TF odom->base_footprint."
        )

    def cb(self, msg: TFMessage):
        # Il Pose_V bridged contiene una lista di transform, uno per ogni link.
        # Cerchiamo quello del corpo principale del robot (child_frame_id == nome modello).
        for tr in msg.transforms:
            if tr.child_frame_id == self.robot_name:
                t = TransformStamped()
                # IMPORTANTE: la ground truth di Ignition arriva con timestamp = 0,
                # che rompe la catena TF (il laser scan viene scartato perche' non trova
                # una trasformazione valida al suo istante). Usiamo quindi il tempo
                # corrente del clock di simulazione (use_sim_time=True garantisce che
                # sia il tempo di Gazebo, coerente con i timestamp del laser).
                t.header.stamp = self.get_clock().now().to_msg()
                t.header.frame_id = 'odom'
                t.child_frame_id = 'base_footprint'
                t.transform = tr.transform
                self.br.sendTransform(t)
                return


def main():
    rclpy.init()
    node = GroundTruthToTF()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
