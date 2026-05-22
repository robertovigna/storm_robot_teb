#!/usr/bin/env python3
"""
odom_to_tf.py — Legge /odom (nav_msgs/Odometry) e pubblica la TF odom->base_footprint.

Questo nodo serve come workaround per ros_gz_bridge che, con alcune versioni di
Ignition Fortress + ROS 2 Humble, non riesce a tradurre correttamente il topic
/model/<robot>/tf (ignition.msgs.Pose_V) nel topic /tf di ROS.

Visto che il plugin DiffDrive di Ignition pubblica regolarmente /odom, questo nodo
si limita a leggerlo e a ripubblicarlo come TransformStamped (frame_id=odom,
child_frame_id=base_footprint), che è esattamente cio' che Nav2 si aspetta.
"""

import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from geometry_msgs.msg import TransformStamped
from tf2_ros import TransformBroadcaster


class OdomToTF(Node):
    def __init__(self):
        super().__init__('odom_to_tf')
        self.br = TransformBroadcaster(self)
        self.sub = self.create_subscription(Odometry, '/odom', self.cb, 30)
        self.get_logger().info(
            "odom_to_tf node started: republishing /odom as TF odom->base_footprint"
        )

    def cb(self, msg: Odometry):
        t = TransformStamped()
        t.header.stamp = msg.header.stamp
        t.header.frame_id = msg.header.frame_id      # 'odom'
        t.child_frame_id = msg.child_frame_id        # 'base_footprint'
        t.transform.translation.x = msg.pose.pose.position.x
        t.transform.translation.y = msg.pose.pose.position.y
        t.transform.translation.z = msg.pose.pose.position.z
        t.transform.rotation = msg.pose.pose.orientation
        self.br.sendTransform(t)


def main():
    rclpy.init()
    node = OdomToTF()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
