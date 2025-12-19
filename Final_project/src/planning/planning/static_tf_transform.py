#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import TransformStamped
from tf2_ros import StaticTransformBroadcaster
import numpy as np

class ConstantTransformPublisher(Node):
    def __init__(self):
        super().__init__('constant_tf_publisher')
        self.br = StaticTransformBroadcaster(self)

        # We simulate that the ArUco tag is fixed at this location on the table
        # x=0.5m forward, y=0.0m centered
        self.transform = TransformStamped()
        self.transform.header.frame_id = "base_link"
        self.transform.child_frame_id = "cube_holder_link"

        self.transform.transform.translation.x = 0.5
        self.transform.transform.translation.y = 0.0
        self.transform.transform.translation.z = 0.0

        # Identity rotation (0,0,0)
        self.transform.transform.rotation.x = 0.0
        self.transform.transform.rotation.y = 0.0
        self.transform.transform.rotation.z = 0.0
        self.transform.transform.rotation.w = 1.0

        self.timer = self.create_timer(0.1, self.broadcast_tf)
        self.get_logger().info("Broadcasting ArUco Tag Location (cube_holder_link)...")

    def broadcast_tf(self):
        self.transform.header.stamp = self.get_clock().now().to_msg()
        self.br.sendTransform(self.transform)

def main():
    rclpy.init()
    node = ConstantTransformPublisher()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()