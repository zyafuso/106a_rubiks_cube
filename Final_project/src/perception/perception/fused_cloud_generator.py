#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import PointCloud2, PointField
from geometry_msgs.msg import PointStamped
from std_msgs.msg import Header
import numpy as np
import struct

class FusedCloudGenerator(Node):
    def __init__(self):
        super().__init__('fused_cloud_generator')
        
        self.output_topic = '/camera/camera/depth/color/points' 
        self.input_topic = '/fused_target_position'
        
        self.current_pos = None # [x, y, z]
        self.current_frame = "base_link"

        self.sub = self.create_subscription(
            PointStamped, 
            self.input_topic, 
            self.listener_callback, 
            10
        )

        self.pub = self.create_publisher(PointCloud2, self.output_topic, 10)

        self.timer = self.create_timer(0.1, self.publish_cloud)
        
        self.get_logger().info(f"Listening to {self.input_topic} -> Publishing Cloud to {self.output_topic}")

    def listener_callback(self, msg: PointStamped):
        # Update the center position when Fusion computes a new one
        self.current_pos = [msg.point.x, msg.point.y, msg.point.z]
        self.current_frame = msg.header.frame_id

    def publish_cloud(self):
        if self.current_pos is None:
            return
            
        num_points = 100
        center_x, center_y, center_z = self.current_pos
        
        cloud_data = []
        for i in range(num_points):
            x = center_x + np.random.normal(0, 0.01)
            y = center_y + np.random.normal(0, 0.01)
            z = center_z + np.random.normal(0, 0.01)

            pt_data = struct.pack('fff', x, y, z)
            cloud_data.append(pt_data)

        msg = PointCloud2()
        msg.header = Header()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.current_frame 
        
        msg.height = 1
        msg.width = num_points
        msg.fields = [
            PointField(name='x', offset=0, datatype=PointField.FLOAT32, count=1),
            PointField(name='y', offset=4, datatype=PointField.FLOAT32, count=1),
            PointField(name='z', offset=8, datatype=PointField.FLOAT32, count=1)
        ]
        msg.is_bigendian = False
        msg.point_step = 12
        msg.row_step = 12 * num_points
        msg.is_dense = True
        msg.data = b''.join(cloud_data)
        
        self.pub.publish(msg)

def main(args=None):
    rclpy.init(args=args)
    node = FusedCloudGenerator()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
