#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from ros2_aruco_interfaces.msg import ArucoMarkers
from geometry_msgs.msg import TransformStamped
from tf2_ros import TransformBroadcaster
from scipy.spatial.transform import Rotation as R
import numpy as np

class ExtrinsicCalibrator(Node):
    def __init__(self):
        super().__init__('extrinsic_calibrator')

        self.active_cameras = ['cam1', 'cam2', 'cam3'] # Can utilize 3 cameras, our implementation ended up using 1
        self.ref_tag_id = 10  # 8 = Astroboy; 9 = WALL-E
        self.world_frame = "base_link"
        
        self.G_m_b = np.array([
            [-1, 0, 0, 0.0],
            [ 0, 0, 1, 0.16],
            [ 0, 1, 0, -0.13],
            [ 0, 0, 0, 1.0]
        ])

        self.tf_broadcaster = TransformBroadcaster(self)

        for cam in self.active_cameras:
            topic = f'/{cam}/aruco_markers'
            frame_id = f'{cam}_link'

            self.create_subscription(
                ArucoMarkers, 
                topic, 
                lambda msg, c=frame_id: self.process_marker(msg, c), 
                10
            )

        self.get_logger().info(f"Calibrator listening to: {self.active_cameras} for Tag {self.ref_tag_id}")

    def process_marker(self, msg, camera_frame_id):
        if self.ref_tag_id not in msg.marker_ids:
            return

        idx = msg.marker_ids.index(self.ref_tag_id)
        pose_cam = msg.poses[idx]

        t_c_m = np.array([pose_cam.position.x, pose_cam.position.y, pose_cam.position.z])
        r_c_m = R.from_quat([pose_cam.orientation.x, pose_cam.orientation.y, 
                             pose_cam.orientation.z, pose_cam.orientation.w]).as_matrix()
        
        T_c_m = np.eye(4)
        T_c_m[:3, :3] = r_c_m
        T_c_m[:3, 3] = t_c_m

        T_c_b = T_c_m @ self.G_m_b

        T_b_c = np.linalg.inv(T_c_b)

        current_time = self.get_clock().now().to_msg()
        self.broadcast_tf(T_b_c, camera_frame_id, current_time)

    def broadcast_tf(self, T_matrix, child_frame, stamp):
        t = TransformStamped()
        t.header.stamp = stamp
        t.header.frame_id = self.world_frame
        t.child_frame_id = child_frame

        t.transform.translation.x = T_matrix[0, 3]
        t.transform.translation.y = T_matrix[1, 3]
        t.transform.translation.z = T_matrix[2, 3]

        q = R.from_matrix(T_matrix[:3, :3]).as_quat()
        t.transform.rotation.x = q[0]
        t.transform.rotation.y = q[1]
        t.transform.rotation.z = q[2]
        t.transform.rotation.w = q[3]

        self.tf_broadcaster.sendTransform(t)

def main(args=None):
    rclpy.init(args=args)
    node = ExtrinsicCalibrator()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()
