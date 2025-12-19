import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PointStamped
from sensor_msgs.msg import Image
from tf2_ros import Buffer, TransformListener, LookupException, ConnectivityException, ExtrapolationException
import numpy as np
from rclpy.duration import Duration
from rclpy.time import Time
import tf2_geometry_msgs
from scipy.spatial.transform import Rotation as R
from collections import deque
import cv2
from cv_bridge import CvBridge
import yaml
import os
from rclpy.qos import qos_profile_sensor_data

class SensorFusionNode(Node):
    def __init__(self):
        super().__init__('sensor_fusion_node')

        self.active_cameras = ['cam1', 'cam2', 'cam3'] 
        self.output_frame = "base_link"
        self.marker_size = 0.05 

        grid_width_m = 0.100   
        grid_height_m = 0.1235 
        cube_side_m = 0.057    

        dx = grid_width_m / 2.0      
        dy = grid_height_m / 2.0
        dz = cube_side_m / 2.0  

        self.tag_config = {
            0: np.array([ dx,  dy, dz]), 
            1: np.array([-dx,  dy, dz]), 
            2: np.array([ dx, -dy, dz]), 
            3: np.array([-dx, -dy, dz])
        }

        self.latest_readings = {}
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        
        self.bridge = CvBridge()
        self.history = deque(maxlen=100)
        self.camera_intrinsics = {}
        self.subscriptions_list = []

        yaml_path = "/home/cc/ee106a/fa25/class/ee106a-aba/ros_workspaces2/106a-labs/Final_project/src/perception/perception/camera_intrinsics.yaml"
        
        if not os.path.exists(yaml_path):
            self.get_logger().error(f"CRITICAL: YAML file not found at {yaml_path}")
        else:
            self.get_logger().info(f"Found YAML config at {yaml_path}")

        for cam in self.active_cameras:
            if self.load_intrinsics(cam, yaml_path):
                self.sub = self.create_subscription(
                    Image, 
                    f'/{cam}/image_raw', 
                    lambda m, c=cam: self.image_callback(m, c), 
                    qos_profile=qos_profile_sensor_data
                )
                self.subscriptions_list.append(self.sub)
                self.get_logger().info(f"Subscribed to /{cam}/image_raw")
            else:
                self.get_logger().warn(f"Skipping subscription for {cam} due to load failure.")

        self.fused_pub = self.create_publisher(PointStamped, '/fused_target_position', 10)
        self.timer = self.create_timer(0.1, self.fuse_and_publish)
        
        self.get_logger().info("Fusion Node Initialization Complete.")

    def load_intrinsics(self, camera_name, yaml_file):
        try:
            with open(yaml_file, 'r') as f:
                data = yaml.safe_load(f)
                
            mtx_data = data['camera_matrix']['data']
            mtx = np.array(mtx_data).reshape(3, 3)
            dist_data = data['distortion_coefficients']['data']
            dist = np.array(dist_data)
            
            self.camera_intrinsics[camera_name] = {'mtx': mtx, 'dist': dist}
            return True
        except Exception as e:
            self.get_logger().error(f"Failed to parse intrinsics: {e}")
            return False

    def image_callback(self, msg, source_name):
        if source_name not in self.camera_intrinsics:
            return
        
        mtx = self.camera_intrinsics[source_name]['mtx']
        dist = self.camera_intrinsics[source_name]['dist']

        try:
            frame = self.bridge.imgmsg_to_cv2(msg, "bgr8")
        except Exception as e:
            self.get_logger().warn(f"CV Bridge error: {e}")
            return

        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)

        aruco_dict = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
        parameters = cv2.aruco.DetectorParameters_create()
        corners, ids, _ = cv2.aruco.detectMarkers(gray, aruco_dict, parameters=parameters)

        if ids is None:
            self.get_logger().info(f"{source_name}: No markers detected (Try moving the Cube closer)", throttle_duration_sec=2.0)
            return

        estimates_cam_frame = []
        ids_flat = ids.flatten()

        rvecs, tvecs, _ = cv2.aruco.estimatePoseSingleMarkers(corners, self.marker_size, mtx, dist)

        for i, marker_id in enumerate(ids_flat):
            if marker_id in self.tag_config:
                offset_vector = self.tag_config[marker_id]
                tvec = tvecs[i][0] 
                rvec = rvecs[i][0]
                R_mat, _ = cv2.Rodrigues(rvec)
                
                offset_in_cam_frame = R_mat @ offset_vector
                pos_center_cam = tvec + offset_in_cam_frame
                estimates_cam_frame.append(pos_center_cam)
            else:
                self.get_logger().warn(f"{source_name}: Ignored ID {marker_id} (I only want 0,1,2,3)", throttle_duration_sec=2.0)

        if not estimates_cam_frame:
            return

        avg_pos_cam = np.mean(estimates_cam_frame, axis=0)

        point_cam = PointStamped() 
        point_cam.header = msg.header 
        point_cam.point.x = float(avg_pos_cam[0])
        point_cam.point.y = float(avg_pos_cam[1])
        point_cam.point.z = float(avg_pos_cam[2])
        
        try:
            transform_stamped = self.tf_buffer.lookup_transform(
                self.output_frame,                  
                point_cam.header.frame_id, 
                Time(), 
                timeout=Duration(seconds=0.05) 
            )

            transformed_point = tf2_geometry_msgs.do_transform_point(point_cam, transform_stamped)
            
            self.latest_readings[source_name] = np.array([
                transformed_point.point.x,
                transformed_point.point.y,
                transformed_point.point.z
            ])
            
        except (LookupException, ConnectivityException, ExtrapolationException) as e:
            self.get_logger().warn(f"TF Error {source_name}: {e}", throttle_duration_sec=1.0)
        except Exception as e:
            self.get_logger().error(f"Unexpected error in transform: {e}")

    def fuse_and_publish(self):
        if len(self.history) < 100:
            if not self.latest_readings:
                self.get_logger().info("No readings to fuse yet (waiting for cameras...)", throttle_duration_sec=2.0)
            else:
                instant_sum = np.zeros(3)
                instant_count = 0.0

                for source, pos in self.latest_readings.items():
                    instant_sum += pos
                    instant_count += 1.0

                if instant_count > 0:
                    instant_avg = instant_sum / instant_count
                    self.history.append(instant_avg)
                    self.get_logger().info(f"Collecting Sample: {len(self.history)}/100")
                    
                    if len(self.history) == 100:
                        self.get_logger().info("--- TARGET LOCKED: 100 SAMPLES REACHED ---")

        if self.history:
            history_array = np.array(self.history)
            smoothed_pos = np.mean(history_array, axis=0)

            msg = PointStamped()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.header.frame_id = self.output_frame
            msg.point.x = smoothed_pos[0]
            msg.point.y = smoothed_pos[1]
            msg.point.z = smoothed_pos[2]

            self.fused_pub.publish(msg)
            
            if len(self.history) >= 100:
                self.get_logger().info(f"PUBLISHING LOCKED POS: [{msg.point.x:.3f}, {msg.point.y:.3f}, {msg.point.z:.3f}]", throttle_duration_sec=2.0)

def main(args=None):
    rclpy.init(args=args)
    node = SensorFusionNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()
