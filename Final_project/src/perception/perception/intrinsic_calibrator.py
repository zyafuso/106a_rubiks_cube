#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from cv_bridge import CvBridge
import cv2
import numpy as np
import yaml
import os

class IntrinsicCalibrator(Node):
    def __init__(self):
        super().__init__('intrinsic_calibrator')

        self.declare_parameter('camera_name', 'cam1')
        self.camera_name = self.get_parameter('camera_name').get_parameter_value().string_value

        self.output_file = f"/tmp/{self.camera_name}_info.yaml"
        
        grid_width_m = 0.100    # 10cm
        grid_height_m = 0.1235  # 12.35cm
        marker_size = 0.05      # 5cm 

        # Finding center of 2x2 Aruco Grid
        dx = grid_width_m / 2.0      
        dy = grid_height_m / 2.0     
        h = marker_size / 2.0        

        self.tag_corners_3d = {}

        def get_corners(cx, cy, z=0.0):
            return np.array([
                [cx - h, cy - h, z], 
                [cx + h, cy - h, z], 
                [cx + h, cy + h, z], 
                [cx - h, cy + h, z]  
            ], dtype=np.float32)

        self.tag_corners_3d[0] = get_corners(-dx, -dy) # ID 0
        self.tag_corners_3d[1] = get_corners( dx, -dy) # ID 1
        self.tag_corners_3d[2] = get_corners(-dx,  dy) # ID 2
        self.tag_corners_3d[3] = get_corners( dx,  dy) # ID 3

        self.bridge = CvBridge()
        self.obj_points = [] 
        self.img_points = [] 
        self.sample_count = 0
        self.required_samples = 80 
        self.calibrated = False

        self.subscription = self.create_subscription(
            Image,
            f'/{self.camera_name}/image_raw',
            self.image_callback,
            10)
            
        self.get_logger().info(f"Intrinsic Calibrator for {self.camera_name} started.")
        self.get_logger().info(f"Looking for tags 0,1,2,3 (Grid: {grid_width_m}x{grid_height_m}m).")
        self.get_logger().info(f"Collecting {self.required_samples} samples...")

    def image_callback(self, msg):
        if self.calibrated:
            return

        frame = self.bridge.imgmsg_to_cv2(msg, "bgr8")
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        
        aruco_dict = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
        parameters = cv2.aruco.DetectorParameters()
        corners, ids, _ = cv2.aruco.detectMarkers(gray, aruco_dict, parameters=parameters)

        if ids is None:
            return

        current_frame_obj = []
        current_frame_img = []
        
        ids_flat = ids.flatten()
        tags_found = 0
        
        for i, marker_id in enumerate(ids_flat):
            if marker_id in self.tag_corners_3d:

                current_frame_obj.append(self.tag_corners_3d[marker_id])

                current_frame_img.append(corners[i][0])
                
                tags_found += 1

        if tags_found == 4:

            obj_pts_flat = np.vstack(current_frame_obj)
            img_pts_flat = np.vstack(current_frame_img)

            self.obj_points.append(obj_pts_flat)
            self.img_points.append(img_pts_flat)
            self.sample_count += 1
            
            if self.sample_count % 10 == 0:
                self.get_logger().info(f"Progress: {self.sample_count}/{self.required_samples}")
            
            if self.sample_count >= self.required_samples:
                self.calibrate(gray.shape[::-1])

    def calibrate(self, image_size):
        self.calibrated = True
        self.get_logger().info("Target samples reached. Computing Intrinsics...")

        camera_matrix_init = np.eye(3)
        dist_coeffs_init = np.zeros(5)

        flags = cv2.CALIB_RATIONAL_MODEL
        
        ret, mtx, dist, rvecs, tvecs = cv2.calibrateCamera(
            self.obj_points, 
            self.img_points, 
            image_size, 
            None, 
            None,
            flags=flags
        )
        
        # Reprojection Error
        total_error = 0
        total_points = 0
        for i in range(len(self.obj_points)):
            imgpoints2, _ = cv2.projectPoints(self.obj_points[i], rvecs[i], tvecs[i], mtx, dist)
            error = cv2.norm(self.img_points[i], imgpoints2.reshape(-1, 2), cv2.NORM_L2)
            total_error += error*error
            total_points += len(self.obj_points[i])
        
        mean_error = np.sqrt(total_error / total_points)
        
        self.get_logger().info(f"Calibration Result: RMS Error = {ret:.4f}")
        self.get_logger().info(f"Reprojection Error = {mean_error:.4f} pixels")
        self.get_logger().info(f"Camera Matrix:\n{mtx}")
        self.get_logger().info(f"Distortion:\n{dist}")
        
        self.save_yaml(mtx, dist, image_size, mean_error)

        self.get_logger().info("Calibration saved. Exiting...")
        raise SystemExit

    def save_yaml(self, mtx, dist, image_size, error):
        calib_data = {
            'image_width': image_size[0],
            'image_height': image_size[1],
            'camera_name': self.camera_name,
            'camera_matrix': {
                'rows': 3,
                'cols': 3,
                'data': mtx.flatten().tolist()
            },
            'distortion_model': 'plumb_bob',
            'distortion_coefficients': {
                'rows': 1,
                'cols': 5,
                'data': dist.flatten().tolist()
            },
            'rectification_matrix': {
                'rows': 3,
                'cols': 3,
                'data': np.eye(3).flatten().tolist()
            },
            'projection_matrix': {
                'rows': 3,
                'cols': 4,
                'data': np.hstack((mtx, np.zeros((3,1)))).flatten().tolist()
            },
            'rms_error': float(error)
        }
        
        with open(self.output_file, 'w') as f:
            yaml.dump(calib_data, f)
        self.get_logger().info(f"YAML saved to {self.output_file}")

def main(args=None):
    rclpy.init(args=args)
    node = IntrinsicCalibrator()
    try:
        rclpy.spin(node)
    except SystemExit:
        pass
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
