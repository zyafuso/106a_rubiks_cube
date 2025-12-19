import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image, CameraInfo
from cv_bridge import CvBridge
import cv2
import os

class USBCameraNode(Node):
    def __init__(self):
        super().__init__('usb_cam_node')
        
        # --- Parameters ---
        self.declare_parameter('video_device', '/dev/video0')
        self.declare_parameter('frame_id', 'camera_link')
        self.declare_parameter('width', 640)
        self.declare_parameter('height', 480)
        
        self.device_path = self.get_parameter('video_device').value
        self.frame_id = self.get_parameter('frame_id').value
        self.width = self.get_parameter('width').value
        self.height = self.get_parameter('height').value
        
        # --- Publishers ---
        self.image_pub = self.create_publisher(Image, 'image_raw', 10)
        self.info_pub = self.create_publisher(CameraInfo, 'camera_info', 10)
        
        # --- Camera Setup ---
        # Handle /dev/videoX string or integer index
        device_idx = self.device_path
        if isinstance(device_idx, str) and device_idx.startswith('/dev/video'):
            device_idx = int(device_idx.replace('/dev/video', ''))
            
        self.cap = cv2.VideoCapture(device_idx)
        
        if not self.cap.isOpened():
            self.get_logger().error(f"Could not open video device '{self.device_path}'")
            # Don't exit, just let it fail gracefully or retry logic could be added
        else:
            # Set Resolution
            self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, self.width)
            self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, self.height)
            self.get_logger().info(f"Opened {self.device_path} at {self.width}x{self.height}")

        self.bridge = CvBridge()
        
        # Publish at ~30Hz
        self.timer = self.create_timer(1.0/30.0, self.timer_callback)

    def timer_callback(self):
        if not self.cap.isOpened():
            return

        ret, frame = self.cap.read()
        if ret:
            stamp = self.get_clock().now().to_msg()
            
            # --- Publish Image ---
            msg = self.bridge.cv2_to_imgmsg(frame, encoding="bgr8")
            msg.header.stamp = stamp
            msg.header.frame_id = self.frame_id
            self.image_pub.publish(msg)
            
            # --- Publish Camera Info (Basic) ---
            # Ideally, load this from a .yaml file. Here we send a basic uncalibrated msg
            # so downstream nodes don't hang waiting for it.
            info = CameraInfo()
            info.header = msg.header
            info.width = self.width
            info.height = self.height
            info.distortion_model = "plumb_bob"
            # Identity matrix for K (focal lengths approx width/2 is a generic guess)
            f = self.width / 2.0
            cx = self.width / 2.0
            cy = self.height / 2.0
            info.k = [f, 0.0, cx, 0.0, f, cy, 0.0, 0.0, 1.0]
            info.d = [0.0, 0.0, 0.0, 0.0, 0.0] # No distortion
            info.r = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
            info.p = [f, 0.0, cx, 0.0, 0.0, f, cy, 0.0, 0.0, 0.0, 1.0, 0.0]
            
            self.info_pub.publish(info)

    def __del__(self):
        if hasattr(self, 'cap') and self.cap.isOpened():
            self.cap.release()

def main(args=None):
    rclpy.init(args=args)
    node = USBCameraNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()