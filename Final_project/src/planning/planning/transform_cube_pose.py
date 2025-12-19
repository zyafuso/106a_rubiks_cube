import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PointStamped

class TransformCubePose(Node):
    def __init__(self):
        super().__init__('transform_cube_pose')
        # Placeholder node to satisfy launch requirements
        # In our simulation, Perception publishes directly to the right frame
        self.get_logger().info("Transform node running (Placeholder mode)")

def main(args=None):
    rclpy.init(args=args)
    node = TransformCubePose()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()