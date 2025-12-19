#!/usr/bin/env python3
import sys
import time
import copy
import numpy as np

import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient

# ROS 2 Messages and Services
from geometry_msgs.msg import Pose, PoseStamped, Point, Quaternion
from moveit_msgs.msg import RobotState, CollisionObject
from moveit_msgs.srv import GetCartesianPath, GetMotionPlan # Added GetMotionPlan
from moveit_msgs.msg import PositionConstraint, OrientationConstraint, Constraints
from shape_msgs.msg import SolidPrimitive
from moveit_msgs.action import ExecuteTrajectory
from shape_msgs.msg import SolidPrimitive
from visualization_msgs.msg import Marker
from tf2_ros import Buffer, TransformListener

class SimplePathPlanner(Node):
    def __init__(self):
        super().__init__('simple_path_planner')
        
        # --- CONFIGURATION ---
        self.group_name = "ur_manipulator"
        # Make sure these match your robot's actual link names
        self.eef_link = "tool0" 
        self.base_frame = "base_link"

        # --- SETUP INTERFACES ---
        # 1. TF Listener (to get current pose)
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        
        # 2. Service Client for Cartesian Path
        self.cartesian_path_client = self.create_client(GetCartesianPath, 'compute_cartesian_path')
        
        # 3. Action Client for Execution
        self.execute_client = ActionClient(self, ExecuteTrajectory, 'execute_trajectory')
        
        # 4. Publishers
        self.marker_pub = self.create_publisher(Marker, '/visualization_marker', 10)
        self.collision_pub = self.create_publisher(CollisionObject, '/collision_object', 10)

        self.get_logger().info("Waiting for MoveIt services...")
        # Note: We don't block here forever in init, logic happens in main
    
    def wait_for_services(self):
        """Waits for necessary services to be available."""
        while not self.cartesian_path_client.wait_for_service(timeout_sec=1.0):
            self.get_logger().info('Service compute_cartesian_path not available, waiting again...')
        self.get_logger().info("Services ready.")

    def get_current_pose(self):
        """Gets the current pose of the end-effector via TF, spinning while waiting."""
        self.get_logger().info("Waiting for transform...")
        
        # Try for up to 5 seconds
        end_time = time.time() + 5.0
        
        while time.time() < end_time:
            # Important: spin_once allows the TF listener to process incoming messages
            rclpy.spin_once(self, timeout_sec=0.1)
            
            try:
                # Check for the latest available transform
                if self.tf_buffer.can_transform(self.base_frame, self.eef_link, rclpy.time.Time()):
                    t = self.tf_buffer.lookup_transform(self.base_frame, self.eef_link, rclpy.time.Time())
                    p = Pose()
                    p.position.x = t.transform.translation.x
                    p.position.y = t.transform.translation.y
                    p.position.z = t.transform.translation.z
                    p.orientation = t.transform.rotation
                    return p
            except Exception as e:
                pass
                
        self.get_logger().warn("Transform wait timed out.")
        return None

    def add_collision_objects(self):
        """Publishes collision objects to the planning scene."""
        # 1. Table
        table = CollisionObject()
        table.header.frame_id = self.base_frame
        table.id = "table"
        
        table_prim = SolidPrimitive()
        table_prim.type = SolidPrimitive.BOX
        table_prim.dimensions = [2.0, 1.0, 0.1]
        
        table_pose = Pose()
        table_pose.position.x = 0.5; table_pose.position.y = 0.0; table_pose.position.z = -0.151
        table_pose.orientation.w = 1.0
        
        table.primitives.append(table_prim)
        table.primitive_poses.append(table_pose)
        table.operation = CollisionObject.ADD
        
        # 2. Cube
        cube_height = 0.0508
        cube = CollisionObject()
        cube.header.frame_id = self.base_frame
        cube.id = "rubiks_cube"
        
        cube_prim = SolidPrimitive()
        cube_prim.type = SolidPrimitive.BOX
        cube_prim.dimensions = [cube_height, cube_height, cube_height]
        
        cube_pose = Pose()
        cube_pose.position.x = 0.4; cube_pose.position.y = 0.0
        cube_pose.position.z = 0.05 + (cube_height / 2.0)
        cube_pose.orientation.w = 1.0
        
        cube.primitives.append(cube_prim)
        cube.primitive_poses.append(cube_pose)
        cube.operation = CollisionObject.ADD

        # Publish
        self.collision_pub.publish(table)
        self.collision_pub.publish(cube)
        self.get_logger().info("Collision objects published.")
        
        # Spin briefly to ensure message is sent
        for _ in range(10):
            rclpy.spin_once(self, timeout_sec=0.1)

    def publish_markers(self, waypoints):
        """Visualizes waypoints in RViz."""
        marker = Marker()
        marker.header.frame_id = self.base_frame
        marker.header.stamp = self.get_clock().now().to_msg()
        marker.ns = "path"
        marker.id = 0
        marker.type = Marker.LINE_STRIP
        marker.action = Marker.ADD
        marker.scale.x = 0.005
        marker.color.g = 1.0; marker.color.a = 1.0
        
        for wp in waypoints:
            marker.points.append(wp.position)
            
        self.marker_pub.publish(marker)

    def main_logic(self):
        # 0. Wait for services
        self.wait_for_services()

        # 1. Setup Scene
        self.add_collision_objects()

        # 2. Define Waypoints
        current_pose = self.get_current_pose()
        if current_pose is None:
            self.get_logger().error("Could not get current pose (TF missing). Is the robot driver/simulator running?")
            return

        waypoints = [current_pose]
        
        # --- Constants ---
        CUBE_HEIGHT = 0.0508
        PRE_GRASP_OFFSET = 0.185
        GRASP_OFFSET = 0.145
        GRIPPER_Y_OFFSET = 0.0
        cube_x = 0.4
        cube_y = 0.0
        cube_z = 0.05
        
        # Waypoint 1: Pre-Grasp Top
        wp1 = Pose()
        wp1.position.x = cube_x
        wp1.position.y = cube_y + GRIPPER_Y_OFFSET
        wp1.position.z = cube_z + PRE_GRASP_OFFSET
        wp1.orientation.x = 0.0; wp1.orientation.y = 1.0; wp1.orientation.z = 0.0; wp1.orientation.w = 0.0 # Pitch 180
        waypoints.append(wp1)
        
        # Waypoint 2: Grasp Top
        wp2 = copy.deepcopy(wp1)
        wp2.position.z = cube_z + GRASP_OFFSET
        waypoints.append(wp2)

        self.publish_markers(waypoints)
        self.get_logger().info(f"Generated {len(waypoints)} waypoints.")

        # 3. Call Cartesian Path Service
        req = GetCartesianPath.Request()
        req.header.frame_id = self.base_frame
        req.header.stamp = self.get_clock().now().to_msg()
        req.group_name = self.group_name
        req.link_name = self.eef_link
        req.waypoints = waypoints
        req.max_step = 0.01
        req.jump_threshold = 0.0
        req.avoid_collisions = True
        
        future = self.cartesian_path_client.call_async(req)
        rclpy.spin_until_future_complete(self, future)
        response = future.result()
        
        if response.fraction < 0.9:
            self.get_logger().warn(f"Path planning failed. Fraction: {response.fraction}")
            return
            
        self.get_logger().info(f"Path planned! Fraction: {response.fraction}. Executing...")

        # 4. Execute Trajectory
        goal = ExecuteTrajectory.Goal()
        goal.trajectory = response.solution
        
        self.execute_client.wait_for_server()
        send_goal_future = self.execute_client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, send_goal_future)
        goal_handle = send_goal_future.result()
        
        if not goal_handle.accepted:
            self.get_logger().error("Goal rejected.")
            return

        res_future = goal_handle.get_result_async()
        rclpy.spin_until_future_complete(self, res_future)
        self.get_logger().info("Execution complete.")

def main(args=None):
    rclpy.init(args=args)
    planner = SimplePathPlanner()
    
    try:
        planner.main_logic()
    except KeyboardInterrupt:
        pass
    except Exception as e:
        planner.get_logger().error(f"Error occurred: {e}")
        
    planner.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()