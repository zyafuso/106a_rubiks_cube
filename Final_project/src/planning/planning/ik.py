from copy import deepcopy
import rclpy
from rclpy.node import Node
from moveit_msgs.srv import GetPositionIK, GetMotionPlan
from moveit_msgs.msg import PositionIKRequest, Constraints, JointConstraint
from geometry_msgs.msg import PoseStamped
from sensor_msgs.msg import JointState
from builtin_interfaces.msg import Duration

class IKPlanner(Node):
    def __init__(self):
        super().__init__('ik_planner')
        self.ik_client = self.create_client(GetPositionIK, '/compute_ik')
        self.plan_client = self.create_client(GetMotionPlan, '/plan_kinematic_path')

    def compute_ik(self, current_joint_state, target_pose):
        """
        Computes Inverse Kinematics for a full target Pose (position + orientation).

        :param current_joint_state: The current sensor_msgs/JointState of the robot.
        :param target_pose: The geometry_msgs/Pose object defining the desired end-effector position and orientation.
        :return: The resulting sensor_msgs/JointState solution, or None on failure.
        """
        self.get_logger().info(
            f"Computing IK for Pos: ({target_pose.position.x:.2f}, {target_pose.position.y:.2f}, {target_pose.position.z:.2f}) "
            f"and Ori: ({target_pose.orientation.x:.2f}, {target_pose.orientation.y:.2f}, {target_pose.orientation.z:.2f}, {target_pose.orientation.w:.2f})"
        )

        if not self.ik_client.wait_for_service(timeout_sec=1.0):
            self.get_logger().error('IK service not available')
            return None

        req = GetPositionIK.Request()
        req.ik_request.group_name = 'ur_manipulator'
        req.ik_request.robot_state.joint_state = current_joint_state
        req.ik_request.avoid_collisions = True
        req.ik_request.timeout = Duration(sec=1, nanosec=int(.5 * 1e9))
 
        pose_stamped = PoseStamped()
        pose_stamped.header.frame_id = 'base_link'
        pose_stamped.header.stamp = self.get_clock().now().to_msg() # Add timestamp

        pose_stamped.pose = target_pose 
        
        req.ik_request.pose_stamped = pose_stamped
        
        future = self.ik_client.call_async(req)
        rclpy.spin_until_future_complete(self, future)
        result = future.result()

        if not self.ik_client.wait_for_service(timeout_sec=1.0):
            self.get_logger().error('IK service not available')
            return None
        
        if result.error_code.val != 1: 
            self.get_logger().error(f"IK Failed with error code: {result.error_code.val}")
            return None
            
        return result.solution.joint_state

    def compute_ik_with_wrist_override(self, current_joint_state, target_pose, wrist_override=0.0):

        solution = self.compute_ik(current_joint_state, target_pose)

        if solution is None:
            self.get_logger().error("No IK solution found for wrist override base pose.")
            return None

        modified_solution = deepcopy(solution)

        target_joint_name = "wrist_3_joint"
        
        if target_joint_name in modified_solution.name:
            idx = modified_solution.name.index(target_joint_name)

            new_positions = list(modified_solution.position)
            
            new_positions[idx] = wrist_override
            
            modified_solution.position = new_positions
            self.get_logger().info(f"Neutral Solution Found. Overriding {target_joint_name} to {wrist_override:.2f}")
        else:
            self.get_logger().warn(f"Could not find {target_joint_name} to override!")

        return modified_solution
    
    
    def plan_to_joints(self, target_joint_state, start_state=None):
        """
        Plans a trajectory to a target joint state.
        
        Args:
            target_joint_state (JointState): The goal joint configuration.
            start_state (JointState, optional): If provided, planning starts from this 
                                                configuration instead of the current robot state.
        """
        if not self.plan_client.wait_for_service(timeout_sec=1.0):
            self.get_logger().error('Planning service not available')
            return None
            
        req = GetMotionPlan.Request()
        req.motion_plan_request.group_name = 'ur_manipulator'
        req.motion_plan_request.planner_id = "RRTConnectkConfigDefault"
        req.motion_plan_request.allowed_planning_time = 2.0
        
        if start_state is not None:

            req.motion_plan_request.start_state.joint_state = start_state
            req.motion_plan_request.start_state.is_diff = False
        
        constraints = Constraints()
        for i, name in enumerate(target_joint_state.name):
            jc = JointConstraint()
            jc.joint_name = name
            jc.position = target_joint_state.position[i]
            jc.tolerance_above = 0.01
            jc.tolerance_below = 0.01
            jc.weight = 1.0
            constraints.joint_constraints.append(jc)
            
        req.motion_plan_request.goal_constraints.append(constraints)
        
        future = self.plan_client.call_async(req)
        rclpy.spin_until_future_complete(self, future)
        res = future.result()
        
        if res.motion_plan_response.error_code.val != 1:
            self.get_logger().error("Motion Planning Failed")
            return None
            
        return res.motion_plan_response.trajectory
