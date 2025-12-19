from matplotlib.pylab import solve
from std_srvs.srv import Trigger
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient 
from control_msgs.action import FollowJointTrajectory 
from trajectory_msgs.msg import JointTrajectoryPoint 
from rclpy.executors import MultiThreadedExecutor
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
import numpy as np 
import copy
from geometry_msgs.msg import PointStamped, Pose, Quaternion
from moveit_msgs.msg import CollisionObject, DisplayTrajectory, RobotTrajectory
from shape_msgs.msg import SolidPrimitive
from sensor_msgs.msg import JointState
from control_msgs.action import GripperCommand
import time
import sys 
import json


from planning.ik import IKPlanner 

class UR7e_CubeGrasp(Node):
    def __init__(self):
        super().__init__('cube_grasp')
        
        self.CUBE_HEIGHT = 0.0508 
        self.PRE_GRASP_OFFSET = 0.22
        self.GRASP_OFFSET = 0.145     
        self.GRIPPER_Y_OFFSET = 0.0
        json_path = "cube_solution.json" 

        self.NEUTRAL_OFFSET = 0.2

        self.TOP_GRASP_RPY = (0.0, np.pi, 0.0) 
        self.SIDE_GRASP_RPY = (-np.pi / 2.0, 0.0, 0.0)

        self.cube_pose = None
        self.joint_state = None
        self.planning_done = False 
        self.job_queue = [] 

        self.ik_planner = IKPlanner()

        self.exec_ac = ActionClient(self, FollowJointTrajectory, '/scaled_joint_trajectory_controller/follow_joint_trajectory')
        self.gripper_cli = self.create_client(Trigger, 'toggle_gripper') 

        self.display_pub = self.create_publisher(DisplayTrajectory, '/move_group/display_planned_path', 10)
        self.collision_pub = self.create_publisher(CollisionObject, '/collision_object', 10)

        self.add_collision_objects() 

        self.sub_group = MutuallyExclusiveCallbackGroup()
        self.service_group = MutuallyExclusiveCallbackGroup()

        self.create_subscription(
            PointStamped, 
            '/fused_target_position', 
            self.cube_callback, 
            10,
            callback_group=self.sub_group
        )
        self.create_subscription(
            JointState, 
            '/joint_states', 
            self.joint_state_callback, 
            10,
            callback_group=self.sub_group
        )

        self.srv = self.create_service(
            Trigger, 
            'execute_grasp_sequence', 
            self.trigger_execute_callback,
            callback_group=self.service_group
        )
        self.get_logger().info("Cube Grasp Node Ready. Waiting for cube pose...")

    def get_quaternion_from_rpy(self, rpy):
        roll, pitch, yaw = rpy
        cr = np.cos(roll * 0.5); sr = np.sin(roll * 0.5)
        cp = np.cos(pitch * 0.5); sp = np.sin(pitch * 0.5)
        cy = np.cos(yaw * 0.5); sy = np.sin(yaw * 0.5)
        w = cr * cp * cy + sr * sp * sy
        x = sr * cp * cy - cr * sp * sy
        y = cr * sp * cy + sr * cp * sy
        z = cr * cp * sy - sr * sp * cy
        return [x, y, z, w]

    def _on_gripper_goal_sent(self, future):
        goal_handle = future.result()
        if not goal_handle.accepted:
            self.get_logger().error('Gripper goal rejected.')
            return
        
        res_future = goal_handle.get_result_async()
        res_future.add_done_callback(self._on_gripper_done)

    def _on_gripper_done(self, future):
        result = future.result().result
        self.get_logger().info(f'Gripper finished. Reached: {result.position}')
        self.execute_jobs() 
    
    def get_wrist_rotated_joint_state(self, base_joint_state, angle=np.pi/2.0):
        """
        Takes a JointState and returns a new JointState with the last joint (wrist_3)
        rotated by the specified angle.
        """        
        rotated_state = copy.deepcopy(base_joint_state)
        
        new_positions = list(rotated_state.position)
        
        new_positions[5] += angle
        rotated_state.position = new_positions
        return rotated_state
    
    def joint_state_callback(self, msg: JointState):
        self.joint_state = msg

    def cube_callback(self, cube_pose: PointStamped):
        if self.planning_done: return
        self.cube_pose = PointStamped()
        self.cube_pose.header = cube_pose.header
        self.cube_pose.point.x = cube_pose.point.x
        self.cube_pose.point.y = cube_pose.point.y
        self.cube_pose.point.z = cube_pose.point.z
        self.get_logger().info(f"Target Acquired: {cube_pose.point}")

        self.add_collision_objects(
            cube_x=self.cube_pose.point.x, 
            cube_y=self.cube_pose.point.y, 
            cube_z=self.cube_pose.point.z
        )
        print(self.cube_pose.point.x, self.cube_pose.point.y, self.cube_pose.point.z)
        if self.joint_state is not None and not self.planning_done:
            self.plan_full_sequence()
            self.visualize_planned_path()
            self.planning_done = True
            self.get_logger().info("Planning complete.")
            
            dummy_request = Trigger.Request()
            dummy_response = Trigger.Response()
            self.trigger_execute_callback(dummy_request, dummy_response) 
        
    def add_collision_objects(self, cube_x=None, cube_y=None, cube_z=None):
        table = CollisionObject()
        table.header.frame_id = "base_link"
        table.id = "table"
        table_primitive = SolidPrimitive()
        table_primitive.type = SolidPrimitive.BOX
        table_primitive.dimensions = [2.0, 2.0, 0.1]
        table_pose = Pose()
        table_pose.position.x = 0.5
        table_pose.position.y = 0.0
        table_pose.position.z = -0.261 ## base height .051
        table_pose.orientation.w = 1.0
        table.primitives.append(table_primitive)
        table.primitive_poses.append(table_pose)
        table.operation = CollisionObject.ADD
        self.collision_pub.publish(table)

        if cube_x is not None:
            cube = CollisionObject()
            cube.header.frame_id = "base_link"
            cube.id = "rubiks_cube"
            cube_prim = SolidPrimitive()
            cube_prim.type = SolidPrimitive.BOX
            cube_prim.dimensions = [self.CUBE_HEIGHT / 2, self.CUBE_HEIGHT / 2, self.CUBE_HEIGHT / 2] 
            cube_pose = Pose()
            cube_pose.position.x = cube_x
            cube_pose.position.y = cube_y
            cube_pose.position.z = cube_z
            cube_pose.orientation.w = 1.0
            cube.primitives.append(cube_prim)
            cube.primitive_poses.append(cube_pose)
            cube.operation = CollisionObject.ADD
            self.collision_pub.publish(cube)

   
    def plan_full_sequence(self):
        if self.planning_done: return
        OPEN_WIDTH = 0.00
        GRIP_WIDTH = 0.00
        GENTLE_FORCE = 30.0

        self.job_queue = [] 
        current_joints = self.joint_state
        base_x = self.cube_pose.point.x
        base_y = self.cube_pose.point.y
        base_z = self.cube_pose.point.z
        
        q_top = self.get_quaternion_from_rpy(self.TOP_GRASP_RPY)
        q_side = self.get_quaternion_from_rpy(self.SIDE_GRASP_RPY)

        # Neutral Pose    
        neutral_pose = Pose()
        neutral_pose.position.x = base_x 
        neutral_pose.position.y = base_y - self.NEUTRAL_OFFSET
        neutral_pose.position.z = base_z + self.NEUTRAL_OFFSET
        neutral_pose.orientation = Quaternion(x=q_top[0], y=q_top[1], z=q_top[2], w=q_top[3])
        
        neutral_sol = self.ik_planner.compute_ik_with_wrist_override(current_joints, neutral_pose, wrist_override=(-np.pi)) 
        if neutral_sol is None: self.get_logger().error("Failed to compute IK for neutral pose"); return

        # Pre-Grasp (TOP)
        pre_grasp_pose = Pose()
        pre_grasp_pose.position.x = base_x
        pre_grasp_pose.position.y = base_y + self.GRIPPER_Y_OFFSET
        pre_grasp_pose.position.z = base_z + self.PRE_GRASP_OFFSET
        pre_grasp_pose.orientation = Quaternion(x=q_top[0], y=q_top[1], z=q_top[2], w=q_top[3])
        
        pretop_sol = self.ik_planner.compute_ik(current_joints, pre_grasp_pose) 
        pretop_sol_reset = self.ik_planner.compute_ik_with_wrist_override(current_joints, pre_grasp_pose, wrist_override=(-np.pi)) 
        if pretop_sol is None: self.get_logger().error("Failed to compute IK for top pre-grasp."); return

        # 1 layer Grasp (TOP)
        grasp_pose = Pose()
        grasp_pose.position.x = base_x
        grasp_pose.position.y = base_y + self.GRIPPER_Y_OFFSET
        grasp_pose.position.z = base_z + self.GRASP_OFFSET - .004
        grasp_pose.orientation = Quaternion(x=q_top[0], y=q_top[1], z=q_top[2], w=q_top[3])

        top_sol = self.ik_planner.compute_ik(current_joints, grasp_pose) 
        if top_sol is None: self.get_logger().error("Failed to compute IK for top grasp."); return

        # 2 layer Grasp (TOP)
        grasp_2_pose = Pose()
        grasp_2_pose.position.x = base_x
        grasp_2_pose.position.y = base_y + self.GRIPPER_Y_OFFSET
        grasp_2_pose.position.z = base_z + self.GRASP_OFFSET - (self.CUBE_HEIGHT / 3.0) #grasp one more layer
        grasp_2_pose.orientation = Quaternion(x=q_top[0], y=q_top[1], z=q_top[2], w=q_top[3])
        
        top_sol_2 = self.ik_planner.compute_ik(current_joints, grasp_2_pose)
        if top_sol_2 is None: self.get_logger().error("Failed to compute IK for top grasp."); return

        # 3 layer Grasp (TOP)
        grasp_3_pose = Pose()
        grasp_3_pose.position.x = base_x
        grasp_3_pose.position.y = base_y + self.GRIPPER_Y_OFFSET
        grasp_3_pose.position.z = base_z + self.GRASP_OFFSET - (self.CUBE_HEIGHT * 2 / 3.0) #grasp one more layer
        grasp_3_pose.orientation = Quaternion(x=q_top[0], y=q_top[1], z=q_top[2], w=q_top[3])
        
        top_sol_3 = self.ik_planner.compute_ik(current_joints, grasp_3_pose)
        if top_sol_3 is None: self.get_logger().error("Failed to compute IK for top grasp."); return

        #Pregrasp Side 
        pre_grasp_side_pose = Pose()
        pre_grasp_side_pose.position.x = base_x
        pre_grasp_side_pose.position.y = base_y - self.PRE_GRASP_OFFSET -.04
        pre_grasp_side_pose.position.z = base_z - (self.CUBE_HEIGHT / 2.0) *2 -.01
        pre_grasp_side_pose.orientation = Quaternion(x=q_side[0], y=q_side[1], z=q_side[2], w=q_side[3])
        preside_sol = self.ik_planner.compute_ik(current_joints, pre_grasp_side_pose) 
        if preside_sol is None: self.get_logger().error("Failed to compute IK for side pre-release."); return

        # Release Position side
        grasp_side_pose = Pose()
        grasp_side_pose.position.x = base_x
        grasp_side_pose.position.y = base_y - self.GRASP_OFFSET - .059
        grasp_side_pose.position.z = base_z - (self.CUBE_HEIGHT / 2.0) *2 -.01
        grasp_side_pose.orientation = Quaternion(x=q_side[0], y=q_side[1], z=q_side[2], w=q_side[3])
        side_sol = self.ik_planner.compute_ik(current_joints, grasp_side_pose)
        if side_sol is None: self.get_logger().error("Failed to compute IK for final release."); return


        # Test Actions
        # self.job_queue.append(neutral_sol)
        # self.job_queue.append(preside_sol)
        # self.job_queue.append(neutral_sol)
        # self.job_queue.append(pretop_sol_reset)
        # self.job_queue.append(neutral_sol)
        # self.job_queue.append(pretop_sol)
        # self.job_queue.append(top_sol)
        # self.job_queue.append(top_sol_2)
        # self.job_queue.append(top_sol_3)
        # self.job_queue.append(pretop_sol)
        # self.job_queue.append(top_sol)
        # self.job_queue.append('toggle_gripper')
        # self.job_queue.append(top_sol_rot) #rotate
        # self.job_queue.append('toggle_gripper')
        # self.job_queue.append(pretop_sol_rot) #keep rotated
        # self.job_queue.append(neutral_sol)
        # self.job_queue.append(preside_sol)
        # self.job_queue.append(side_sol)
        # self.job_queue.append('toggle_gripper')
        # self.job_queue.append(side_sol_rot) #rotate
        # self.job_queue.append('toggle_gripper')
        # self.job_queue.append(preside_sol_rot)
        # self.job_queue.append(neutral_sol)

        """
        Top 90, -90, 180        Just need to go to top and rotate wrist
        Right 90, -90, 180      Rotate servo 90, approach side, rotate wrist rotate, servo -90
        Left 90, -90, 180       Rotate servo -90, approach side, rotate wrist, servo 90
        Front 90, -90, 180      Approach side, rotate wrist
        Back 90, -90, 180       Rotate servo 180, approach side, rotate wrist, servo -180
        Bottom 90, -90, 180     Hold two deep, rotate servo
        """

        #0 = top face, 1 = side face (prev) 2 = top face full rotation(already gripping)
        #'S' = side face
        class CubeTracker:
            def __init__(self, front_face):
                """
                Initializes the cube tracker with the given front face.
                front_face: Identifier of the face currently at the front (e.g., 'R', 'G', 'B', etc.)
                """
                self.front = front_face

            def turn_c(self):
                if self.front == 'F':
                    self.front = 'R'
                elif self.front == 'R':
                    self.front = 'B'
                elif self.front == 'B':
                    self.front = 'L'
                elif self.front == 'L':
                    self.front = 'F'

            def turn_cc(self):
                if self.front == 'F':
                    self.front = 'L'
                elif self.front == 'L':
                    self.front = 'B'
                elif self.front == 'B':
                    self.front = 'R'
                elif self.front == 'R':
                    self.front = 'F'

            def get_face_at(self):
                return self.front
        
        def solve(face, turns, prev, cube):
            direction = -1 if turns < 0 else 1
            # Apply the offset in the same direction as the turn
            rot = turns * (np.pi / 2.0) + direction * (np.pi / 10)
            s_rot = turns * (np.pi / 2.0) + direction * (np.pi / 20)
            top_turns = 0
            if (face == 'R' or face == 'L' or face == 'F' or face == 'B'):
                if cube.get_face_at() != face:
                    while cube.get_face_at() != face:
                        cube.turn_c()
                        top_turns += 1
                    if top_turns == 3:
                        top_turns = -1
                    t_rot = top_turns * (np.pi / 2.0)
                    if (prev == 0):
                        self.job_queue.append(top_sol_3)
                        self.job_queue.append('toggle_gripper')
                        self.job_queue.append(self.get_wrist_rotated_joint_state(top_sol_3, angle=t_rot))
                        self.job_queue.append('toggle_gripper')
                        self.job_queue.append(self.get_wrist_rotated_joint_state(pretop_sol, angle=t_rot))
                        self.job_queue.append(pretop_sol)
                        self.job_queue.append(pretop_sol_reset)
                        prev = 0
                    else:
                        self.job_queue.append(neutral_sol)
                        self.job_queue.append(pretop_sol)
                        self.job_queue.append(top_sol_3)
                        self.job_queue.append('toggle_gripper')
                        self.job_queue.append(self.get_wrist_rotated_joint_state(top_sol_3, angle=t_rot))
                        self.job_queue.append('toggle_gripper')
                        self.job_queue.append(self.get_wrist_rotated_joint_state(pretop_sol, angle=t_rot))
                        self.job_queue.append(pretop_sol)
                        self.job_queue.append(pretop_sol_reset)
                        prev = 0
                if (prev == 1):
                    self.job_queue.append(side_sol)
                    self.job_queue.append('toggle_gripper')
                    self.job_queue.append(self.get_wrist_rotated_joint_state(side_sol, angle=s_rot))
                    self.job_queue.append('toggle_gripper')
                    self.job_queue.append(self.get_wrist_rotated_joint_state(preside_sol, angle=s_rot))
                    self.job_queue.append(preside_sol)
                else:
                    self.job_queue.append(neutral_sol)
                    self.job_queue.append(preside_sol)
                    self.job_queue.append(side_sol)
                    self.job_queue.append('toggle_gripper')
                    self.job_queue.append(self.get_wrist_rotated_joint_state(side_sol, angle=s_rot))
                    self.job_queue.append('toggle_gripper')
                    self.job_queue.append(self.get_wrist_rotated_joint_state(preside_sol, angle=s_rot))
                    self.job_queue.append(preside_sol)
                return 1

            elif (face == 'D'):
                if (prev == 0):
                    self.job_queue.append(top_sol_2)
                    self.job_queue.append('toggle_gripper')
                    self.job_queue.append(self.get_wrist_rotated_joint_state(top_sol_2, angle=rot))
                    self.get_logger().info("Rotating wrist by "+ str(rot))
                    if direction == 1:
                        if turns == 2:
                            cube.turn_c()
                        cube.turn_c()
                    else:
                        cube.turn_cc()
                    self.job_queue.append('toggle_gripper')
                    self.job_queue.append(self.get_wrist_rotated_joint_state(pretop_sol, angle=rot))
                    self.job_queue.append(pretop_sol)
                else:
                    self.job_queue.append(neutral_sol)
                    self.job_queue.append(pretop_sol)
                    self.job_queue.append(top_sol_2)
                    self.job_queue.append('toggle_gripper')
                    self.job_queue.append(self.get_wrist_rotated_joint_state(top_sol_2, angle=rot))
                    self.get_logger().info("Rotating wrist by "+ str(rot))
                    if direction == 1:
                        if turns == 2:
                            cube.turn_c()
                        cube.turn_c()
                    else:
                        cube.turn_cc()
                    self.job_queue.append('toggle_gripper')
                    self.job_queue.append(self.get_wrist_rotated_joint_state(pretop_sol, angle=rot))
                    self.job_queue.append(pretop_sol)
                    self.job_queue.append(pretop_sol_reset)
                return 0

            elif (face == 'U'):
                if (prev == 0):
                    self.job_queue.append(top_sol)
                    self.job_queue.append('toggle_gripper')
                    self.job_queue.append(self.get_wrist_rotated_joint_state(top_sol, angle=rot))
                    self.job_queue.append('toggle_gripper')
                    self.job_queue.append(self.get_wrist_rotated_joint_state(pretop_sol, angle=rot))
                    self.job_queue.append(pretop_sol)
                    self.job_queue.append(pretop_sol_reset)
                else:        
                    self.job_queue.append(neutral_sol)
                    self.job_queue.append(pretop_sol)
                    self.job_queue.append(top_sol)
                    self.job_queue.append('toggle_gripper')
                    self.job_queue.append(self.get_wrist_rotated_joint_state(top_sol, angle=rot))
                    self.job_queue.append('toggle_gripper')
                    self.job_queue.append(self.get_wrist_rotated_joint_state(pretop_sol, angle=rot))
                    self.job_queue.append(pretop_sol)
                    self.job_queue.append(pretop_sol_reset)
                return 0
            
        # cube = CubeTracker(front_face='L') #Assume starting with front face 'F'
        # p = solve('L', -1, 3, cube)
        # p = solve('F', -1, p, cube)
        # p = solve('B', 2, p, cube)
        # p = solve('U', 1, p, cube)
        # p = solve('R', 1, p, cube)
        # p = solve('D', 2, p, cube)
        # p = solve('L', 1, p, cube)
        # p = solve('U', 2, p, cube)
        # p = solve('D', -1, p, cube)
        # p = solve('B', 1, p, cube)
        # p = solve('U', 1, p, cube)
        # p = solve('L', 2, p, cube)
        # p = solve('D', 2, p, cube)
        # p = solve('R', 2, p, cube)
        # p = solve('D', -1, p, cube)
        # p = solve('B', 2, p, cube)
        # p = solve('D', -1, p, cube)
        # p = solve('F', 2, p, cube)
        # p = solve('B', 2, p, cube)
        # p = solve('L', 2, p, cube)
        
        try:
            with open(json_path, 'r') as f:
                solution_data = json.load(f)
        except Exception as e:
            self.get_logger().error(f"JSON Load Failed: {e}")
            return
        
        cube = CubeTracker(front_face='L')
        current_p = 3

        for move in solution_data:
            face = move[0]      
            degrees = move[1]  
            turns = int(degrees / 90)
            
            current_p = solve(face, turns, current_p, cube) 
        
        self.get_logger().info(f"Queued {len(solution_data)} moves from JSON.")

    def visualize_planned_path(self):
        if not self.job_queue:
            return

        display_msg = DisplayTrajectory()
        display_msg.trajectory_start.joint_state = self.joint_state
        display_msg.model_id = "ur_manipulator"
        
        simulated_curr_state = self.joint_state
        
        self.get_logger().info("--- Generating Visualization for Sequence ---")

        for i, job in enumerate(self.job_queue):
            if isinstance(job, str): 
                continue

            target_joints = job
            traj_response = self.ik_planner.plan_to_joints(target_joints, start_state=simulated_curr_state)
            
            if traj_response and traj_response.joint_trajectory.points:
                display_msg.trajectory.append(traj_response)
                last_point = traj_response.joint_trajectory.points[-1]
                simulated_curr_state.position = last_point.positions
                simulated_curr_state.velocity = last_point.velocities if last_point.velocities else []
                simulated_curr_state.effort = last_point.effort if last_point.effort else []
            else:
                self.get_logger().error(f"Failed to plan visualization for step {i}")
                return

        if display_msg.trajectory:
            self.display_pub.publish(display_msg)
            self.get_logger().info(f"Published sequence with {len(display_msg.trajectory)} chained trajectories.")

    def trigger_execute_callback(self, request, response):
        if not self.planning_done:
            response.success = False
            response.message = "Planning not complete. Cannot execute."
            self.get_logger().warn(response.message)
            return response
        
        self.get_logger().warn("Execution sequence triggered!")

        print("\n" + "="*40)
        print(" PLAN READY. EXECUTING IN 3 SECONDS...")
        print("="*40)
        
        for i in range(3, 0, -1):
            self.get_logger().info(f"Starting in {i}...")
            time.sleep(1.0) 

        self.get_logger().info("Time's up! Starting execution sequence...")
        self.execute_jobs()
        
        response.success = True
        response.message = "Execution started after delay."
        return response

    def execute_jobs(self):
        """
        Recursively executes jobs from the queue.
        """
        if not self.job_queue:
            self.get_logger().info("All jobs completed successfully.")
            return

        self.get_logger().info(f"Executing job queue, {len(self.job_queue)} jobs remaining.")
        next_job = self.job_queue.pop(0)

        if isinstance(next_job, JointState):
            traj = self.ik_planner.plan_to_joints(next_job)
            if traj is None:
                self.get_logger().error("Failed to plan to position during execution. Aborting.")
                return

            self.get_logger().info("Moving to target position...")
            self._execute_joint_trajectory(traj.joint_trajectory)
            
        elif next_job == 'toggle_gripper':
            self.get_logger().info("Action: Toggling gripper state")
            self._toggle_gripper()
            
        elif next_job == 'rotate_wrist':
            self.get_logger().info("Action: Rotating wrist (Simulated)")
            time.sleep(1.0) 
            self.execute_jobs() 
            
        else:
            self.get_logger().error(f"Unknown job type: {next_job}")
            self.execute_jobs() 

    def _toggle_gripper(self):
        """
        Async gripper toggle without blocking spin.
        """
        if not self.gripper_cli.wait_for_service(timeout_sec=1.0):
            self.get_logger().error('Gripper service not available')
            return

        req = Trigger.Request()
        future = self.gripper_cli.call_async(req)
        future.add_done_callback(self._on_gripper_done)

    def _on_gripper_done(self, future):
        """
        Callback when gripper service finishes.
        """
        try:
            response = future.result()
            if response.success:
                self.get_logger().info(f'Gripper toggled successfully: {response.message}')
            else:
                self.get_logger().warn(f'Gripper toggle reported failure: {response.message}')
        except Exception as e:
            self.get_logger().error(f'Gripper service call failed: {e}')

        self.execute_jobs()

    def _execute_joint_trajectory(self, joint_traj):
        """Sends trajectory to the controller action server."""
        self.get_logger().info('Waiting for controller action server...')
        if not self.exec_ac.wait_for_server(timeout_sec=2.0):
            self.get_logger().error("Controller action server not found! Check your ROS controllers.")
            return

        goal = FollowJointTrajectory.Goal()
        goal.trajectory = joint_traj

        self.get_logger().info('Sending trajectory to controller...')
        send_future = self.exec_ac.send_goal_async(goal)
        send_future.add_done_callback(self._on_goal_sent)

    def _on_goal_sent(self, future):
        goal_handle = future.result()
        if not goal_handle.accepted:
            self.get_logger().error('Trajectory goal rejected by controller.')
            return

        self.get_logger().info('Trajectory accepted. Executing...')
        result_future = goal_handle.get_result_async()
        result_future.add_done_callback(self._on_exec_done)

    def _on_exec_done(self, future):
        try:
            result = future.result().result
            self.get_logger().info('Movement complete.')
            self.execute_jobs()  
        except Exception as e:
            self.get_logger().error(f'Execution failed: {e}')


def main(args=None):    

    rclpy.init(args=args)
    executor = MultiThreadedExecutor()
    node = UR7e_CubeGrasp()
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
