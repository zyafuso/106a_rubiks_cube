import os
from launch import LaunchDescription
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():
    # 1. Get the path to YOUR local package
    ur_cartesian_planner_pkg = get_package_share_directory("ur_cartesian_planner_py")
    
    # 2. Get paths for the UR description packages
    ur_description_pkg = get_package_share_directory("ur_description")
    ur_moveit_config_pkg = get_package_share_directory("ur_moveit_config")

    # 3. Define the path to the missing config file inside YOUR package
    pilz_limits_path = os.path.join(ur_cartesian_planner_pkg, "config", "pilz_cartesian_limits.yaml")

    # 4. Configure MoveIt
    moveit_config = MoveItConfigsBuilder("ur", package_name="ur_moveit_config") \
        .robot_description(
            file_path=os.path.join(ur_description_pkg, "urdf", "ur.urdf.xacro"),
            mappings={"name": "ur", "ur_type": "ur7e"}
        ) \
        .robot_description_semantic(
            file_path=os.path.join(ur_moveit_config_pkg, "srdf", "ur.srdf.xacro"),
            mappings={"name": "ur", "ur_type": "ur7e"}
        ) \
        .pilz_cartesian_limits(file_path=pilz_limits_path) \
        .to_moveit_configs()

    return LaunchDescription([
        Node(
            package="ur_cartesian_planner_py",
            executable="simple_path_planner",
            output="screen",
            parameters=[
                moveit_config.to_dict(),
            ],
        )
    ])