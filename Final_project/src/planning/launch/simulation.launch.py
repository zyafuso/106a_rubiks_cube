from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        Node(
            package='planning',
            executable='main',
            name='main_planner',
            output='screen',
            remappings=[
                ('/cube_pose', '/fused_target_position')
            ]
        )
    ])
