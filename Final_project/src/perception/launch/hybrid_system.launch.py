from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    

    NUM_CAMERAS = 3

    launch_actions = []

    for i in range(1, NUM_CAMERAS + 1):
        cam_name = f'cam{i}'
        video_index = i - 1
        device_path = f'/dev/video{video_index}'

        launch_actions.append(
            Node(package='usb_cam', executable='usb_cam_node', 
                 name=f'{cam_name}_driver', namespace=cam_name,
                 parameters=[{'video_device': device_path, 'frame_id': f'{cam_name}_link'}])
        )

        launch_actions.append(
            Node(package='ros2_aruco', executable='aruco_node', 
                 name=f'aruco_5x5_{cam_name}',
                 namespace=cam_name,
                 parameters=[{'image_topic': f'/{cam_name}/image_raw', 
                              'camera_info_topic': f'/{cam_name}/camera_info',
                              'camera_frame': f'{cam_name}_link',
                              'marker_size': 0.15,
                              'marker_id': [10],
                              'aruco_dictionary_id': 'DICT_5X5_250'}])
        )

        launch_actions.append(
            Node(package='ros2_aruco', executable='aruco_node', 
                 name=f'aruco_4x4_{cam_name}',
                 namespace=cam_name,
                 parameters=[{'image_topic': f'/{cam_name}/image_raw', 
                              'camera_info_topic': f'/{cam_name}/camera_info',
                              'camera_frame': f'{cam_name}_link',
                              'marker_size': 0.05,           # 5cm
                              'marker_id': [0, 1, 2, 3],      
                              'aruco_dictionary_id': 'DICT_4X4_50'}]) # 4x4 Dict
        )

    launch_actions.append(
        Node(package='perception', executable='extrinsic_calibrator', name='calibrator')
    )

    launch_actions.append(
        Node(package='perception', executable='sensor_fusion_node', name='fusion_brain')
    )

    return LaunchDescription(launch_actions)
