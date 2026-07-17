import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():

    camera_package_name = 'perception' 
    share_dir = get_package_share_directory(camera_package_name)
    config_file_path = os.path.join(share_dir, 'config', 'camera_info.yaml')
    
    gst_pipeline = (
        "nvarguscamerasrc sensor-id=0 ! "
        "video/x-raw(memory:NVMM), width=1280, height=720, framerate=24/1 ! "
        "nvvidconv ! "
        "video/x-raw, format=BGRx ! "
        "videoconvert ! "
        "video/x-raw, format=BGR" 
    )

    # 1. GSCam Node (publishes the raw image)
    gscam_node = Node(
        package='gscam',
        executable='gscam_node',
        name='gscam_publisher',
        output='screen',
        parameters=[
            {
                'gscam_config': gst_pipeline,
                'camera_name': 'arducam_imx477',
                'camera_info_url': config_file_path, 
                'preroll': False,
                'use_gst_timestamps': True,
                'sync_sink': False,
            }
        ],
        remappings=[
            ('/camera/image_raw', '/raw_image'),
            ('/camera_info', '/camera/camera_info')
        ]
    )

    # 2. Republisher Node (subscribes to raw, publishes compressed)
    republish_node = Node(
        package='image_transport',
        executable='republish',
        name='image_republisher',
        arguments=['raw', 'compressed'], # Input transport, Output transport
        remappings=[
            # Remap the input topic of the republisher
            ('in', '/raw_image'),
            # Remap the output topic of the republisher
            ('out/compressed', '/image_compressed')
        ]
    )

    # Configure the GSCam node
    return LaunchDescription([
        gscam_node,
        republish_node  # Add the new node to the launch description
    ])
