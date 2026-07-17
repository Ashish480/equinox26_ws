import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    # Get the path to your configuration file
    config_filepath = os.path.join(
        get_package_share_directory('teleop'),
        'config',
        'joy.yaml'
    )


    # Launch the joy_teleop node
    joy_teleop_node = Node(
        package='teleop',
        executable='throttle.py',
        name='',
        
    )
    
    caninterface_node = Node(
        package='caninterface',
        executable='caninterface',
        name='caninterface',
        
    )


    return LaunchDescription([
        joy_node,
        #caninterface_node,
        joy_teleop_node
    ])
