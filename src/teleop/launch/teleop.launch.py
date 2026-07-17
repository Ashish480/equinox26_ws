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

    # Launch the joy_node
    joy_node = Node(
        package='joy',
        executable='joy_node',
        name='joy_node',
        parameters=[{'dev': '/dev/input/js0'}] # Change if your joystick is on a different device
    )

    # Launch the joy_teleop node
    joy_teleop_node = Node(
        package='joy_teleop',
        executable='joy_teleop',
        name='joy_teleop',
        parameters=[config_filepath] # Pass the config file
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
