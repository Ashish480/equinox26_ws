import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    # Get the path to your configuration file



    # Launch the joy_teleop node
    aeb_node = Node(
        package='aeb',
        executable='aeb.py',
        name='aebnode',
        
    )
    
    caninterface_node = Node(
        package='hardwareinterface',
        executable='dbw_interface_node',
        name='caninterface',
        
    )


    return LaunchDescription([
        caninterface_node,
        aeb_node
    ])

