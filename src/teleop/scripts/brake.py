#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
import threading

# --- REQUIRED IMPORTS ---
# 1. To PUBLISH commands (throttle/brake/steering)
from vehiclecontrol.msg import Control
# 2. To SUBSCRIBE to the physical switch state
from switchstatus.msg import Switch

class ManualBrakeNode(Node):
    """
    Controls the vehicle's brake based on user input.
    It ONLY sends commands when the physical longitudinal switch is enabled.
    """
    def __init__(self):
        super().__init__('manual_brake_node')

        # This variable acts as a "gate", controlled by the physical switch.
        self.long_control_enabled = False

        # SUBSCRIBER: Listens for the physical switch state.
        self.switch_state_sub = self.create_subscription(
            Switch,
            '/switch_status',
            self.switch_state_callback,
            10)

        # PUBLISHER: Sends the final VehicleControl command.
        self.control_cmd_pub = self.create_publisher(
            Control,
            '/vehicle_control',
            10)
        
        self.get_logger().info('--- Manual Brake Node ---')
        self.get_logger().info('Waiting for physical switch signal on /vehicle/switch_state...')

    def switch_state_callback(self, msg: Switch):
        """Updates the internal 'gate' based on the physical switch message."""
        if msg.longswitch == 1 and not self.long_control_enabled:
            self.get_logger().info('>>> Physical Switch ENGAGED. Brake control is ENABLED.')
        elif msg.longswitch == 0 and self.long_control_enabled:
            self.get_logger().warn('>>> Physical Switch DISENGAGED. Brake control is DISABLED.')
        
        self.long_control_enabled = (msg.longswitch == 1)

    def send_command(self, brake_val: float):
        """Creates and sends a VehicleControl message with the brake value."""
        cmd_msg = Control()
        cmd_msg.throttle = 0.0   # Set throttle to 0 when applying brake
        cmd_msg.brake = brake_val
        cmd_msg.steering = 0.0   # Set steering to 0
        
        self.control_cmd_pub.publish(cmd_msg)
        self.get_logger().info(f'--> Command Sent: Brake={cmd_msg.brake:.2f}')

def main(args=None):
    rclpy.init(args=args)
    brake_node = ManualBrakeNode()
    
    # Run the ROS spinner in a separate thread to handle switch state callbacks
    spin_thread = threading.Thread(target=rclpy.spin, args=(brake_node,))
    spin_thread.start()

    # Maps user input "50" to the required value 0.5
    value_map = {'0': 0.0, '50': 0.5, '100': 1.0}

    try:
        while rclpy.ok():
            user_input = input('Brake (0, 50, 100, or q)> ').lower()

            if user_input in ['q', 'quit', 'exit']:
                break
            if user_input not in value_map:
                print("Invalid input. Please use 0, 50, or 100.")
                continue

            # --- SAFETY GATE CHECK ---
            if not brake_node.long_control_enabled:
                brake_node.get_logger().warn("Cannot send command: Physical switch is not engaged.")
                continue
            
            # If the gate is open, convert value and send command
            brake_value = value_map[user_input]
            brake_node.send_command(brake_val=brake_value)

    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok(): rclpy.shutdown()
        spin_thread.join()

if __name__ == '__main__':
    main()
