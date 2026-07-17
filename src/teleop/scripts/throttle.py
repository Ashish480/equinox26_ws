#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
import threading

# --- REQUIRED IMPORTS ---
# 1. To PUBLISH commands (throttle/brake/steering)
from vehiclecontrol.msg import Control
# 2. To SUBSCRIBE to the physical switch state
from switchstatus.msg import Switch

class ManualThrottleNode(Node):
    """
    Controls the vehicle's throttle based on user input.
    It ONLY sends commands when the physical longitudinal switch is enabled.
    """
    def __init__(self):
        super().__init__('manual_throttle_node')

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
        
        self.get_logger().info('--- Manual Throttle Node ---')
        self.get_logger().info('Waiting for physical switch signal on /vehicle/switch_state...')

    def switch_state_callback(self, msg: Switch):
        """Updates the internal 'gate' based on the physical switch message."""
        if msg.longswitch == 1 and not self.long_control_enabled:
            self.get_logger().info('>>> Physical Switch ENGAGED. Throttle control is ENABLED.')
        elif msg.longswitch == 0 and self.long_control_enabled:
            self.get_logger().warn('>>> Physical Switch DISENGAGED. Throttle control is DISABLED.')
        
        self.long_control_enabled = (msg.longswitch == 1)

    def send_command(self, throttle_val: float):
        """Creates and sends a VehicleControl message with the throttle value."""
        cmd_msg = Control()
        cmd_msg.throttle = throttle_val
        cmd_msg.brake = 0.0      # Set brake to 0 when applying throttle
        cmd_msg.steering = 0.0   # Set steering to 0
        
        self.control_cmd_pub.publish(cmd_msg)
        self.get_logger().info(f'--> Command Sent: Throttle={cmd_msg.throttle:.2f}')

def main(args=None):
    rclpy.init(args=args)
    throttle_node = ManualThrottleNode()
    
    # Run the ROS spinner in a separate thread to handle switch state callbacks
    spin_thread = threading.Thread(target=rclpy.spin, args=(throttle_node,))
    spin_thread.start()

    # Maps user input "50" to the required value 0.5
    value_map = {'0': 0.0, '50': 0.5, '100': 1.0}

    try:
        while rclpy.ok():
            user_input = input('Throttle (0, 50, 100, or q)> ').lower()

            if user_input in ['q', 'quit', 'exit']:
                break
            if user_input not in value_map:
                print("Invalid input. Please use 0, 50, or 100.")
                continue

            # --- SAFETY GATE CHECK ---
            if not throttle_node.long_control_enabled:
                throttle_node.get_logger().warn("Cannot send command: Physical switch is not engaged.")
                continue
            
            # If the gate is open, convert value and send command
            throttle_value = value_map[user_input]
            throttle_node.send_command(throttle_val=throttle_value)

    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok(): rclpy.shutdown()
        spin_thread.join()

if __name__ == '__main__':
    main()
