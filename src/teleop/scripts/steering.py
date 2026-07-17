#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
import threading

# --- REQUIRED IMPORTS ---
# 1. To PUBLISH steering commands
from vehiclecontrol.msg import Control
# 2. To SUBSCRIBE to the physical switch state
from switchstatus.msg import Switch

class ManualSteeringNode(Node):
    """
    Controls the vehicle's steering based on direct numerical user input.
    It ONLY sends commands when the physical LATERAL switch is enabled.
    """
    def __init__(self):
        super().__init__('manual_steering_node')

        # This is the "gate" for steering, controlled by the physical LATERAL switch.
        self.lat_control_enabled = False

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
        
        self.get_logger().info('--- Manual Steering Node ---')
        self.get_logger().info('Waiting for physical LATERAL switch signal on /vehicle/switch_state...')

    def switch_state_callback(self, msg: Switch):
        """Updates the internal 'gate' based on the LATERAL switch message."""
        # Note: We specifically check msg.latswitch for this node.
        if msg.latswitch == 1 and not self.lat_control_enabled:
            self.get_logger().info('>>> Physical LATERAL Switch ENGAGED. Steering control is ENABLED.')
        elif msg.latswitch == 0 and self.lat_control_enabled:
            self.get_logger().warn('>>> Physical LATERAL Switch DISENGAGED. Steering control is DISABLED.')
        
        self.lat_control_enabled = (msg.latswitch == 1)

    def send_command(self, steering_angle: float):
        """Creates and sends a VehicleControl message with the steering value."""
        cmd_msg = Control()
        cmd_msg.steering = steering_angle
        
        # Zero out throttle and brake to prevent unintended acceleration/braking.
        cmd_msg.throttle = 0.0
        cmd_msg.brake = 0.0
        
        self.control_cmd_pub.publish(cmd_msg)
        self.get_logger().info(f'--> Command Sent: Steering={cmd_msg.steering:.2f}')

def main(args=None):
    rclpy.init(args=args)
    steering_node = ManualSteeringNode()
    
    # Run the ROS spinner in a separate thread to handle switch state callbacks
    spin_thread = threading.Thread(target=rclpy.spin, args=(steering_node,))
    spin_thread.start()

    try:
        while rclpy.ok():
            user_input = input('Steering Angle (e.g., 30, -15.5, or q)> ').lower()

            if user_input in ['q', 'quit', 'exit']:
                break

            # --- Input Validation ---
            try:
                # Convert the user's input string directly into a floating-point number.
                steering_value = float(user_input)
            except ValueError:
                print("Invalid input. Please enter a valid number (e.g., 30 or -15.5).")
                continue

            # --- SAFETY GATE CHECK ---
            if not steering_node.lat_control_enabled:
                steering_node.get_logger().warn("Cannot send command: Physical LATERAL switch is not engaged.")
                continue
            
            # If the gate is open, send the command with the exact value.
            steering_node.send_command(steering_angle=steering_value)

    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok(): rclpy.shutdown()
        spin_thread.join()

if __name__ == '__main__':
    main()
