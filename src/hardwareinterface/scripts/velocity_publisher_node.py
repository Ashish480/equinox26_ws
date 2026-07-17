#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
# --- IMPORT YOUR NEW CUSTOM MESSAGE ---
from feedback.msg import Velocity 

import can
import struct

# --- Configuration ---
CAN_INTERFACE = 'can0' # Change if your KVASER is on can1, can2, etc.
CAN_BITRATE = 500000
WSS_STATUS_CAN_ID = 0x300 # The ID the Arduino is broadcasting the wheel speed on

class VelocityPublisherNode(Node):
    """
    A ROS 2 node to interface with the Wheel Speed Sensor on the CAN bus.
    - Listens for status messages from the WSS Arduino.
    - Decodes the wheel RPM.
    - Publishes the data as a custom Velocity message.
    """
    def __init__(self):
        super().__init__('velocity_publisher_node')
        self.get_logger().info("--- Wheel Speed Sensor CAN Node: Listener Initialized ---")

        # --- Create Publisher ---
        # This publisher will send the WSS feedback to the rest of the ROS system
        self.velocity_publisher = self.create_publisher(Velocity, 'vehicle/velocity', 10)

        # --- Initialize CAN Bus ---
        try:
            self.bus = can.interface.Bus(channel=CAN_INTERFACE, interface='socketcan', bitrate=CAN_BITRATE)
            self.get_logger().info(f"Successfully connected to CAN bus on '{CAN_INTERFACE}'.")
        except can.CanError as e:
            self.get_logger().error(f"Error connecting to CAN bus: {e}")
            rclpy.shutdown()
            return
            
        # --- Main Loop Timer ---
        self.timer_period = 0.01  # seconds (for a 100 Hz loop to catch all messages)
        self.timer = self.create_timer(self.timer_period, self.run_loop)

    def run_loop(self):
        """Periodically called by the timer to read and process CAN messages."""
        msg = self.bus.recv(timeout=0)
        
        if msg is not None:
            if msg.arbitration_id == WSS_STATUS_CAN_ID:
                if msg.dlc >= 4:
                    # Unpack the first 4 bytes of the data payload into a float for RPM
                    wheel_rpm = struct.unpack('<f', msg.data[:4])[0]
                    
                    # Create an instance of our custom Velocity message
                    velocity_msg = Velocity()
                    
                    # Populate the fields. For now, we only have one sensor.
                    velocity_msg.wheelrpm_fl = 0.0 # Front Left
                    velocity_msg.wheelrpm_fr = 0.0 # Front Right
                    velocity_msg.wheelrpm_rl = wheel_rpm # Rear Left - THIS IS OUR DATA
                    velocity_msg.wheelrpm_rr = 0.0 # Rear Right
                    
                    # We can also calculate the vehicle velocity here
                    # Constants for calculation
                    TYRE_DIAMETER_M = 23 * 0.0254 
                    CIRCUMFERENCE_M = TYRE_DIAMETER_M * 3.14159
                    
                    # Convert RPM to m/s
                    rps = wheel_rpm / 60.0
                    velocity_ms = rps * CIRCUMFERENCE_M
                    
                    velocity_msg.vehicle_velocity = velocity_ms
                    
                    # Publish the complete message
                    self.velocity_publisher.publish(velocity_msg)
                    # Optional: Log for debugging
                    # self.get_logger().info(f'Published RL Wheel RPM: {wheel_rpm:.2f}')

def main(args=None):
    rclpy.init(args=args)
    velocity_publisher_node = VelocityPublisherNode()
    try:
        rclpy.spin(velocity_publisher_node)
    except KeyboardInterrupt:
        pass
    finally:
        velocity_publisher_node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
