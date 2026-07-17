#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
import threading
from pynput import keyboard

# --- REQUIRED IMPORTS ---
# 1. To PUBLISH the combined control commands
from vehiclecontrol.msg import Control
# 2. To SUBSCRIBE to the physical switch state
from switchstatus.msg import Switch

class TeleopKeyboardNode(Node):
    """
    A unified ROS2 node for keyboard-based vehicle teleoperation
    with cyclic throttle and brake logic.

    This node includes a critical safety feature: commands are ONLY published when
    BOTH the longitudinal and lateral physical switches are engaged.

    Controls:
    - Up Arrow:    Cycles throttle (0% -> 50% -> 100% -> 0%).
    - Down Arrow:  Resets throttle to 0%.
    - Spacebar:    Cycles brake (0% -> 50% -> 100% -> 0%).
    - Left Arrow:  Steers to -30 degrees (hold).
    - Right Arrow: Steers to +30 degrees (hold).
    """
    def __init__(self):
        super().__init__('teleop_keyboard_node')

        # --- Constants for Control Values ---
        self.STEERING_ANGLE = 30.0

        # --- State Variables ---
        # Gates controlled by the physical switches
        self.long_control_enabled = False
        self.lat_control_enabled = False

        # State management for cyclic controls
        self.throttle_steps = [0.0, 0.5, 1.0]
        self.throttle_level = 0  # Index for throttle_steps
        self.brake_steps = [0.0, 0.5, 1.0]
        self.brake_level = 0     # Index for brake_steps

        # Current command values to be published
        self.target_throttle = 0.0
        self.target_brake = 0.0
        self.target_steering = 0.0

        # --- ROS2 Communications ---
        self.switch_state_sub = self.create_subscription(
            Switch,
            '/switch_status',
            self.switch_state_callback,
            10)

        self.control_cmd_pub = self.create_publisher(
            Control,
            '/vehicle_control',
            10)
        
        # Timer to publish commands at a consistent 10 Hz rate
        self.publish_timer = self.create_timer(0.1, self.publish_control_command)

        self.get_logger().info('--- Keyboard Teleop Node (Cyclic Controls) ---')
        self.get_logger().info('Up Arrow: Cycle Throttle | Spacebar: Cycle Brake')
        self.get_logger().info('Waiting for BOTH physical switches to be engaged...')

        # --- Keyboard Listener ---
        self.key_listener = keyboard.Listener(on_press=self.on_press, on_release=self.on_release)
        self.key_listener.start()

    def switch_state_callback(self, msg: Switch):
        """Updates the internal safety 'gates' based on the physical switch message."""
        long_status = (msg.longswitch == 1)
        if long_status != self.long_control_enabled:
            self.get_logger().info(f'>>> Longitudinal Switch: {"ENGAGED" if long_status else "DISENGAGED"}')
            self.long_control_enabled = long_status

        lat_status = (msg.latswitch == 1)
        if lat_status != self.lat_control_enabled:
            self.get_logger().info(f'>>> Lateral Switch: {"ENGAGED" if lat_status else "DISENGAGED"}')
            self.lat_control_enabled = lat_status

    def on_press(self, key):
        """Callback for when a key is pressed."""
        if key == keyboard.Key.up:
            # Cycle to the next throttle level
            self.throttle_level = (self.throttle_level + 1) % len(self.throttle_steps)
            self.target_throttle = self.throttle_steps[self.throttle_level]
            # Safety: Applying throttle cancels any active brake
            self.target_brake = 0.0
            self.brake_level = 0
            self.get_logger().info(f'Throttle set to {self.target_throttle * 100:.0f}%')
        
        elif key == keyboard.Key.down:
            # Reset throttle to 0
            self.throttle_level = 0
            self.target_throttle = self.throttle_steps[self.throttle_level]
            self.get_logger().info('Throttle set to 0%')

        elif key == keyboard.Key.space:
            # Cycle to the next brake level
            self.brake_level = (self.brake_level + 1) % len(self.brake_steps)
            self.target_brake = self.brake_steps[self.brake_level]
            # Safety: Applying brake cancels any active throttle
            self.target_throttle = 0.0
            self.throttle_level = 0
            self.get_logger().info(f'Brake set to {self.target_brake * 100:.0f}%')

        elif key == keyboard.Key.left:
            self.target_steering = -self.STEERING_ANGLE
        
        elif key == keyboard.Key.right:
            self.target_steering = self.STEERING_ANGLE

    def on_release(self, key):
        """Callback for when a key is released to reset the state."""
        # Throttle and Brake are not reset on release due to their cyclic nature.
        # Only steering is reset when the key is released.
        if key == keyboard.Key.left or key == keyboard.Key.right:
            self.target_steering = 0.0
        
        if key == keyboard.Key.esc:
            self.get_logger().info("Escape key pressed, shutting down.")
            rclpy.shutdown()
            return False

    def publish_control_command(self):
        """Checks the safety gates and publishes the current command state."""
        # --- DUAL SAFETY GATE CHECK ---
        if not self.long_control_enabled or not self.lat_control_enabled:
            # Warn the user only if they are trying to send a non-zero command
            if self.target_throttle != 0.0 or self.target_brake != 0.0 or self.target_steering != 0.0:
                self.get_logger().warn("Cannot send command: One or both physical switches are disengaged.", throttle_duration_sec=1.0)
            return

        # If gates are open, create and publish the command.
        cmd_msg = Control()
        cmd_msg.throttle = self.target_throttle
        cmd_msg.brake = self.target_brake
        cmd_msg.steering = self.target_steering
        
        self.control_cmd_pub.publish(cmd_msg)
        self.get_logger().info(f'--> Publishing: T={cmd_msg.throttle:.2f}, B={cmd_msg.brake:.2f}, S={cmd_msg.steering:.2f}', throttle_duration_sec=1.0)
    
    def destroy_node(self):
        """Cleanup resources."""
        self.key_listener.stop()
        super().destroy_node()

def main(args=None):
    rclpy.init(args=args)
    teleop_node = TeleopKeyboardNode()
    
    try:
        rclpy.spin(teleop_node)
    except KeyboardInterrupt:
        pass
    finally:
        teleop_node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

if __name__ == '__main__':
    main()