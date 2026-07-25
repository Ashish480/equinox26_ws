#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
import time
from enum import Enum

# --- ROS2 Message Imports ---
from vehiclecontrol.msg import Control      # For PUBLISHING vehicle commands
from radar_msgs.msg import RadarTrack       # For SUBSCRIBING to radar data
from feedback.msg import Velocity           # For SUBSCRIBING to vehicle speed
from switchstatus.msg import Switch         # For SUBSCRIBING to the physical switch state

# State machine for the test procedure
class TestState(Enum):
    IDLE = "idle_waiting_for_switch"
    READY = "switch_engaged_waiting_for_feedback"
    WAITING_DELAY = "feedback_received_waiting_2s"
    RAMPING = "ramping_throttle_step"
    HOLDING_MAX = "holding_max_throttle_indefinitely"
    EMERGENCY_BRAKING = "emergency_braking_stop"

class AccelerationTestNode(Node):
    def __init__(self):
        super().__init__('acceleration_test_node')
        self.get_logger().info("Starting Autonomous Acceleration & Braking Node...")

        # === TEST PARAMETERS ===
        self.THROTTLE_START_VALUE = 0.1
        self.THROTTLE_END_VALUE = 1.0
        self.THROTTLE_STEP = 0.1
        self.DELAY_AFTER_FEEDBACK_SECONDS = 2.0

        # === RADAR SAFETY PARAMETERS ===
        self.OBSTACLE_FORWARD_DISTANCE = 8.0
        self.OBSTACLE_LATERAL_DISTANCE = 2.0

        # === State variables ===
        self.current_speed = 0.0
        self.current_state = TestState.IDLE
        self.current_throttle_level = 0.0
        self.feedback_received_time = None
        self.obstacle_in_danger_zone = False
        
        # This variable is the primary "safety gate" for the node's operation.
        self.long_control_enabled = False

        # Control outputs
        self.throttle_output = 0.0
        self.brake_output = 0.0

        # === ROS2 Publishers and Subscribers ===
        self.control_pub = self.create_publisher(Control, '/vehicle_control', 10)
        self.radar_sub = self.create_subscription(
            RadarTrack, '/RadarObjects', self.radar_callback, 10)
        self.velocity_sub = self.create_subscription(
            Velocity, '/VehicleSpeed', self.velocity_callback, 10)
        self.switch_sub = self.create_subscription(
            Switch, '/switch_status', self.switch_state_callback, 10)
        
        # Main control loop timer
        self.control_timer = self.create_timer(0.02, self.control_loop)
        
        self.get_logger().info("Node initialized. Emergency braking distance set to 8 meters.")
        self.get_logger().info("State: IDLE. Waiting for the physical Autonomous switch to be enabled.")

    def switch_state_callback(self, msg: Switch):
        """
        Updates the internal safety gate based on the physical switch.
        If the switch is turned off, it triggers a full reset of the test procedure.
        """
        is_now_enabled = (msg.longswitch == 1)
        
        if is_now_enabled and not self.long_control_enabled:
            self.get_logger().info('>>> Autonomous Mode ENGAGED. Test procedure is now active.')
            self.long_control_enabled = True
            # When the switch is first engaged, move to the READY state
            if self.current_state == TestState.IDLE:
                self.current_state = TestState.READY
        
        elif not is_now_enabled and self.long_control_enabled:
            self.get_logger().warn('>>> Autonomous Mode DISENGAGED. Resetting test procedure to IDLE state.')
            self.long_control_enabled = False
            self.reset_test_procedure()

    def velocity_callback(self, msg: Velocity):
        """
        Receives velocity feedback, which is used to trigger the next step in the ramp.
        """
        self.current_speed = msg.vehicle_velocity
        
        # We only care about feedback if the switch is on and we are waiting for it
        if self.long_control_enabled and self.current_state in [TestState.READY, TestState.RAMPING]:
            self.feedback_received_time = self.get_clock().now()
            self.current_state = TestState.WAITING_DELAY
            self.get_logger().info(f"Feedback received. Starting {self.DELAY_AFTER_FEEDBACK_SECONDS}s timer before next ramp.")

    def radar_callback(self, msg: RadarTrack):
        """
        Checks for obstacles and sets a flag if one is detected in the danger zone.
        """
        if not self.long_control_enabled:
            return

        is_too_close = (0 < msg.x_distance <= self.OBSTACLE_FORWARD_DISTANCE)
        is_in_path = (abs(msg.y_distance) <= self.OBSTACLE_LATERAL_DISTANCE)

        if is_too_close and is_in_path:
            self.obstacle_in_danger_zone = True

    def reset_test_procedure(self):
        """Resets the entire test to its initial, safe state."""
        self.get_logger().info("Resetting test procedure to IDLE.")
        self.current_throttle_level = 0.0
        self.feedback_received_time = None
        self.obstacle_in_danger_zone = False
        self.current_state = TestState.IDLE
        self.throttle_output = 0.0
        self.brake_output = 0.0

    def control_loop(self):
        """
        Main control loop. It checks the safety gate first, then executes state logic.
        """
        
        # --- 1. SAFETY GATE ---
        # If the switch is off, do not run any logic.
        # A safe, zero-command message will be sent at the end.
        if self.long_control_enabled:
            
            previous_state = self.current_state
            
            # --- 2. High-Priority Check: Obstacle Detection ---
            if self.obstacle_in_danger_zone:
                self.current_state = TestState.EMERGENCY_BRAKING
            
            # --- 3. State Machine Logic ---
            # Default to zero brake unless in emergency state
            self.brake_output = 0.0

            if self.current_state == TestState.READY:
                self.throttle_output = 0.0
                
            elif self.current_state == TestState.EMERGENCY_BRAKING:
                self.throttle_output = 0.0
                self.brake_output = 1.0  # Apply full brake
                if previous_state != TestState.EMERGENCY_BRAKING:
                    self.get_logger().error("OBSTACLE DETECTED! APPLYING FULL BRAKE. The system will not proceed until reset via the autonomous switch.")

            elif self.current_state == TestState.WAITING_DELAY:
                # The throttle output remains at its last level during the wait
                if self.feedback_received_time:
                    elapsed_time = (self.get_clock().now() - self.feedback_received_time).nanoseconds / 1e9
                    if elapsed_time >= self.DELAY_AFTER_FEEDBACK_SECONDS:
                        self.current_state = TestState.RAMPING
                
            elif self.current_state == TestState.RAMPING:
                if self.current_throttle_level < self.THROTTLE_START_VALUE:
                    self.current_throttle_level = self.THROTTLE_START_VALUE
                else:
                    self.current_throttle_level += self.THROTTLE_STEP

                self.current_throttle_level = min(self.current_throttle_level, self.THROTTLE_END_VALUE)
                self.get_logger().info(f"Ramping to throttle: {self.current_throttle_level:.1f}. Waiting for next velocity feedback...")
                
                self.throttle_output = self.current_throttle_level
                
                if self.current_throttle_level >= self.THROTTLE_END_VALUE:
                    self.current_state = TestState.HOLDING_MAX
                    self.get_logger().info("Reached max throttle. Holding indefinitely.")

            elif self.current_state == TestState.HOLDING_MAX:
                self.throttle_output = self.THROTTLE_END_VALUE
        
        else: # If long_control_enabled is False
            self.throttle_output = 0.0
            self.brake_output = 0.0

        # --- 4. Publish Control Message ---
        # This part runs every cycle, ensuring a command is always being sent.
        # The values depend on the outcome of the logic above.
        control_msg = Control()
        control_msg.throttle = float(self.throttle_output)
        control_msg.brake = float(self.brake_output)
        control_msg.steering = 0.0  # Steering is not used in this test
        self.control_pub.publish(control_msg)
        
        # --- 5. Periodic Logging ---
        if not hasattr(self, 'last_log_time'): self.last_log_time = time.time()
        current_time = time.time()
        if current_time - self.last_log_time > 1.0:
            self.last_log_time = current_time
            
            if not self.long_control_enabled:
                log_message = "State: IDLE | Waiting for Autonomous switch to be enabled..."
            else:
                log_message = (
                    f"State: {self.current_state.value} | "
                    f"Throttle: {self.throttle_output:.2f} | "
                    f"Brake: {self.brake_output:.2f} | "
                    f"Speed: {self.current_speed * 3.6:.1f} km/h"
                )
            self.get_logger().info(log_message)

def main(args=None):
    rclpy.init(args=args)
    test_node = None
    try:
        test_node = AccelerationTestNode()
        rclpy.spin(test_node)
    except KeyboardInterrupt:
        if test_node: test_node.get_logger().info("Node shutting down due to KeyboardInterrupt...")
    finally:
        if test_node:
            # Send a final safe BRAKE command on shutdown for safety
            final_control = Control(throttle=0.0, brake=1.0, steering=0.0)
            test_node.control_pub.publish(final_control)
            test_node.get_logger().info("Sent final safe brake command.")
            time.sleep(0.1) # Allow time for the message to be sent
            test_node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

if __name__ == '__main__':
    main()