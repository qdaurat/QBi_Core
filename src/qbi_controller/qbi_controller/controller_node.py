import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64MultiArray
from std_msgs.msg import Bool
import math
import time

class ControllerNode(Node):
    def __init__(self):
        super().__init__('qbi_controller')

        # --- PUBLISHER ---
        # Sends commands to the Hardware Node
        self.publisher_ = self.create_publisher(Float64MultiArray, '/qbi/joint_commands', 10)
        
        # --- TIMER (The Heartbeat) ---
        # Run at 50Hz (0.02 seconds)
        # This is the standard speed for quadruped robots
        self.timer = self.create_timer(0.02, self.timer_callback)
        
        self.start_time = time.time()
        self.get_logger().info("Controller Started: Initiating Breathing Sequence...")

        # Safety Subscriber
        self.estop_sub = self.create_subscription(Bool, '/qbi/estop', self.estop_callback, 10)
        self.emergency_stop = False
        
    def estop_callback(self, msg):
        if msg.data:
            self.get_logger().warn("EMERGENCY STOP RECEIVED! Halting motion.")
            self.emergency_stop = True

    def timer_callback(self):

        if self.emergency_stop:
            # Send a "Safe" pose (e.g., all zeros or go limp)
            # For now, let's just hold current position or zero
            msg = Float64MultiArray()
            msg.data = [0.0, 0.0, 0.0] # Go to Home
            self.publisher_.publish(msg)
            return

        # Calculate time elapsed
        t = time.time() - self.start_time
        
        # --- THE "BREATHING" MATH ---
        # Sine wave: Amplitude 20 degrees, Speed 2.0 rad/s
        angle = 20.0 * math.sin(2.0 * t)
        
        # Construct the command
        # Hip (ID 1): 0 degrees (Still)
        # Thigh (ID 2): 45 degrees (Holding leg out)
        # Knee (ID 3): Moves between -20 and +20 (Waving)
        
        # Note: We need to send commands for ALL motors you have.
        # Currently you have 3 active.
        commands = [0.0, 45.0, angle]
        
        # Publish the message
        msg = Float64MultiArray()
        msg.data = commands
        self.publisher_.publish(msg)

def main(args=None):
    rclpy.init(args=args)
    node = ControllerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()