import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64MultiArray
from sensor_msgs.msg import JointState

from .FeetechQBi import BROADCAST_ID, FeetechQBi, ServoState

# --- to zero out just in case
# ros2 topic pub --once /qbi/joint_commands std_msgs/msg/Float64MultiArray "{data: [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]}"

# --- CONFIGURATION ---
SERIAL_PORT = '/dev/ttyUSB0'
BAUD_RATE = 1000000

class HardwareNode(Node):
    def __init__(self):
        super().__init__('qbi_hardware')

        try:
            self.driver = FeetechQBi(port=SERIAL_PORT, baud=BAUD_RATE)
            self.driver.open()
            self.get_logger().info("Servo Driver Initialized (Round-Robin Mode)")
        except Exception as e:
            self.get_logger().error(f"Failed to open serial port: {e}")
            return

        self.servo_ids = [1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12]
        self.joint_names = [
            'fl_hip_aa', 'fl_hip_fe', 'fl_knee', 
            'fr_hip_aa', 'fr_hip_fe', 'fr_knee',
            'rl_hip_aa', 'rl_hip_fe', 'rl_knee', 
            'rr_hip_aa', 'rr_hip_fe', 'rr_knee'
        ]
        
        # OFFSETS & POLARITY (Your verified values)
        # UNCONFIRMED: indices 1-2 (fl_hip_fe, fl_knee) were set from an earlier,
        # buggy find_calibration.py run and are suspected wrong -- see the
        # warning comment on CALIB_OFFSETS/MOTOR_DIRS in
        # src/qbi_hardware/test_manual/leg_common.py before trusting these.
        self.calib_offsets = [0.5, -3.43, 3.25, 6.0, 11.0, 2.0, -5.0, 5.0, -3.0, 6.0, -6.0, -1.0]
        self.motor_dirs = [-1, 1, 1, 1, 1, -1, 1, -1, 1, -1, 1, -1]

        # --- ROUND ROBIN STATE CACHE ---
        # We store the last known ServoState for all 12 motors
        self.cache_states = [ServoState(0, 0, 0, 0.0, 0) for _ in range(12)]
        self.current_read_index = 0 # Whose turn is it to be read?

        self.subscription = self.create_subscription(
            Float64MultiArray, '/qbi/joint_commands', self.command_callback, 10)
            
        self.joint_pub = self.create_publisher(JointState, '/qbi/joint_states', 10)
        
        # INCREASE TIMER SPEED: 50Hz (0.02s) to match the command rate
        self.timer = self.create_timer(0.02, self.timer_callback)

    def command_callback(self, msg):
        targets_deg = msg.data
        if len(targets_deg) != len(self.servo_ids): return

        targets_steps = []
        for i, deg in enumerate(targets_deg):
            corrected_deg = (deg * self.motor_dirs[i]) + self.calib_offsets[i]
            steps = 2048 + int(corrected_deg * (4096 / 360.0))
            targets_steps.append(steps)
            
        self.driver.sync_write_positions(self.servo_ids, targets_steps)

    def timer_callback(self):
        # 1. READ ONLY ONE MOTOR (The one at current_index)
        target_id = self.servo_ids[self.current_read_index]

        try:
            # Read fresh data for JUST this motor
            state = self.driver.read_state(target_id)
            if state is not None:
                self.cache_states[self.current_read_index] = state
        except Exception:
            pass # Ignore read errors to keep moving smoothly

        # 2. Advance the index (0 -> 1 -> ... -> 11 -> 0)
        self.current_read_index = (self.current_read_index + 1) % 12

        # 3. PUBLISH EVERYTHING (Using Mix of Fresh + Cached Data)
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = self.joint_names

        positions_rad = []
        efforts = []

        for i in range(12):
            # Retrieve from cache
            steps = self.cache_states[i].position

            # Convert to Rads
            raw_deg = (steps - 2048) * (360.0 / 4096.0)
            logical_deg = (raw_deg - self.calib_offsets[i]) * self.motor_dirs[i]
            rad = logical_deg * (3.14159 / 180.0)

            positions_rad.append(rad)
            efforts.append(self.cache_states[i].load)

        msg.position = positions_rad
        msg.effort = efforts
        self.joint_pub.publish(msg)

    def __del__(self):
        if hasattr(self, 'driver'): self.driver.close()

    def destroy_node(self):
        self.get_logger().info("Shutting down! Forcing servos to relax...")
        try:
            if hasattr(self, 'driver') and self.driver.ser is not None and self.driver.ser.is_open:
                self.driver.sync_write_torque(BROADCAST_ID, False)
                self.driver.close()  # flushes before closing
        except Exception as e:
            self.get_logger().error(f"Failed to relax servos during shutdown: {e}")

        super().destroy_node()

def main(args=None):
    rclpy.init(args=args)
    node = HardwareNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass # We don't need to do anything here anymore, destroy_node handles it
    finally:
        node.destroy_node()
        # FIX FOR ROS 2 JAZZY CRASH:
        if rclpy.ok(): 
            rclpy.shutdown()

if __name__ == '__main__':
    main()