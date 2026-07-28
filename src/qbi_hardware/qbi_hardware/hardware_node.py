import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64MultiArray
from sensor_msgs.msg import JointState

from .Feetech import BROADCAST_ID, FeetechQBi, ServoState
from . import qbi_robot_parameters as params

# --- to zero out just in case
# ros2 topic pub --once /qbi/joint_commands std_msgs/msg/Float64MultiArray "{data: [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]}"

class HardwareNode(Node):
    def __init__(self):
        super().__init__('qbi_hardware')

        try:
            self.driver = FeetechQBi(port=params.SERIAL_PORT, baud=params.BAUD_RATE, servo_ids=params.SERVO_IDS)
            self.driver.open()
            self.get_logger().info("Servo Driver Initialized (Round-Robin Mode)")
        except Exception as e:
            self.get_logger().error(f"Failed to open serial port: {e}")
            return

        self.servo_ids = params.SERVO_IDS
        self.joint_names = params.JOINT_NAMES

        # OFFSETS & POLARITY -- see qbi_robot_parameters.py for confidence
        # notes per leg. That file is the single source of truth; don't
        # hand-edit these here, it's what caused hardware_node.py and
        # test_manual/leg_common.py to silently drift out of sync before.
        self.calib_offsets = params.CALIB_OFFSETS
        self.motor_dirs = params.MOTOR_DIRS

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
            # Clamp to the joint type's safe range (qbi_robot_parameters.py)
            # before calibration -- a software backstop against ever
            # commanding a joint into its mechanical hardstop again.
            lo, hi = params.safe_range_deg(i)
            clamped_deg = max(lo, min(hi, deg))
            if clamped_deg != deg:
                self.get_logger().warn(
                    f"{self.joint_names[i]}: commanded {deg:.1f}deg clamped to "
                    f"{clamped_deg:.1f}deg (safe range {lo}..{hi})")
            corrected_deg = (clamped_deg * self.motor_dirs[i]) + self.calib_offsets[i]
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
            if hasattr(self, 'driver') and self.driver.is_open():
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