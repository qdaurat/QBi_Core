import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64MultiArray
from sensor_msgs.msg import JointState
import serial
import time
import struct

# --- to zero out just in case
# ros2 topic pub --once /qbi/joint_commands std_msgs/msg/Float64MultiArray "{data: [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]}"

# --- CONFIGURATION ---
SERIAL_PORT = '/dev/ttyUSB0'
BAUD_RATE = 1000000

class FeetechDriver:
    """Handles low-level serial communication with STS3215 servos."""
    def __init__(self, port, baud):
        self.ser = serial.Serial(port, baud, timeout=0.05)
        
    def checksum(self, data):
        return (~(sum(data) & 0xFF)) & 0xFF

    def sync_write_position(self, servo_ids, positions, speed=1000):
        """Moves multiple servos simultaneously."""
        start_addr = 0x2A # Goal Position
        data_len = 4      # 2 bytes Pos + 2 bytes Speed
        total_len = (data_len + 1) * len(servo_ids) + 4
        
        packet = [0xFF, 0xFF, 0xFE, total_len, 0x83, start_addr, data_len]
        
        for i, servo_id in enumerate(servo_ids):
            pos = max(0, min(4096, int(positions[i]))) 
            spd = int(speed)
            packet.extend([servo_id, pos & 0xFF, pos >> 8, spd & 0xFF, spd >> 8])
            
        packet.append(self.checksum(packet[2:]))
        self.ser.write(bytearray(packet))

    def read_state(self, servo_id):
        """
        Reads Position, Load, Volt, Temp using the 'Smart Checksum' method.
        Returns: [Position (steps), Load (int), Voltage (V), Temp (C)]
        """
        self.ser.reset_input_buffer()
        
        # Request 8 bytes from Address 56 (Present Position)
        cmd = [0xFF, 0xFF, servo_id, 0x04, 0x02, 0x38, 0x08]
        cmd.append(self.checksum(cmd[2:]))
        self.ser.write(bytearray(cmd))
        
        # Read extra bytes to hunt for header
        raw = self.ser.read(20)
        
        if len(raw) < 14:
            return None
            
        for i in range(len(raw) - 13):
            if raw[i] == 0xFF and raw[i+1] == 0xFF:
                packet = raw[i : i+14]
                
                # Verify ID and Checksum
                if packet[2] != servo_id: continue
                if self.checksum(packet[2:-1]) != packet[-1]: continue
                
                # Unpack: pos(h), spd(h), load(h), volt(B), temp(B)
                pos, speed, load, volt, temp = struct.unpack('<hhhBB', packet[5:13])
                return [pos, load, volt/10.0, temp]
                
        return None

    def close(self):
        self.ser.close()

class HardwareNode(Node):
    def __init__(self):
        super().__init__('qbi_hardware')
        
        try:
            self.driver = FeetechDriver(SERIAL_PORT, BAUD_RATE)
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
        self.calib_offsets = [0.5, -5.0, 9.0, 6.0, 11.0, 2.0, -5.0, 5.0, -3.0, 6.0, -6.0, -1.0]
        self.motor_dirs = [-1, -1, 1, 1, 1, -1, 1, -1, 1, -1, 1, -1]

        # --- ROUND ROBIN STATE CACHE ---
        # We store the last known [Pos, Load, Volt, Temp] for all 12 motors
        # Initialize with zeros
        self.cache_states = [[0.0, 0.0, 0.0, 0.0] for _ in range(12)]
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
            
        self.driver.sync_write_position(self.servo_ids, targets_steps)

    def timer_callback(self):
        # 1. READ ONLY ONE MOTOR (The one at current_index)
        target_id = self.servo_ids[self.current_read_index]
        
        try:
            # Read fresh data for JUST this motor
            data = self.driver.read_state(target_id)
            if data:
                # Update the cache
                # data = [Pos(steps), Load, Volt, Temp]
                self.cache_states[self.current_read_index] = data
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
            cached_data = self.cache_states[i]
            steps = cached_data[0]
            
            # Convert to Rads
            raw_deg = (steps - 2048) * (360.0 / 4096.0)
            logical_deg = (raw_deg - self.calib_offsets[i]) * self.motor_dirs[i]
            rad = logical_deg * (3.14159 / 180.0)
            
            positions_rad.append(rad)
            efforts.append(cached_data[1])
        
        msg.position = positions_rad
        msg.effort = efforts
        self.joint_pub.publish(msg)

    def __del__(self):
        if hasattr(self, 'driver'): self.driver.close()

    def destroy_node(self):
        self.get_logger().info("Shutting down! Forcing servos to relax...")
        try:
            # 0xFE = Broadcast, 0x28 = Torque Address, 0x00 = OFF
            cmd = [0xFF, 0xFF, 0xFE, 0x04, 0x03, 0x28, 0x00]
            chk = (~(sum(cmd[2:]) & 0xFF)) & 0xFF
            cmd.append(chk)
            
            # FIXED: Go through self.driver to get to the serial port
            if hasattr(self, 'driver') and self.driver.ser.is_open:
                self.driver.ser.write(bytearray(cmd))
                self.driver.ser.flush()  # Force it to send before closing
                self.driver.ser.close()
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