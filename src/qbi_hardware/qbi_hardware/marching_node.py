import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64MultiArray
from .ik_solver import QBiKinematics 
import math
import time

class MarchingNode(Node):
    def __init__(self):
        super().__init__('marching_node')
        
        self.ik = QBiKinematics()
        self.pub = self.create_publisher(Float64MultiArray, '/qbi/joint_commands', 10)
        self.timer = self.create_timer(0.02, self.update) # 50Hz
        self.start_time = time.time()
        
        # --- GAIT PARAMETERS ---
        self.step_height = 25.0  # How high to lift the foot (mm)
        self.freq = 0.5          # Steps per second (Hz)
        self.ground_z = -150.0   # Standing height
        self.y_width = -42.0     # Your specific hip offset (Negative for Left)
        self.stride_length = 40.0  # How far the foot moves forward/back (mm)

        self.get_logger().info("Marching Node Started! Robot will trot in place.")
        
    def get_leg_position(self, t, phase_offset):
        """
        Generates both X and Z coordinates for a foot.
        phase_offset: 0.0 for Pair 1, 0.5 for Pair 2
        """
        cycle = (t * self.freq + phase_offset) % 1.0
        half_stride = self.stride_length / 2.0 
        
        if cycle < 0.5:
            # --- SWING PHASE (Moving Forward in the Air) ---
            # Map the 0.0->0.5 cycle time to 0->Pi for smooth trigonometry
            progress = (cycle / 0.5) * math.pi
            
            # Z: Sine wave gives a smooth arc up and down
            z = self.ground_z + math.sin(progress) * self.step_height
            
            # X: Cosine wave gives smooth acceleration forward. 
            # Starts at -half_stride (back), smoothly swings to +half_stride (front)
            x = -half_stride * math.cos(progress)
            
        else:
            # --- STANCE PHASE (Pushing Backward on the Ground) ---
            # Map the 0.5->1.0 cycle time to 0.0->1.0 for linear math
            progress = (cycle - 0.5) / 0.5
            
            z = self.ground_z
            
            # X: Move linearly from +half_stride (front) to -half_stride (back)
            # A linear pull ensures the body moves at a constant speed
            x = half_stride - (self.stride_length * progress)
            
        return x, z

    def update(self):
        t = time.time() - self.start_time
        
        # --- CALCULATE 2D POSITIONS (X, Z) ---
        x1, z1 = self.get_leg_position(t, 0.0) # Pair 1 (FL, RR)
        x2, z2 = self.get_leg_position(t, 0.5) # Pair 2 (FR, RL)
        
        # --- SOLVE IK ---
        # Local x is +forward, matching ik_solver's frame convention directly
        # (no negation needed since the IK's x sign was flipped to +x=forward).
        fl = self.ik.solve_leg_ik(x1, self.y_width, z1, 0)
        rr = self.ik.solve_leg_ik(x1, -self.y_width, z1, 3)

        fr = self.ik.solve_leg_ik(x2, -self.y_width, z2, 1)
        rl = self.ik.solve_leg_ik(x2, self.y_width, z2, 2)

        # --- PUBLISH ---
        all_angles = fl + fr + rl + rr
        msg = Float64MultiArray()
        msg.data = all_angles
        self.pub.publish(msg)

def main(args=None):
    rclpy.init(args=args)
    node = MarchingNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()