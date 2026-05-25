import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64MultiArray
from sensor_msgs.msg import JointState
import math
import time

# IMPORT YOUR IK SOLVER
# (Assumes ik_solver.py is in the same folder or python path)
# If this fails, just copy the QBiKinematics class directly into this file for now.
from .ik_solver import QBiKinematics 
# Note: In ROS 2, relative imports can be tricky. 
# If the line above fails, COPY AND PASTE THE ENTIRE IK CLASS HERE instead.

class PushupNode(Node):
    def __init__(self):
        super().__init__('pushup_node')
        
        self.ik = QBiKinematics()
        self.pub = self.create_publisher(Float64MultiArray, '/qbi/joint_commands', 10)
        self.timer = self.create_timer(0.02, self.update) # 50Hz
        
        self.start_time = time.time()
        self.get_logger().info("Push-up Node Started! Watch your fingers.")

    def update(self):
        t = time.time() - self.start_time
        
        # --- TRAJECTORY GENERATION ---
        # Smooth Sine Wave for Height (Z)
        # Goes from -110mm (crouch) to -160mm (tall)
        z_height = -135 + 25 * math.sin(t * 2.0)
        
        # Keep feet at natural width (Y = +/- Hip Link)
        # This keeps the legs vertical (Hip Roll = 0)
        y_width = -42.0 
        
        # Feet centered under hips (X = 0)
        x_pos = 0.0

        # --- CALCULATE ANGLES ---
        # FL (Front Left) -> Index 0
        fl_angles = self.ik.solve_leg_ik(x_pos, y_width, z_height, 0)
        
        # FR (Front Right) -> Index 1
        # Right legs need negative Y to be "outwards"
        fr_angles = self.ik.solve_leg_ik(x_pos, -y_width, z_height, 1)
        
        # RL (Rear Left) -> Index 2
        rl_angles = self.ik.solve_leg_ik(x_pos, y_width, z_height, 2)
        
        # RR (Rear Right) -> Index 3
        rr_angles = self.ik.solve_leg_ik(x_pos, -y_width, z_height, 3)

        # --- COMBINE & SEND ---
        # The Hardware Node expects 12 angles: 
        # [FL_Roll, FL_Pitch, FL_Knee, FR_..., RL_..., RR_...]
        
        all_angles = (
            fl_angles + 
            fr_angles + 
            rl_angles + 
            rr_angles
        )
        
        msg = Float64MultiArray()
        msg.data = all_angles
        self.pub.publish(msg)

def main(args=None):
    rclpy.init(args=args)
    node = PushupNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()