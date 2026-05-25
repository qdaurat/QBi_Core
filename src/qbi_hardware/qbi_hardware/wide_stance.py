import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64MultiArray
from .ik_solver import QBiKinematics

class WideStance(Node):
    def __init__(self):
        super().__init__('wide_stance')
        self.ik = QBiKinematics()
        self.pub = self.create_publisher(Float64MultiArray, '/qbi/joint_commands', 10)
        self.timer = self.create_timer(1.0, self.send_command) # Send once per second

    def send_command(self):
        # We ask for a WIDE stance (Feet 80mm out from hip center)
        # Normal was 42mm. 80mm is very wide.
        y_width = 80.0 
        z_height = -150.0
        
        # FL (Left needs +Y to go out)
        fl = self.ik.solve_leg_ik(0, y_width, z_height, 0)
        # RL (Left needs +Y to go out)
        rl = self.ik.solve_leg_ik(0, y_width, z_height, 2)
        
        # FR (Right needs -Y to go out)
        fr = self.ik.solve_leg_ik(0, -y_width, z_height, 1)
        # RR (Right needs -Y to go out)
        rr = self.ik.solve_leg_ik(0, -y_width, z_height, 3)

        all_angles = fl + fr + rl + rr
        
        msg = Float64MultiArray()
        msg.data = all_angles
        self.pub.publish(msg)
        self.get_logger().info("Commanding WIDE STANCE. All legs should splay OUT.")

def main(args=None):
    rclpy.init(args=args)
    node = WideStance()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()