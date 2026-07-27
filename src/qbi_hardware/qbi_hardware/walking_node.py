import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64MultiArray
from sensor_msgs.msg import Joy
from .ik_solver import QBiKinematics 
import math
import time

class WalkingNode(Node):
    def __init__(self):
        super().__init__('walking_node')
        
        self.ik = QBiKinematics()
        self.pub = self.create_publisher(Float64MultiArray, '/qbi/joint_commands', 10)
        self.joy_sub = self.create_subscription(Joy, '/joy', self.joy_callback, 10)
        
        self.timer = self.create_timer(0.02, self.update) # 50Hz
        self.start_time = time.time()
        
        self.MAX_STEP_HEIGHT = 25.0  
        self.freq = 0.5          
        self.ground_z = -150.0   
        self.y_width = -42.0

        # --- SIT / STAND STATES ---
        self.STANDING_Z = -150.0
        self.SITTING_Z = -70.0  # Adjust this so the chassis touches the floor safely
        
        self.current_z = self.SITTING_Z # Boot up sitting down!
        self.target_z = self.SITTING_Z
        
        self.is_standing = False
        self.last_button_state = 0     

        # --- DYNAMIC LOCOMOTION ---
        self.target_stride = 0.0   
        self.current_stride = 0.0        
        self.target_turn = 0.0     # NEW: What the right stick is asking for
        self.current_turn = 0.0    # NEW: Smoothed turning value

        self.get_logger().info("Walking Node Ready! Press 'X' to Stand up. Left Stick: Fwd/Back. Right Stick: Turn.")

    def joy_callback(self, msg):
        # Left Stick Up/Down (Forward/Back)
        self.target_stride = msg.axes[1] * 60.0
        
        # Right Stick Left/Right (Turning)
        # Note: axes[3] is usually the Right Stick X-axis on Linux
        self.target_turn = msg.axes[3] * 40.0 

        # --- SIT/STAND TOGGLE (Button 0 is usually 'X' on PS4) ---
        if len(msg.buttons) > 0:
            current_button = msg.buttons[0]
            # Edge detection: only trigger when the button is first pushed down
            if current_button == 1 and self.last_button_state == 0:
                self.is_standing = not self.is_standing
                if self.is_standing:
                    self.target_z = self.STANDING_Z
                    self.get_logger().info("Standing up!")
                else:
                    self.target_z = self.SITTING_Z
                    self.get_logger().info("Sitting down!")
            
            self.last_button_state = current_button

    def get_leg_position(self, t, phase_offset, specific_stride, step_height):

        if not self.is_standing and abs(self.current_z - self.SITTING_Z) < 5.0:
            return 0.0, self.current_z

        cycle = (t * self.freq + phase_offset) % 1.0
        half_stride = specific_stride / 2.0 
        
        if cycle < 0.5:
            progress = (cycle / 0.5) * math.pi
            # Use current_z instead of a fixed ground_z
            z = self.current_z + math.sin(progress) * step_height
            x = -half_stride * math.cos(progress)
        else:
            progress = (cycle - 0.5) / 0.5
            z = self.current_z
            x = half_stride - (specific_stride * progress)
            
        return x, z

    def update(self):
        # Smoothly blend both translation and rotation
        self.current_stride += (self.target_stride - self.current_stride) * 0.05
        self.current_turn += (self.target_turn - self.current_turn) * 0.05
        self.current_z += (self.target_z - self.current_z) * 0.05
        
        t = time.time() - self.start_time
        
        # --- DIFFERENTIAL STEERING MATH ---
        # If we want to turn left (positive turn), right legs must stride further than left legs.
        stride_left = self.current_stride - self.current_turn
        stride_right = self.current_stride + self.current_turn

        # --- AMPLITUDE SCALING ---
        # Calculate total movement speed
        speed = abs(self.current_stride) + abs(self.current_turn)
        
        # If speed is 0, ratio is 0. If speed is >= 5, ratio is 1.0.
        # This ensures the feet lift to full height even if you are walking slowly, 
        # but drops perfectly to 0 when you stop.
        speed_ratio = min(1.0, speed / 5.0) 
        dynamic_step = self.MAX_STEP_HEIGHT * speed_ratio
        
        # --- CALCULATE 2D POSITIONS PER LEG ---
        # Pair 1: Offset 0.0 (FL and RR)
        x_fl, z_fl = self.get_leg_position(t, 0.0, stride_left, dynamic_step)
        x_rr, z_rr = self.get_leg_position(t, 0.0, stride_right, dynamic_step)
        
        # Pair 2: Offset 0.5 (FR and RL)
        x_fr, z_fr = self.get_leg_position(t, 0.5, stride_right, dynamic_step)
        x_rl, z_rl = self.get_leg_position(t, 0.5, stride_left, dynamic_step)
        
        # --- SOLVE IK ---
        # Local x is +forward, matching ik_solver's frame convention directly
        # (the negation that used to live here is gone -- the IK's x sign was
        # flipped to +x=forward so no caller has to translate anymore).
        fl = self.ik.solve_leg_ik(x_fl, self.y_width, z_fl, 0)
        rr = self.ik.solve_leg_ik(x_rr, -self.y_width, z_rr, 3)
        fr = self.ik.solve_leg_ik(x_fr, -self.y_width, z_fr, 1)
        rl = self.ik.solve_leg_ik(x_rl, self.y_width, z_rl, 2)

        all_angles = fl + fr + rl + rr
        msg = Float64MultiArray()
        msg.data = all_angles
        self.pub.publish(msg)

def main(args=None):
    rclpy.init(args=args)
    node = WalkingNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        # FIX FOR ROS 2 JAZZY CRASH:
        if rclpy.ok():
            rclpy.shutdown()

if __name__ == '__main__':
    main()