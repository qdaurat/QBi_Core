"""
Looking-for-person behavior: search for humans by turning in place.
If target found via vision, delegates to following_person.
"""
import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64MultiArray, Bool
from geometry_msgs.msg import Vector3Stamped
import math
import time


class LookingForPersonNode(Node):
    """Search behavior: scan head/body until person found."""

    def __init__(self):
        super().__init__('looking_for_person')

        self.sub_target = self.create_subscription(
            Vector3Stamped, '/qbi/vision/target', self.target_callback, 10)
        self.sub_estop = self.create_subscription(
            Bool, '/qbi/estop', self.estop_callback, 10)

        self.pub_commands = self.create_publisher(
            Float64MultiArray, '/qbi/joint_commands', 10)

        self.target_found = False
        self.emergency_stop = False

        self.turn_speed = 30.0
        self.start_time = time.time()
        self.search_phase = 0.0

        self.timer = self.create_timer(0.02, self.behavior_loop)
        self.get_logger().info("Looking for person behavior started")

    def target_callback(self, msg):
        """React to vision detections."""
        confidence = msg.vector.z
        self.target_found = confidence > 0.3

    def estop_callback(self, msg):
        """Emergency stop handler."""
        self.emergency_stop = msg.data
        if self.emergency_stop:
            self.get_logger().warn("ESTOP: stopping search")

    def behavior_loop(self):
        """Main behavior logic running at 50Hz."""
        if self.emergency_stop:
            self._send_neutral_pose()
            return

        if self.target_found:
            self.get_logger().info("TARGET FOUND! Delegating to following behavior")
            return

        t = time.time() - self.start_time
        self.search_phase = math.sin(t * 0.5) * 0.5

        commands = self._generate_search_pose()
        self._send_commands(commands)

        if int(t) % 10 == 0:
            self.get_logger().info(f"Searching... phase={self.search_phase:.2f}")

    def _generate_search_pose(self):
        """
        Generate a searching pose: slowly turn body left/right.
        Stay partially standing for better visibility.
        """
        turn_offset = self.search_phase * 30.0
        body_height = -120.0

        commands = []
        for leg_idx in range(4):
            hip_aa = turn_offset * (1.0 if leg_idx % 2 == 0 else -1.0)
            hip_fe = 10.0
            knee = -30.0
            commands.extend([hip_aa, hip_fe, knee])

        return commands

    def _send_commands(self, commands):
        """Publish joint commands."""
        msg = Float64MultiArray()
        msg.data = commands
        self.pub_commands.publish(msg)

    def _send_neutral_pose(self):
        """Send safe pose (sit down)."""
        msg = Float64MultiArray()
        msg.data = [0.0] * 12
        self.pub_commands.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = LookingForPersonNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
