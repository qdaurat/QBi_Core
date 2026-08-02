"""
Following-person behavior: move toward detected human.
Uses bearing (X) and closeness (Y) from vision to guide locomotion.
"""
import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64MultiArray, Bool
from geometry_msgs.msg import Vector3Stamped
import math
import time


class FollowingPersonNode(Node):
    """Follow behavior: move toward and track a detected person."""

    def __init__(self):
        super().__init__('following_person')

        self.sub_target = self.create_subscription(
            Vector3Stamped, '/qbi/vision/target', self.target_callback, 10)
        self.sub_estop = self.create_subscription(
            Bool, '/qbi/estop', self.estop_callback, 10)

        self.pub_commands = self.create_publisher(
            Float64MultiArray, '/qbi/joint_commands', 10)

        self.bearing_rad = 0.0
        self.closeness = 0.0
        self.confidence = 0.0
        self.target_found = False
        self.emergency_stop = False

        self.max_stride = 50.0
        self.max_turn = 40.0
        self.target_distance = 0.6

        self.lost_frames = 0
        self.lost_threshold = 30

        self.timer = self.create_timer(0.02, self.behavior_loop)
        self.get_logger().info("Following person behavior started")

    def target_callback(self, msg):
        """Update target info from vision."""
        self.bearing_rad = msg.vector.x
        self.closeness = msg.vector.y
        self.confidence = msg.vector.z

        if self.confidence > 0.3:
            self.target_found = True
            self.lost_frames = 0
        else:
            self.lost_frames += 1
            if self.lost_frames >= self.lost_threshold:
                self.target_found = False

    def estop_callback(self, msg):
        """Emergency stop handler."""
        self.emergency_stop = msg.data
        if self.emergency_stop:
            self.get_logger().warn("ESTOP: stopping follow")

    def behavior_loop(self):
        """Main behavior logic running at 50Hz."""
        if self.emergency_stop:
            self._send_neutral_pose()
            return

        if not self.target_found:
            self._send_neutral_pose()
            return

        commands = self._compute_follow_pose()
        self._send_commands(commands)

        if int(time.time()) % 5 == 0:
            self.get_logger().info(
                f"Following: bearing={math.degrees(self.bearing_rad):.1f}° "
                f"closeness={self.closeness:.2f} conf={self.confidence:.2f}")

    def _compute_follow_pose(self):
        """
        Compute pose to move toward target.
        - bearing: turn left/right toward person
        - closeness: stop when close enough
        """
        turn_input = math.sin(self.bearing_rad) * 0.8

        if self.closeness < self.target_distance:
            stride_input = 0.8
        elif self.closeness > self.target_distance * 1.3:
            stride_input = 0.0
        else:
            stride_input = 0.4

        stride = stride_input * self.max_stride
        turn = turn_input * self.max_turn

        commands = []
        for leg_idx in range(4):
            stride_left = stride - turn if leg_idx < 2 else stride + turn
            stride_right = stride + turn if leg_idx < 2 else stride - turn

            hip_aa = turn * (0.5 if leg_idx % 2 == 0 else -0.5)
            hip_fe = (stride_left if leg_idx % 2 == 0 else stride_right) / 30.0
            knee = -max(0, abs((stride_left if leg_idx % 2 == 0 else stride_right)) / 50.0 * 30.0)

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
    node = FollowingPersonNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
