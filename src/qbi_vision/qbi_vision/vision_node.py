"""ROS2 vision node: capture, detect, track, publish."""
import rclpy
from rclpy.node import Node
from std_msgs.msg import Header
from geometry_msgs.msg import Vector3Stamped
from sensor_msgs.msg import CompressedImage
from vision_msgs.msg import Detection2DArray, Detection2D, BoundingBox2D, ObjectHypothesisList, ObjectHypothesis
import cv2

from .camera import Camera
from .detector import HumanDetector
from .tracker import SimpleTracker
from .geometry import VisionGeometry


class VisionNode(Node):
    """Main vision processing node."""

    def __init__(self):
        super().__init__('qbi_vision')

        self.camera = Camera(width=1280, height=720, framerate=30)
        if not self.camera.open():
            self.get_logger().error("Failed to open camera")
            return

        self.detector = HumanDetector()
        self.tracker = SimpleTracker()

        camera_info = self.camera.get_camera_info()
        self.geometry = VisionGeometry(camera_info)

        self.pub_detections = self.create_publisher(
            Detection2DArray, '/qbi/vision/detections', 10)
        self.pub_target = self.create_publisher(
            Vector3Stamped, '/qbi/vision/target', 10)
        self.pub_debug = self.create_publisher(
            CompressedImage, '/qbi/vision/debug/compressed', 10)

        self.detection_rate = 10
        self.timer = self.create_timer(1.0 / self.detection_rate, self.timer_callback)

        self.frame_count = 0
        self.get_logger().info("Vision node started at 10Hz detection")

    def timer_callback(self):
        """Main vision loop: capture, detect, track, publish."""
        frame = self.camera.read()
        if frame is None:
            return

        self.frame_count += 1

        detections = self.detector.detect(frame)
        target = self.tracker.track(detections)

        self._publish_detections(detections)
        self._publish_target(target)

        if self.frame_count % 10 == 0:
            self._publish_debug_frame(frame, detections)

        if self.frame_count % 100 == 0:
            self.get_logger().info(
                f"Frame {self.frame_count}: {len(detections)} people, "
                f"target: {target is not None}")

    def _publish_detections(self, detections):
        """Publish all detections as Detection2DArray."""
        msg = Detection2DArray()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'camera'

        for det in detections:
            det2d = Detection2D()
            det2d.header = msg.header

            bbox = BoundingBox2D()
            bbox.center.x = (det['x1'] + det['x2']) / 2.0
            bbox.center.y = (det['y1'] + det['y2']) / 2.0
            bbox.size_x = det['x2'] - det['x1']
            bbox.size_y = det['y2'] - det['y1']
            det2d.bbox = bbox

            hyp = ObjectHypothesis()
            hyp.class_name = 'person'
            hyp.score = det['confidence']
            det2d.results.append(hyp)

            msg.detections.append(det2d)

        self.pub_detections.publish(msg)

    def _publish_target(self, target):
        """Publish tracked target as bearing + closeness."""
        msg = Vector3Stamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'camera'

        if target:
            bearing_data = self.geometry.bbox_to_bearing(target)
            msg.vector.x = bearing_data['bearing_rad']
            msg.vector.y = bearing_data['closeness']
            msg.vector.z = bearing_data['confidence']
        else:
            msg.vector.x = 0.0
            msg.vector.y = 0.0
            msg.vector.z = 0.0

        self.pub_target.publish(msg)

    def _publish_debug_frame(self, frame, detections):
        """Publish annotated frame as compressed image."""
        annotated = self.detector.draw_detections(frame, detections)

        ret, buffer = cv2.imencode('.jpg', annotated)
        if not ret:
            return

        msg = CompressedImage()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'camera'
        msg.format = 'jpeg'
        msg.data = buffer.tobytes()

        self.pub_debug.publish(msg)

    def destroy_node(self):
        """Cleanup on shutdown."""
        self.camera.close()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = VisionNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
