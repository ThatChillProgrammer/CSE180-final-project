"""Publish timestamped person detections from the warehouse RGB camera."""

from copy import copy
from time import monotonic

from cv_bridge import CvBridge, CvBridgeError
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from ultralytics import YOLO
from vision_msgs.msg import Detection2D, Detection2DArray, ObjectHypothesisWithPose


ANNOUNCEMENT_CONFIDENCE = 0.75


class PersonDetector(Node):
    def __init__(self):
        super().__init__('person_detector')
        model_path = self.declare_parameter('model', 'yolo11n.pt').value
        self.confidence = self.declare_parameter('confidence', 0.45).value
        max_fps = self.declare_parameter('max_fps', 3.0).value
        self.device = self.declare_parameter('device', 'cpu').value
        image_topic = self.declare_parameter('image_topic', '/rgbd_camera/image').value
        if not 0.0 < self.confidence <= 1.0 or not max_fps > 0.0:
            raise ValueError('Set confidence in (0, 1] and max_fps above zero.')
        self.period = 1.0 / max_fps
        self.next_frame = 0.0

        self.bridge = CvBridge()
        self.get_logger().info(f'Loading {model_path} on {self.device}')
        self.model = YOLO(model_path, task='detect')
        person_ids = [index for index, name in self.model.names.items() if name == 'person']
        if len(person_ids) != 1:
            raise ValueError('The model must have one class named person.')
        self.person_id = person_ids[0]

        self.publisher = self.create_publisher(Detection2DArray, '/search/detections', 10)
        # Keep only the newest image when inference falls behind the camera.
        qos = copy(qos_profile_sensor_data)
        qos.depth = 1
        self.subscription = self.create_subscription(Image, image_topic, self.detect, qos)
        self.get_logger().info(f'Ready on {image_topic} at confidence {self.confidence:.2f}')

    def detect(self, image):
        start = monotonic()
        if start < self.next_frame:
            return
        self.next_frame = start + self.period
        try:
            pixels = self.bridge.imgmsg_to_cv2(image, desired_encoding='bgr8')
        except CvBridgeError as exc:
            self.get_logger().warning(f'Could not convert RGB image: {exc}', throttle_duration_sec=5)
            return

        result = self.model.predict(
            source=pixels, imgsz=640, conf=self.confidence, classes=[self.person_id],
            device=self.device, verbose=False,
        )[0]

        output = Detection2DArray()
        output.header = image.header
        for bounds, score in zip(result.boxes.xyxy.cpu().tolist(),
                                 result.boxes.conf.cpu().tolist()):
            if score < self.confidence:
                continue
            left, top, right, bottom = bounds
            box = Detection2D()
            box.header = image.header
            box.bbox.center.position.x = (left + right) / 2.0
            box.bbox.center.position.y = (top + bottom) / 2.0
            box.bbox.size_x = right - left
            box.bbox.size_y = bottom - top
            hypothesis = ObjectHypothesisWithPose()
            hypothesis.hypothesis.class_id = 'person'
            hypothesis.hypothesis.score = score
            box.results.append(hypothesis)
            output.detections.append(box)
            if score >= ANNOUNCEMENT_CONFIDENCE:
                self.get_logger().info(f'Possible person detected (YOLO confidence: {score:.1%})')
        self.publisher.publish(output)


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = PersonDetector()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
