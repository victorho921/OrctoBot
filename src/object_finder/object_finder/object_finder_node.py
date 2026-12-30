"""Detects objects in the color image, measures them with depth, puts them on the map."""
from collections import deque
import os
import time

from ament_index_python.packages import get_package_share_directory
import cv2
from cv_bridge import CvBridge
from geometry_msgs.msg import PointStamped
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSProfile, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, CompressedImage, Image
from std_srvs.srv import Trigger
import tf2_geometry_msgs  # noqa: F401  (registers PointStamped with tf2)
from tf2_ros import Buffer, TransformException, TransformListener
from vision_msgs.msg import Detection3D, Detection3DArray, ObjectHypothesisWithPose
from visualization_msgs.msg import Marker, MarkerArray

from object_finder.detector import MODELS
from object_finder.locate import ObjectMemory, box_distance, pixel_to_point


def stamp(msg):
    return msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9


def describe(found, distance):
    return f'{found.label} {found.score:.2f} ' + (
        'no depth' if distance is None else f'{distance:.2f} m')


class ObjectFinder(Node):

    def __init__(self):
        super().__init__('object_finder')
        model = self.declare_parameter('model', 'shoe').value
        if model not in MODELS:
            raise ValueError(f'Unknown model "{model}". Choose from: {", ".join(MODELS)}')
        detector_class, model_file, default_score = MODELS[model]
        # Comma separated names, such as "chair,bottle". Empty means all the model knows.
        targets = self.declare_parameter('targets', '').value
        self.targets = [name.strip() for name in targets.split(',') if name.strip()]
        self.map_frame = self.declare_parameter('map_frame', 'map').value
        self.min_depth = self.declare_parameter('min_depth', 0.2).value
        self.max_depth = self.declare_parameter('max_depth', 5.0).value
        rate = self.declare_parameter('rate', 1.0).value
        # 0 means the model's own default.
        score = self.declare_parameter('score_threshold', 0.0).value or default_score
        input_size = self.declare_parameter('input_size', 320).value
        threads = self.declare_parameter('threads', 2).value
        self.memory = ObjectMemory(
            self.declare_parameter('merge_distance', 0.5).value,
            self.declare_parameter('min_sightings', 3).value)

        unknown = [name for name in self.targets if name not in detector_class.classes]
        if unknown:
            raise ValueError(
                f'The "{model}" model does not know {unknown}. '
                f'It knows: {", ".join(detector_class.classes)}')

        self.detector = detector_class(
            os.path.join(get_package_share_directory('object_finder'), 'models', model_file),
            score, input_size=input_size, threads=threads)
        self.bridge = CvBridge()
        self.camera_info = None
        self.colors = deque(maxlen=5)
        self.depths = deque(maxlen=5)
        self.last_color_time = time.monotonic()
        # Why objects cannot be measured or placed right now; shown in log and picture.
        self.problem = ''

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.create_subscription(CameraInfo, '/camera/color/camera_info',
                                 self.on_camera_info, qos_profile_sensor_data)
        # Reliable, as the camera driver publishes. With best effort, most of these large
        # messages get lost while detection keeps the computer busy.
        image_qos = QoSProfile(depth=5)
        self.create_subscription(Image, '/camera/color/image_raw',
                                 self.colors.append, image_qos)
        self.create_subscription(Image, '/camera/depth/image_raw',
                                 self.depths.append, image_qos)

        self.objects_pub = self.create_publisher(Detection3DArray, '~/objects', 10)
        self.markers_pub = self.create_publisher(MarkerArray, '~/markers', 10)
        self.image_pub = self.create_publisher(CompressedImage, '~/image/compressed', 1)
        self.create_service(Trigger, '~/clear', self.on_clear)
        self.timer = self.create_timer(1.0 / rate, self.on_timer)
        self.get_logger().info(
            f'Looking for: {", ".join(self.targets) or ", ".join(detector_class.classes)}')

    def on_camera_info(self, msg):
        self.camera_info = msg

    def on_clear(self, request, response):
        self.memory.clear()
        self.markers_pub.publish(MarkerArray(markers=[Marker(action=Marker.DELETEALL)]))
        response.success = True
        response.message = 'Forgot all objects'
        return response

    def on_timer(self):
        self.process()
        # Count the next period from now. Otherwise, when detection takes longer than
        # the period, the timer fires again before any new image has been received.
        self.timer.reset()

    def take_images(self):
        """Return the newest color image and its depth image, or None for the depth.

        The queues are emptied, so a slow computer never falls behind.
        """
        colors, depths = list(self.colors), list(self.depths)
        self.colors.clear()
        self.depths.clear()
        if not depths:
            self.problem = 'No depth images received'
            return colors[-1], None
        gap, color, depth = min(
            ((abs(stamp(c) - stamp(d)), c, d) for c in reversed(colors) for d in depths),
            key=lambda item: item[0])
        if gap > 0.05:
            self.problem = f'Color and depth are {gap:.2f} s apart'
            return colors[-1], None
        if (color.width, color.height) != (depth.width, depth.height) \
                or 'depth' in depth.header.frame_id:
            self.problem = 'Depth not aligned: start the camera with depth_registration:=true'
            return color, None
        return color, depth

    def process(self):
        """Detect objects in the newest image, then measure them and put them on the map."""
        if not self.colors:
            if time.monotonic() - self.last_color_time > 3.0:
                self.get_logger().warning('No color images received',
                                          throttle_duration_sec=5.0)
            return
        self.last_color_time = time.monotonic()
        self.problem = ''
        color_msg, depth_msg = self.take_images()
        if self.camera_info is None:
            self.problem = 'No camera_info received'
            depth_msg = None

        image = self.bridge.imgmsg_to_cv2(color_msg, 'bgr8')
        depth = None
        if depth_msg is not None:
            depth = self.bridge.imgmsg_to_cv2(depth_msg)
            if depth_msg.encoding == '16UC1':
                depth = depth * 0.001  # millimetres to metres

        start = time.monotonic()
        detections = self.detector.detect(image, self.targets)
        elapsed = time.monotonic() - start

        labels = []
        for found in detections:
            distance = None
            if depth is not None:
                distance = box_distance(depth, found.box, self.min_depth, self.max_depth)
            labels.append((found, distance))
            if distance is not None:
                self.remember(found, distance, color_msg.header)

        self.publish_objects()
        if self.image_pub.get_subscription_count():
            self.publish_image(image, labels, color_msg.header)

        seen = ', '.join(describe(*label) for label in labels) or 'nothing'
        self.get_logger().info(f'Sees {seen} ({elapsed * 1000:.0f} ms)')
        if self.problem:
            self.get_logger().warning(self.problem)

    def remember(self, found, distance, header):
        x1, y1, x2, y2 = found.box
        point = PointStamped(header=header)
        point.point.x, point.point.y, point.point.z = pixel_to_point(
            (x1 + x2) / 2, (y1 + y2) / 2, distance, self.camera_info.k)
        try:
            on_map = self.tf_buffer.transform(point, self.map_frame).point
        except TransformException as error:
            self.problem = f'Cannot place objects in "{self.map_frame}": {error}'
            return
        entry = self.memory.add(found.label, (on_map.x, on_map.y, on_map.z), found.score)
        if entry.sightings == self.memory.min_sightings:
            x, y, z = entry.position
            self.get_logger().info(
                f'Found {entry.label} #{entry.id} at x={x:.2f} y={y:.2f} z={z:.2f}')

    def publish_objects(self):
        objects = Detection3DArray()
        objects.header.frame_id = self.map_frame
        objects.header.stamp = self.get_clock().now().to_msg()
        markers = MarkerArray()
        for entry in self.memory.confirmed():
            detection = Detection3D(header=objects.header, id=str(entry.id))
            result = ObjectHypothesisWithPose()
            result.hypothesis.class_id = entry.label
            result.hypothesis.score = entry.score
            position = result.pose.pose.position
            position.x, position.y, position.z = entry.position.tolist()
            detection.results.append(result)
            detection.bbox.center = result.pose.pose
            objects.detections.append(detection)

            for kind, name in ((Marker.SPHERE, 'point'), (Marker.TEXT_VIEW_FACING, 'label')):
                marker = Marker(type=kind, ns=name, id=entry.id, action=Marker.ADD)
                marker.header.frame_id = self.map_frame
                # A zero stamp makes RViz use the newest transform.
                marker.header.stamp = Time().to_msg()
                marker.pose.position.x, marker.pose.position.y, marker.pose.position.z = \
                    entry.position.tolist()
                marker.pose.orientation.w = 1.0
                marker.scale.x = marker.scale.y = marker.scale.z = 0.15
                marker.color.r, marker.color.g, marker.color.a = 1.0, 0.4, 1.0
                if kind == Marker.TEXT_VIEW_FACING:
                    marker.text = f'{entry.label} #{entry.id}'
                    marker.pose.position.z += 0.25
                markers.markers.append(marker)
        self.objects_pub.publish(objects)
        self.markers_pub.publish(markers)

    def publish_image(self, image, labels, header):
        image = image.copy()
        for found, distance in labels:
            x1, y1, x2, y2 = found.box
            cv2.rectangle(image, (x1, y1), (x2, y2), (0, 200, 0), 2)
            cv2.putText(image, describe(found, distance), (x1, max(15, y1 - 5)),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 200, 0), 1, cv2.LINE_AA)
        if self.problem:
            cv2.putText(image, self.problem[:75], (8, image.shape[0] - 10),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 0, 255), 1, cv2.LINE_AA)
        _, data = cv2.imencode('.jpg', image, [cv2.IMWRITE_JPEG_QUALITY, 70])
        self.image_pub.publish(
            CompressedImage(header=header, format='jpeg', data=data.tobytes()))


def main():
    rclpy.init()
    try:
        rclpy.spin(ObjectFinder())
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
