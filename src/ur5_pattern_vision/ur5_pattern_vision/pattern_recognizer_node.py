"""Combine camera frames into one detection in table coordinates."""
import collections

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from geometry_msgs.msg import Point
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import ColorRGBA, UInt32
from tf2_ros import Buffer, TransformListener
from visualization_msgs.msg import Marker, MarkerArray

from pattern_interfaces.msg import PatternDetection
from ur5_pattern_vision.geometry import camera_matrix_from_info, pixel_to_plane, transform_to_matrix
from ur5_pattern_vision.pattern_classifier import ClassifierParams, annotate, classify


class PatternRecognizer(Node):
    def __init__(self):
        super().__init__('pattern_recognizer')
        self.declare_parameter('image_topic', '/ur5/camera/image_raw')
        self.declare_parameter('camera_info_topic', '/ur5/camera/camera_info')
        self.declare_parameter('debug_image_topic', '/ur5/camera/debug_image')
        self.declare_parameter('camera_frame', 'ur5_camera_optical_frame')
        self.declare_parameter('table_frame', 'table')
        self.declare_parameter('frames_per_observation', 3)
        self.declare_parameter('settle_time', 1.0)
        self.declare_parameter('observation_timeout', 15.0)
        self.declare_parameter('saturation_min', 120)
        self.declare_parameter('value_min', 60)
        self.declare_parameter('min_area_px', 300.0)
        self.declare_parameter('unknown_below', 0.35)
        self.declare_parameter('frustum_depth', 0.55)

        gp = self.get_parameter
        self.camera_frame = gp('camera_frame').value
        self.table_frame = gp('table_frame').value
        self.n_frames = int(gp('frames_per_observation').value)
        self.settle = float(gp('settle_time').value)
        self.timeout = float(gp('observation_timeout').value)
        self.frustum_depth = float(gp('frustum_depth').value)
        self.params = ClassifierParams(
            sat_min=int(gp('saturation_min').value), val_min=int(gp('value_min').value),
            min_area_px=float(gp('min_area_px').value), unknown_below=float(gp('unknown_below').value))

        self.bridge = CvBridge()
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.camera_k = None
        self.camera_size = None

        self.pending_round = None
        self.collect_after = None
        self.pending_since = None
        self.results = []

        self.create_subscription(Image, gp('image_topic').value, self.on_image, qos_profile_sensor_data)
        self.create_subscription(CameraInfo, gp('camera_info_topic').value, self.on_info, qos_profile_sensor_data)
        self.create_subscription(UInt32, '/ur5/observation_ready', self.on_ready, 10)
        self.det_pub = self.create_publisher(PatternDetection, '/pattern_detected', 10)
        self.debug_pub = self.create_publisher(Image, gp('debug_image_topic').value, 1)
        marker_qos = QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                                reliability=ReliabilityPolicy.RELIABLE)
        self.marker_pub = self.create_publisher(MarkerArray, '/ur5/vision_markers', marker_qos)
        self.create_timer(1.0, self.publish_frustum)
        self.create_timer(1.0, self.check_timeout)
        self.get_logger().info('pattern_recognizer ready, waiting for /ur5/observation_ready')

    # Callbacks
    def on_info(self, msg):
        if self.camera_k is None:
            self.camera_k = camera_matrix_from_info(msg.k)
            self.camera_size = (msg.width, msg.height)
            self.get_logger().info('camera intrinsics received: fx=%.1f fy=%.1f cx=%.1f cy=%.1f' % (
                msg.k[0], msg.k[4], msg.k[2], msg.k[5]))

    def on_ready(self, msg):
        self.pending_round = int(msg.data)
        self.collect_after = self.get_clock().now() + Duration(seconds=self.settle)
        self.pending_since = self.get_clock().now()
        self.results = []
        self.get_logger().info('round %d: observation pose reached, waiting %.1f s for the camera to settle'
                               % (self.pending_round, self.settle))

    def on_image(self, msg):
        try:
            bgr = self.bridge.imgmsg_to_cv2(msg, 'bgr8')
        except Exception as exc:  # cv_bridge raises CvBridgeError
            self.get_logger().error('cv_bridge conversion failed: %s' % exc)
            return
        try:
            det = classify(bgr, self.params)
        except cv2.error as exc:
            self.get_logger().error('classifier failed on this frame: %s' % exc)
            return
        self.debug_pub.publish(self._debug_msg(bgr, det, msg.header))

        if self.pending_round is None or self.collect_after is None:
            return
        if Time.from_msg(msg.header.stamp) < self.collect_after:
            return   # stale frame: taken before the arm had settled at the observation pose
        self.get_logger().info('round %d frame %d: label=%s conf=%.2f contours=%d vertices=%s circularity=%.2f '
                               'solidity=%.2f' % (
                                   self.pending_round, len(self.results) + 1, det.label, det.confidence,
                                   det.features.get('contours', 0), det.features.get('vertices'),
                                   det.features.get('circularity', 0.0), det.features.get('solidity', 0.0)))
        self.results.append(det)
        if len(self.results) >= self.n_frames:
            self.finish()

    def check_timeout(self):
        if self.pending_round is None:
            return
        if (self.get_clock().now() - self.pending_since).nanoseconds * 1e-9 > self.timeout:
            self.get_logger().error('round %d: no usable camera frames within %.0f s' % (
                self.pending_round, self.timeout))
            self.publish_detection('UNKNOWN', 0.0, None)

    # Core
    def finish(self):
        # Only frames with the winning label contribute to confidence and position.
        votes = collections.Counter(d.label for d in self.results)
        label, _ = votes.most_common(1)[0]
        agree = [d for d in self.results if d.label == label]
        conf = float(np.mean([d.confidence for d in agree]))
        self.get_logger().info('round %d: votes=%s -> %s (conf %.2f), contour area=%.0f px, circularity=%.2f, '
                               'solidity=%.2f, vertices=%s' % (
                                   self.pending_round, dict(votes), label, conf,
                                   agree[0].features.get('area', 0.0), agree[0].features.get('circularity', 0.0),
                                   agree[0].features.get('solidity', 0.0), agree[0].features.get('vertices')))
        xy = None
        if label != 'UNKNOWN':
            xy = self.centre_on_table([d.center_px for d in agree])
            if xy is None:
                self.get_logger().warn('could not project the pattern centre onto the table (TF/intrinsics missing)')
        self.publish_detection(label, conf, xy)

    def centre_on_table(self, centres_px):
        if self.camera_k is None:
            return None
        try:
            tf = self.tf_buffer.lookup_transform(self.table_frame, self.camera_frame, Time())
        except Exception as exc:
            self.get_logger().warn('TF %s <- %s unavailable: %s' % (self.table_frame, self.camera_frame, exc))
            return None
        t_table_cam = transform_to_matrix(tf.transform)
        pts = [pixel_to_plane(u, v, self.camera_k, t_table_cam) for u, v in centres_px]
        pts = [p for p in pts if p is not None]
        if not pts:
            return None
        return float(np.median([p[0] for p in pts])), float(np.median([p[1] for p in pts]))

    def publish_detection(self, label, conf, xy):
        msg = PatternDetection()
        msg.round_id = int(self.pending_round or 0)
        msg.label = label
        msg.confidence = float(conf)
        msg.pose.header.frame_id = self.table_frame
        msg.pose.header.stamp = self.get_clock().now().to_msg()
        if xy is not None:
            msg.pose.pose.position.x, msg.pose.pose.position.y = xy
        msg.pose.pose.orientation.w = 1.0
        self.det_pub.publish(msg)
        self.publish_detection_markers(msg)
        self.pending_round = None
        self.collect_after = None
        self.results = []

    # Visualisation
    def _debug_msg(self, bgr, det, header):
        out = self.bridge.cv2_to_imgmsg(annotate(bgr, det), 'bgr8')
        out.header = header
        return out

    def publish_detection_markers(self, det):
        arr = MarkerArray()
        sphere = Marker()
        sphere.header = det.pose.header
        sphere.ns, sphere.id, sphere.type, sphere.action = 'detected_pattern', 0, Marker.SPHERE, Marker.ADD
        sphere.pose = det.pose.pose
        sphere.scale.x = sphere.scale.y = sphere.scale.z = 0.03
        sphere.color = ColorRGBA(r=0.1, g=0.9, b=0.2, a=0.9)
        text = Marker()
        text.header = det.pose.header
        text.ns, text.id, text.type, text.action = 'detected_label', 1, Marker.TEXT_VIEW_FACING, Marker.ADD
        text.pose.position.x = det.pose.pose.position.x
        text.pose.position.y = det.pose.pose.position.y
        text.pose.position.z = det.pose.pose.position.z + 0.08
        text.pose.orientation.w = 1.0
        text.scale.z = 0.05
        text.color = ColorRGBA(r=1.0, g=1.0, b=1.0, a=1.0)
        text.text = '%s %.2f' % (det.label, det.confidence)
        if det.label == 'UNKNOWN':
            sphere.action = text.action = Marker.DELETE
        arr.markers = [sphere, text]
        self.marker_pub.publish(arr)

    def publish_frustum(self):
        if self.camera_k is None:
            return
        w, h = self.camera_size
        k, d = self.camera_k, self.frustum_depth
        corners = []
        for u, v in ((0, 0), (w, 0), (w, h), (0, h)):
            corners.append(Point(x=(u - k[0, 2]) / k[0, 0] * d, y=(v - k[1, 2]) / k[1, 1] * d, z=d))
        apex = Point()
        m = Marker()
        m.header.frame_id = self.camera_frame
        m.ns, m.id, m.type, m.action = 'camera_frustum', 0, Marker.LINE_LIST, Marker.ADD
        m.scale.x = 0.004
        m.color = ColorRGBA(r=1.0, g=0.8, b=0.0, a=0.9)
        m.pose.orientation.w = 1.0
        for c in corners:
            m.points += [apex, c]
        for i in range(4):
            m.points += [corners[i], corners[(i + 1) % 4]]
        arr = MarkerArray()
        arr.markers = [m]
        self.marker_pub.publish(arr)


def main(args=None):
    rclpy.init(args=args)
    node = PatternRecognizer()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
