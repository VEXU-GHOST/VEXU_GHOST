from cv_perception.cv_common import RawDetection
import cv_detector_array
from geometry_msgs.msg import TransformStamped
import numpy as np
import pytest
import rclpy
from sensor_msgs.msg import CameraInfo, Image
from tf2_ros import TransformException
from visualization_msgs.msg import Marker

FX, FY, CX0, CY0 = 600.0, 500.0, 320.0, 240.0
OPTICAL_FRAME = 'camera_color_optical_frame'


class FakeDetector:

    def __init__(self, model_path, device, conf_threshold):
        self.model_path = model_path
        self.device = device
        self.conf_threshold = conf_threshold
        self.detections = []
        self.calls = []

    def detect(self, bgr_image, depth_image):
        self.calls.append((bgr_image, depth_image))
        return list(self.detections)


class FakePublisher:

    def __init__(self, subscribers=0):
        self.msgs = []
        self.subscribers = subscribers

    def publish(self, msg):
        self.msgs.append(msg)

    def get_subscription_count(self):
        return self.subscribers


class FailingBuffer:

    def lookup_transform(self, *args, **kwargs):
        raise TransformException('no tf in test')


@pytest.fixture(scope='module')
def ros():
    rclpy.init()
    yield
    rclpy.shutdown()


def make_tf(parent, child, xyz, quat_xyzw):
    tf = TransformStamped()
    tf.header.frame_id = parent
    tf.child_frame_id = child
    tf.transform.translation.x, tf.transform.translation.y, tf.transform.translation.z = xyz
    q = tf.transform.rotation
    q.x, q.y, q.z, q.w = quat_xyzw
    return tf


# Optical frame (x right, y down, z forward) -> body frame (x forward, y left, z up).
OPTICAL_TO_BODY = (-0.5, 0.5, -0.5, 0.5)


@pytest.fixture
def node(ros, monkeypatch):
    monkeypatch.setattr(cv_detector_array, 'YoloDetector', FakeDetector)
    n = cv_detector_array.CvDetectorArray()
    n.pub = FakePublisher()
    n.marker_pub = FakePublisher(subscribers=0)
    # camera_link sits 1 m above map origin facing +x; optical frame is camera_link rotated.
    n.tf_buffer.set_transform_static(
        make_tf('map', 'camera_link', (1.0, 2.0, 0.5), (0.0, 0.0, 0.0, 1.0)), 'test')
    n.tf_buffer.set_transform_static(
        make_tf('camera_link', OPTICAL_FRAME, (0.0, 0.0, 0.0), OPTICAL_TO_BODY), 'test')
    yield n
    n.destroy_node()


def camera_info():
    info = CameraInfo()
    info.k = [FX, 0.0, CX0, 0.0, FY, CY0, 0.0, 0.0, 1.0]
    return info


def color_msg(h=4, w=6):
    msg = Image()
    msg.header.frame_id = OPTICAL_FRAME
    msg.height, msg.width, msg.step = h, w, w * 3
    msg.encoding = 'bgr8'
    msg.data = bytes(range(h * w * 3))
    return msg


def depth_msg(h=4, w=6):
    msg = Image()
    msg.height, msg.width, msg.step = h, w, w * 2
    msg.encoding = '16UC1'
    msg.data = np.full((h, w), 1000, dtype=np.uint16).tobytes()
    return msg


def feed_all(node):
    node._on_camera_info(camera_info())
    node._on_depth(depth_msg())
    node._on_color(color_msg())


def test_detector_constructed_with_default_model_on_cpu(node):
    assert node.detector.device == 'cpu'
    assert node.detector.conf_threshold == pytest.approx(0.5)
    assert node.detector.model_path.endswith('push_back_cv/models/6-12-26.pt')


def test_camera_info_extracts_intrinsics(node):
    node._on_camera_info(camera_info())
    assert (node.fx, node.fy, node.cx0, node.cy0) == (FX, FY, CX0, CY0)


def test_color_and_depth_callbacks_cache_images(node):
    node._on_depth(depth_msg())
    node._on_color(color_msg())
    assert node.depth_image.shape == (4, 6)
    assert node.color_image.shape == (4, 6, 3)
    assert node.color_frame_id == OPTICAL_FRAME


def test_no_processing_until_all_inputs_present(node):
    node._on_color(color_msg())
    node._on_depth(depth_msg())
    node._on_color(color_msg())
    assert node.detector.calls == []
    assert node.pub.msgs == []
    node._on_camera_info(camera_info())
    node._on_color(color_msg())
    assert len(node.detector.calls) == 1
    assert len(node.pub.msgs) == 1


def test_empty_detections_publish_empty_array_and_clear_markers(node):
    node.marker_pub.subscribers = 1
    feed_all(node)
    assert len(node.pub.msgs) == 1
    assert node.pub.msgs[0].header.frame_id == 'map'
    assert list(node.pub.msgs[0].detections) == []
    assert len(node.marker_pub.msgs) == 1
    markers = node.marker_pub.msgs[0].markers
    assert len(markers) == 1
    assert markers[0].action == Marker.DELETEALL
    assert markers[0].header.frame_id == 'camera_link'


def test_empty_detections_skip_markers_without_subscribers(node):
    feed_all(node)
    assert len(node.pub.msgs) == 1
    assert node.marker_pub.msgs == []


def test_detections_transformed_into_map_frame(node):
    node.detector.detections = [
        RawDetection(cx=320, cy=240, depth_m=2.0, class_name='red', confidence=0.9),
        RawDetection(cx=920, cy=240, depth_m=1.0, class_name='blue', confidence=0.6),
        RawDetection(cx=320, cy=740, depth_m=0.5, class_name='blue', confidence=0.7),
    ]
    feed_all(node)
    assert len(node.pub.msgs) == 1
    out = node.pub.msgs[0]
    assert out.header.frame_id == 'map'
    got = [(d.x, d.y, d.z) for d in out.detections]
    # principal point, 2 m ahead -> straight ahead of camera_link
    assert got[0] == pytest.approx((3.0, 2.0, 0.5))
    # +600 px right at fx=600, 1 m depth -> 1 m to the right (-y)
    assert got[1] == pytest.approx((2.0, 1.0, 0.5))
    # +500 px down at fy=500, 0.5 m depth -> 0.5 m below
    assert got[2] == pytest.approx((1.5, 2.0, 0.0))
    assert [d.is_red for d in out.detections] == [True, False, False]
    assert [d.confidence for d in out.detections] == pytest.approx([0.9, 0.6, 0.7])


def test_markers_published_in_camera_link_when_subscribed(node):
    node.marker_pub.subscribers = 2
    node.detector.detections = [
        RawDetection(cx=320, cy=240, depth_m=2.0, class_name='red', confidence=0.9),
        RawDetection(cx=320, cy=240, depth_m=1.0, class_name='blue', confidence=0.8),
        RawDetection(cx=320, cy=240, depth_m=1.0, class_name='other', confidence=0.8),
    ]
    feed_all(node)
    assert len(node.marker_pub.msgs) == 1
    markers = node.marker_pub.msgs[0].markers
    assert [m.id for m in markers] == [0, 1, 2]
    for m in markers:
        assert m.header.frame_id == 'camera_link'
        assert m.type == Marker.SPHERE
        assert m.action == Marker.ADD
        assert m.color.a == pytest.approx(1.0)
    p = markers[0].pose.position
    assert (p.x, p.y, p.z) == pytest.approx((2.0, 0.0, 0.0))
    assert (markers[0].color.r, markers[0].color.g, markers[0].color.b) == (1.0, 0.0, 0.0)
    assert (markers[1].color.r, markers[1].color.g, markers[1].color.b) == pytest.approx(
        (0.1, 0.4, 1.0))
    assert (markers[2].color.r, markers[2].color.g, markers[2].color.b) == pytest.approx(
        (0.8, 0.8, 0.8))


def test_tf_failure_publishes_nothing(node):
    node.detector.detections = [
        RawDetection(cx=320, cy=240, depth_m=2.0, class_name='red', confidence=0.9)]
    node.tf_buffer = FailingBuffer()
    feed_all(node)
    assert node.pub.msgs == []


def test_make_marker_fields(node):
    from geometry_msgs.msg import Point
    m = node._make_marker(7, node.get_clock().now().to_msg(), Point(x=1.0, y=2.0, z=3.0), 'red')
    assert m.id == 7
    assert m.ns == 'blocks'
    assert (m.scale.x, m.scale.y, m.scale.z) == (0.1, 0.1, 0.1)
    assert m.pose.orientation.w == 1.0
    assert (m.pose.position.x, m.pose.position.y, m.pose.position.z) == (1.0, 2.0, 3.0)
    assert (m.color.r, m.color.g, m.color.b, m.color.a) == pytest.approx((1.0, 0.0, 0.0, 1.0))
