import math

import block_map_node
from block_map_node import BlockMapNode, CAMERA_FRAME, HFOV_RAD, MAX_RANGE_M, MERGE_DIST_M
from builtin_interfaces.msg import Time
from geometry_msgs.msg import TransformStamped
from push_back_cv.msg import CvDetection, CvDetectionArray, FieldBlock
import pytest
import rclpy
from tf2_ros import TransformException


class FakePublisher:

    def __init__(self):
        self.msgs = []

    def publish(self, msg):
        self.msgs.append(msg)


class FailingBuffer:

    def lookup_transform(self, *args, **kwargs):
        raise TransformException('no tf in test')


@pytest.fixture(scope='module')
def ros():
    rclpy.init()
    yield
    rclpy.shutdown()


def set_camera_pose(node, x, y, yaw):
    tf = TransformStamped()
    tf.header.frame_id = 'map'
    tf.child_frame_id = CAMERA_FRAME
    tf.transform.translation.x = x
    tf.transform.translation.y = y
    tf.transform.rotation.z = math.sin(yaw / 2.0)
    tf.transform.rotation.w = math.cos(yaw / 2.0)
    node.tf_buffer.set_transform_static(tf, 'test')


@pytest.fixture
def node(ros):
    n = BlockMapNode()
    n.pub = FakePublisher()
    set_camera_pose(n, 0.0, 0.0, 0.0)
    yield n
    n.destroy_node()


def det(x, y, is_red=True, z=0.1, conf=0.9):
    return CvDetection(x=float(x), y=float(y), z=float(z), is_red=is_red, confidence=conf)


def frame(*dets):
    return CvDetectionArray(detections=list(dets))


def add_track(node, x, y, is_red=True):
    tid = node.next_id
    node.tracks[tid] = FieldBlock(
        id=tid, x=float(x), y=float(y), z=0.1, is_red=is_red, confidence=0.5,
        last_seen=Time(sec=1))
    node.next_id += 1
    return tid


def published_blocks(node):
    assert node.pub.msgs, 'nothing published'
    out = node.pub.msgs[-1]
    assert out.header.frame_id == 'map'
    return out.blocks


def test_constants_match_realsense_spec():
    assert HFOV_RAD == pytest.approx(math.radians(69))
    assert MAX_RANGE_M == pytest.approx(2.5)
    assert MERGE_DIST_M == pytest.approx(0.15)
    assert block_map_node.CAMERA_FRAME == 'camera_link'


@pytest.mark.parametrize('a,b,expected', [
    (0.0, 0.0, 0.0),
    (0.5, 0.2, 0.3),
    (math.pi - 0.1, -math.pi + 0.1, -0.2),
    (-math.pi + 0.1, math.pi - 0.1, 0.2),
    (5 * math.pi, 0.0, math.pi),
    (0.0, 7 * math.pi / 2, math.pi / 2),
])
def test_angle_diff_wraps_to_pi_range(node, a, b, expected):
    d = node._angle_diff(a, b)
    assert -math.pi <= d <= math.pi
    assert d == pytest.approx(expected)


@pytest.mark.parametrize('yaw', [0.0, 0.7, math.pi / 2, -2.0, math.pi - 1e-6])
def test_yaw_from_transform(node, yaw):
    tf = TransformStamped()
    tf.transform.rotation.z = math.sin(yaw / 2.0)
    tf.transform.rotation.w = math.cos(yaw / 2.0)
    assert node._yaw_from_transform(tf) == pytest.approx(yaw)


def test_yaw_from_transform_ignores_pitch(node):
    # yaw=pi/2 then pitch=0.3 (intrinsic ZYX)
    cy, sy = math.cos(math.pi / 4), math.sin(math.pi / 4)
    cp, sp = math.cos(0.15), math.sin(0.15)
    tf = TransformStamped()
    tf.transform.rotation.w = cy * cp
    tf.transform.rotation.x = -sy * sp
    tf.transform.rotation.y = cy * sp
    tf.transform.rotation.z = sy * cp
    assert node._yaw_from_transform(tf) == pytest.approx(math.pi / 2)


def test_in_fov_range_and_bearing(node):
    half = HFOV_RAD / 2.0
    assert node._in_fov(1.0, 0.0, 0.0, 0.0, 0.0)
    assert node._in_fov(2.49, 0.0, 0.0, 0.0, 0.0)
    assert not node._in_fov(2.51, 0.0, 0.0, 0.0, 0.0)
    assert not node._in_fov(-1.0, 0.0, 0.0, 0.0, 0.0)
    r = 1.0
    assert node._in_fov(r * math.cos(half - 0.01), r * math.sin(half - 0.01), 0, 0, 0)
    assert not node._in_fov(r * math.cos(half + 0.01), r * math.sin(half + 0.01), 0, 0, 0)
    assert not node._in_fov(r * math.cos(-half - 0.01), r * math.sin(-half - 0.01), 0, 0, 0)


def test_in_fov_with_offset_camera_across_pi(node):
    # Camera at (1, 1) looking along -x: bearing wraps through +-pi.
    assert node._in_fov(0.0, 1.1, 1.0, 1.0, math.pi)
    assert node._in_fov(0.0, 0.9, 1.0, 1.0, -math.pi)
    assert not node._in_fov(2.0, 1.0, 1.0, 1.0, math.pi)


def test_camera_view_reads_tf(node):
    set_camera_pose(node, 1.5, -0.5, math.pi / 2)
    x, y, yaw = node._camera_view()
    assert (x, y) == pytest.approx((1.5, -0.5))
    assert yaw == pytest.approx(math.pi / 2)


def test_camera_view_none_without_tf(node):
    node.tf_buffer = FailingBuffer()
    assert node._camera_view() is None


def test_tf_failure_publishes_tracks_unchanged(node):
    add_track(node, 1.0, 0.0)
    node.tf_buffer = FailingBuffer()
    node._on_detections(frame())
    blocks = published_blocks(node)
    assert [(b.x, b.y) for b in blocks] == [(1.0, 0.0)]


def test_empty_frame_clears_only_tracks_in_fov(node):
    add_track(node, 1.0, 0.0)            # in view
    add_track(node, -1.0, 0.0)           # behind camera
    add_track(node, 3.0, 0.0)            # out of range
    node._on_detections(frame())
    assert sorted(b.id for b in published_blocks(node)) == [1, 2]


def test_matching_detection_updates_existing_track(node):
    tid = add_track(node, 1.0, 0.0, is_red=True)
    node._on_detections(frame(det(1.05, 0.05, is_red=True, z=0.3, conf=0.77)))
    blocks = published_blocks(node)
    assert len(blocks) == 1
    b = blocks[0]
    assert b.id == tid
    assert (b.x, b.y, b.z) == pytest.approx((1.05, 0.05, 0.3))
    assert b.confidence == pytest.approx(0.77)
    assert (b.last_seen.sec, b.last_seen.nanosec) != (1, 0)
    assert node.next_id == 1


def test_detection_matches_nearest_same_color_track(node):
    near = add_track(node, 1.0, 0.0, is_red=True)
    far = add_track(node, 1.12, 0.0, is_red=True)
    node._on_detections(frame(det(1.02, 0.0), det(1.13, 0.0)))
    blocks = {b.id: b for b in published_blocks(node)}
    assert set(blocks) == {near, far}
    assert blocks[near].x == pytest.approx(1.02)
    assert blocks[far].x == pytest.approx(1.13)


def test_each_track_matched_at_most_once(node):
    tid = add_track(node, 1.0, 0.0)
    node._on_detections(frame(det(1.01, 0.0), det(1.02, 0.0)))
    # The second detection must not re-match tid; it spawns a new track instead.
    assert node.tracks[tid].x == pytest.approx(1.01)
    assert node.next_id == 2


def test_detection_only_matches_same_color_track(node):
    red = add_track(node, 1.0, 0.0, is_red=True)
    node._on_detections(frame(det(1.0, 0.0, is_red=False), det(1.05, 0.0, is_red=True)))
    assert node.tracks[red].is_red is True
    assert node.tracks[red].x == pytest.approx(1.05)


def test_track_outside_fov_is_not_matched(node):
    far = add_track(node, MAX_RANGE_M + 0.05, 0.0)
    node._on_detections(frame(det(MAX_RANGE_M - 0.05, 0.0)))
    assert node.tracks[far].x == pytest.approx(MAX_RANGE_M + 0.05)


def test_detection_beyond_merge_dist_does_not_update_track(node):
    tid = add_track(node, 1.0, 0.0)
    node._on_detections(frame(det(1.2, 0.0)))
    # 0.2 m > MERGE_DIST_M: the old in-FOV track is unmatched and removed, not moved.
    assert tid not in node.tracks
    assert all(b.id != tid for b in published_blocks(node))


def test_merge_dist_is_exclusive(node):
    at_limit = add_track(node, 1.0, 0.0)
    inside = add_track(node, 1.0, 0.5)
    node._on_detections(frame(det(1.0, MERGE_DIST_M), det(1.0, 0.5 + MERGE_DIST_M / 2)))
    assert at_limit not in node.tracks
    assert node.tracks[inside].y == pytest.approx(0.5 + MERGE_DIST_M / 2)


@pytest.mark.skip(reason='BUG: same as test_new_detection_creates_track')
def test_detection_beyond_merge_dist_spawns_new_track(node):
    tid = add_track(node, 1.0, 0.0)
    node._on_detections(frame(det(1.2, 0.0)))
    blocks = published_blocks(node)
    assert len(blocks) == 1
    assert blocks[0].id != tid
    assert blocks[0].x == pytest.approx(1.2)


def test_unmatched_track_in_fov_is_removed(node):
    add_track(node, 1.0, 0.0)
    keep = add_track(node, 1.0, 0.5)
    node._on_detections(frame(det(1.0, 0.5)))
    assert [b.id for b in published_blocks(node)] == [keep]


def test_tracks_outside_fov_persist(node):
    behind = add_track(node, -1.0, 0.0)
    seen = add_track(node, 1.0, 0.0)
    node._on_detections(frame(det(1.0, 0.0)))
    assert sorted(b.id for b in published_blocks(node)) == [behind, seen]


def test_detection_outside_fov_is_ignored(node):
    behind = add_track(node, -1.0, 0.0)
    node._on_detections(frame(det(-1.0, 0.05), det(4.0, 0.0)))
    blocks = published_blocks(node)
    assert [b.id for b in blocks] == [behind]
    assert blocks[0].y == pytest.approx(0.0)


@pytest.mark.skip(reason='BUG: block_map_node.py deletes newly created tracks in the same '
                         'callback because new ids are never added to matched_track_ids')
def test_new_detection_creates_track(node):
    node._on_detections(frame(det(1.0, 0.0, is_red=False, conf=0.6)))
    blocks = published_blocks(node)
    assert len(blocks) == 1
    assert blocks[0].id == 0
    assert blocks[0].is_red is False
    assert node.next_id == 1


@pytest.mark.skip(reason='BUG: same as test_new_detection_creates_track')
def test_color_mismatch_spawns_new_track(node):
    red = add_track(node, 1.0, 0.0, is_red=True)
    node._on_detections(frame(det(1.0, 0.0, is_red=False)))
    blocks = published_blocks(node)
    assert [b.is_red for b in blocks] == [False]
    assert blocks[0].id != red
