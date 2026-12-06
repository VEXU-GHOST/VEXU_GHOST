import os
from pathlib import Path

from cv_perception.cv_common import (
    default_model_path, image_msg_to_bgr8, image_msg_to_depth_u16,
    median_depth_m, pixel_to_xyz, RawDetection, YoloDetector,
)
import numpy as np
import pytest
from sensor_msgs.msg import Image

PKG_DIR = Path(__file__).resolve().parents[1]
REPO_ROOT = PKG_DIR.parents[1]


def make_color_msg(pixels, encoding, pad_bytes=0):
    h, w, _ = pixels.shape
    step = w * 3 + pad_bytes
    buf = np.full((h, step), 0xEE, dtype=np.uint8)
    buf[:, : w * 3] = pixels.reshape(h, w * 3)
    msg = Image()
    msg.height, msg.width, msg.step = h, w, step
    msg.encoding = encoding
    msg.data = buf.tobytes()
    return msg


def make_depth_msg(depth_mm, encoding='16UC1', pad_vals=0):
    h, w = depth_mm.shape
    buf = np.full((h, w + pad_vals), 0xBEEF, dtype=np.uint16)
    buf[:, :w] = depth_mm
    msg = Image()
    msg.height, msg.width = h, w
    msg.step = (w + pad_vals) * 2
    msg.encoding = encoding
    msg.data = buf.tobytes()
    return msg


@pytest.fixture
def pixels():
    rng = np.random.default_rng(1234)
    return rng.integers(0, 256, size=(4, 5, 3), dtype=np.uint8)


def test_bgr8_passthrough(pixels):
    out = image_msg_to_bgr8(make_color_msg(pixels, 'bgr8'))
    assert out.shape == (4, 5, 3)
    assert out.dtype == np.uint8
    np.testing.assert_array_equal(out, pixels)


def test_rgb8_swaps_channels(pixels):
    out = image_msg_to_bgr8(make_color_msg(pixels, 'rgb8'))
    np.testing.assert_array_equal(out, pixels[:, :, ::-1])
    assert out.flags['C_CONTIGUOUS']


def test_color_row_padding_is_dropped(pixels):
    out = image_msg_to_bgr8(make_color_msg(pixels, 'bgr8', pad_bytes=7))
    np.testing.assert_array_equal(out, pixels)


@pytest.mark.parametrize('encoding', ['bgra8', 'mono8', ''])
def test_unsupported_color_encoding_raises(pixels, encoding):
    msg = make_color_msg(pixels, encoding)
    with pytest.raises(ValueError):
        image_msg_to_bgr8(msg)


def test_depth_u16_roundtrip_with_padding():
    depth = np.arange(12, dtype=np.uint16).reshape(3, 4) * 100
    out = image_msg_to_depth_u16(make_depth_msg(depth, pad_vals=3))
    assert out.shape == (3, 4)
    assert out.dtype == np.uint16
    np.testing.assert_array_equal(out, depth)


@pytest.mark.parametrize('encoding', ['32FC1', 'mono16', 'bgr8'])
def test_unsupported_depth_encoding_raises(encoding):
    with pytest.raises(ValueError, match='Unsupported depth encoding'):
        image_msg_to_depth_u16(make_depth_msg(np.zeros((2, 2), np.uint16), encoding))


def test_median_depth_uses_5x5_window_and_converts_to_meters():
    depth = np.full((20, 20), 9000, dtype=np.uint16)
    depth[8:13, 8:13] = 1000
    depth[10, 10] = 1500
    assert median_depth_m(depth, 10, 10) == pytest.approx(1.0)


def test_median_depth_ignores_zero_pixels():
    depth = np.zeros((20, 20), dtype=np.uint16)
    depth[10, 9:12] = [800, 1000, 1200]
    assert median_depth_m(depth, 10, 10) == pytest.approx(1.0)


def test_median_depth_needs_three_valid_pixels():
    depth = np.zeros((20, 20), dtype=np.uint16)
    depth[10, 10] = 1000
    depth[11, 11] = 1000
    assert median_depth_m(depth, 10, 10) is None
    assert median_depth_m(np.zeros((20, 20), np.uint16), 10, 10) is None


def test_median_depth_clips_window_at_image_corner():
    depth = np.full((10, 10), 5000, dtype=np.uint16)
    depth[0:3, 0:3] = 2000
    assert median_depth_m(depth, 0, 0) == pytest.approx(2.0)
    depth = np.full((10, 10), 5000, dtype=np.uint16)
    depth[7:, 7:] = 3000
    assert median_depth_m(depth, 9, 9) == pytest.approx(3.0)


def test_median_depth_window_excludes_far_pixels():
    depth = np.full((20, 20), 1000, dtype=np.uint16)
    depth[:, 13:] = 0
    depth[:, :8] = 0
    depth[10, 13] = 7000
    assert median_depth_m(depth, 10, 10) == pytest.approx(1.0)


def test_pixel_to_xyz_principal_point_is_on_axis():
    assert pixel_to_xyz(320, 240, 2.0, 600.0, 600.0, 320.0, 240.0) == (0.0, 0.0, 2.0)


def test_pixel_to_xyz_pinhole_math():
    x, y, z = pixel_to_xyz(420, 140, 1.5, 500.0, 250.0, 320.0, 240.0)
    assert x == pytest.approx(100 * 1.5 / 500.0)
    assert y == pytest.approx(-100 * 1.5 / 250.0)
    assert z == pytest.approx(1.5)


def test_pixel_to_xyz_scales_linearly_with_depth():
    p1 = np.array(pixel_to_xyz(100, 400, 1.0, 610.0, 605.0, 318.5, 241.2))
    p3 = np.array(pixel_to_xyz(100, 400, 3.0, 610.0, 605.0, 318.5, 241.2))
    np.testing.assert_allclose(p3, 3.0 * p1)


@pytest.mark.parametrize('name,expected', [('red', True), ('blue', False), ('Red', False)])
def test_raw_detection_is_red(name, expected):
    det = RawDetection(cx=1, cy=2, depth_m=0.5, class_name=name, confidence=0.9)
    assert det.is_red is expected


def test_default_model_path_uses_vexu_home(monkeypatch):
    monkeypatch.setenv('VEXU_HOME', '/opt/vexu')
    assert default_model_path() == '/opt/vexu/11_Robots/push_back_cv/models/6-12-26.pt'


def test_default_model_path_falls_back_to_home(monkeypatch):
    monkeypatch.delenv('VEXU_HOME', raising=False)
    monkeypatch.setenv('HOME', '/home/tester')
    assert default_model_path() == os.path.join(
        '/home/tester', 'VEXU_GHOST', '11_Robots', 'push_back_cv', 'models', '6-12-26.pt')


def test_default_model_is_shipped_in_repo(monkeypatch):
    monkeypatch.setenv('VEXU_HOME', str(REPO_ROOT))
    assert os.path.isfile(default_model_path())


def test_yolo_detector_missing_model_raises(tmp_path):
    with pytest.raises(FileNotFoundError, match='Model not found'):
        YoloDetector(str(tmp_path / 'missing.pt'), 'cpu', 0.5)
