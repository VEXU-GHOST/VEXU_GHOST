#!/usr/bin/env python3
"""Serves the driving page. Its own process, so scoring never delays the controls or camera."""
import json
import time
from collections import OrderedDict

import cv2
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from std_msgs.msg import String

from ghost_cv_sim.metrics import det_to_xyxy
from ghost_cv_sim.ros_utils import image_to_bgr, stamp_to_sec
from ghost_cv_sim.station import DriverStation
from ghost_cv_sim.web_viewer import WebViewer

CYAN = (255, 220, 0)


def _thumbnail(bgr):
    return cv2.resize(bgr, (64, 48), interpolation=cv2.INTER_AREA)


class DriverNode(Node):
    def __init__(self):
        super().__init__("cv_driver")
        p = self.declare_parameter
        p("view_file", "")
        p("drive_page", "")
        p("web_port", 8090)
        p("ignore_classes", [""])     # model labels that are not game objects
        g = lambda n: self.get_parameter(n).value  # noqa: E731
        self._ignore = set(g("ignore_classes"))
        self._images = OrderedDict()
        self._recent = (0.0, [], 0.0, None)     # wall time, boxes, frame stamp, frame thumbnail
        self._viewer = WebViewer(int(g("web_port")), DriverStation(self, g("view_file")), g("drive_page"))
        self.create_subscription(Image, "/cv_sim/camera/image_raw", self._on_image, qos_profile_sensor_data)
        self.create_subscription(String, "/cv/detections", self._on_det, 5)
        self.create_subscription(String, "/cv/eval_stats",
                                 lambda m: self._viewer.update_stats(json.loads(m.data)), 1)
        self.get_logger().info("Drive the robot: http://localhost:%d" % g("web_port"))

    def _on_det(self, msg):
        d = json.loads(msg.data)
        frame = self._images.get(d["stamp"])
        dets = [x for x in d["detections"] if x["class_name"] not in self._ignore]
        self._recent = (time.monotonic(), dets, d["stamp"], None if frame is None else _thumbnail(frame))

    def _on_image(self, msg):
        bgr = image_to_bgr(msg)
        stamp = stamp_to_sec(msg.header.stamp)
        self._images[stamp] = bgr
        while len(self._images) > 30:
            self._images.popitem(last=False)
        img = bgr.copy()
        seen, dets, det_stamp, det_view = self._recent
        # Hide boxes once the view has moved on from the frame they were found in.
        if det_view is not None and time.monotonic() - seen < 1.0 and (
                stamp - det_stamp <= 0.15 or cv2.absdiff(_thumbnail(bgr), det_view).mean() < 4.0):
            for d in dets:
                x1, y1, x2, y2 = (int(round(v)) for v in det_to_xyxy(d))
                cv2.rectangle(img, (x1, y1), (x2, y2), CYAN, 2)
                cv2.putText(img, d["class_name"], (x1, max(12, y1 - 4)), cv2.FONT_HERSHEY_SIMPLEX,
                            0.45, CYAN, 1, cv2.LINE_AA)
        ok, enc = cv2.imencode(".jpg", img, [cv2.IMWRITE_JPEG_QUALITY, 80])
        if ok:
            self._viewer.update_frame(enc.tobytes())


def main(args=None):
    rclpy.init(args=args)
    node = DriverNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
