#!/usr/bin/env python3
"""Print and optionally record camera-relative AprilTag pose measurements."""

import argparse
import csv
import math
import time
from pathlib import Path

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from tf2_msgs.msg import TFMessage
from visualization_msgs.msg import Marker, MarkerArray


FIELDS = (
    "stamp_sec", "stamp_nanosec", "frame_id", "tag_id",
    "x_m", "y_m", "z_m", "range_m",
    "qx", "qy", "qz", "qw",
    "roll_deg", "pitch_deg", "yaw_deg", "face_tilt_deg",
)


def pose_values(transform):
    """Convert one camera-to-tag transform to a measurement row."""
    translation = transform.transform.translation
    rotation = transform.transform.rotation
    x, y, z = translation.x, translation.y, translation.z
    qx, qy, qz, qw = rotation.x, rotation.y, rotation.z, rotation.w
    magnitude = math.sqrt(qx * qx + qy * qy + qz * qz + qw * qw)
    if not math.isfinite(magnitude) or magnitude == 0:
        raise ValueError("Tag transform has an invalid quaternion")
    qx, qy, qz, qw = (value / magnitude for value in (qx, qy, qz, qw))
    distance = math.sqrt(x * x + y * y + z * z)
    if not math.isfinite(distance) or distance == 0:
        raise ValueError("Tag transform has an invalid translation")

    # Roll/pitch/yaw for R = Rz(yaw) * Ry(pitch) * Rx(roll), in the parent frame.
    roll = math.atan2(2 * (qw * qx + qy * qz), 1 - 2 * (qx * qx + qy * qy))
    pitch = math.asin(max(-1.0, min(1.0, 2 * (qw * qy - qz * qx))))
    yaw = math.atan2(2 * (qw * qz + qx * qy), 1 - 2 * (qy * qy + qz * qz))

    # The tag's local Z axis is its plane normal. Abs handles either normal sign.
    normal_x = 2 * (qx * qz + qw * qy)
    normal_y = 2 * (qy * qz - qw * qx)
    normal_z = 1 - 2 * (qx * qx + qy * qy)
    cosine = abs((normal_x * x + normal_y * y + normal_z * z) / distance)
    tilt = math.acos(max(-1.0, min(1.0, cosine)))

    return dict(
        stamp_sec=transform.header.stamp.sec,
        stamp_nanosec=transform.header.stamp.nanosec,
        frame_id=transform.header.frame_id,
        x_m=x, y_m=y, z_m=z, range_m=distance,
        qx=qx, qy=qy, qz=qz, qw=qw,
        roll_deg=math.degrees(roll), pitch_deg=math.degrees(pitch),
        yaw_deg=math.degrees(yaw), face_tilt_deg=math.degrees(tilt),
    )


class PoseRecorder(Node):
    def __init__(self, family, tag_id, csv_path, print_every, publish_labels):
        super().__init__("apriltag_pose_recorder")
        self.prefix = f"tag{family.removeprefix('tag')}:"
        self.tag_id = tag_id
        self.print_every = print_every
        self.last_print = {}
        self.output = None
        self.writer = None
        self.label_publisher = (
            self.create_publisher(MarkerArray, "/apriltag/pose_readout", 10)
            if publish_labels else None
        )
        if csv_path is not None:
            path = Path(csv_path).expanduser()
            path.parent.mkdir(parents=True, exist_ok=True)
            write_header = not path.exists() or path.stat().st_size == 0
            self.output = path.open("a", newline="", encoding="utf-8")
            self.writer = csv.DictWriter(self.output, fieldnames=FIELDS)
            if write_header:
                self.writer.writeheader()
            self.get_logger().info(f"Recording pose samples to {path}")
        self.subscription = self.create_subscription(
            TFMessage, "/tf", self.on_transforms, qos_profile_sensor_data
        )
        self.get_logger().info("Waiting for AprilTag transforms on /tf")

    def on_transforms(self, message):
        labels = []
        for transform in message.transforms:
            frame = transform.child_frame_id
            if not frame.startswith(self.prefix):
                continue
            id_text = frame[len(self.prefix):]
            if not id_text.isdecimal():
                continue
            tag_id = int(id_text)
            if self.tag_id is not None and tag_id != self.tag_id:
                continue
            try:
                row = pose_values(transform)
            except ValueError as error:
                self.get_logger().warn(f"Skipping {frame}: {error}")
                continue
            row["tag_id"] = tag_id
            if self.writer is not None:
                self.writer.writerow(row)
                self.output.flush()
            if self.label_publisher is not None:
                label = Marker()
                label.header = transform.header
                label.ns = "apriltag_pose_readout"
                label.id = tag_id
                label.action = Marker.ADD
                label.type = Marker.TEXT_VIEW_FACING
                label.pose.position.x = row["x_m"]
                label.pose.position.y = row["y_m"] - 0.12
                label.pose.position.z = row["z_m"]
                label.pose.orientation.w = 1.0
                label.scale.z = 0.025
                label.color.r = label.color.g = label.color.a = 1.0
                label.color.b = 0.2
                label.text = (
                    f"ID {tag_id} | range {row['range_m']:.2f} m | tilt {row['face_tilt_deg']:.0f} deg\n"
                    f"x {row['x_m']:+.2f}, y {row['y_m']:+.2f}, z {row['z_m']:+.2f} m\n"
                    f"RPY {row['roll_deg']:.0f}, {row['pitch_deg']:.0f}, {row['yaw_deg']:.0f} deg"
                )
                label.lifetime.nanosec = 500_000_000
                labels.append(label)
            now = time.monotonic()
            if now - self.last_print.get(tag_id, float("-inf")) >= self.print_every:
                self.last_print[tag_id] = now
                if row["frame_id"].endswith("_optical_frame"):
                    direction = (
                        f"{abs(row['x_m']):.2f} m {'right' if row['x_m'] >= 0 else 'left'}, "
                        f"{abs(row['y_m']):.2f} m {'down' if row['y_m'] >= 0 else 'up'}, "
                        f"{row['z_m']:.2f} m forward"
                    )
                else:
                    direction = (
                        f"xyz=({row['x_m']:.2f}, {row['y_m']:.2f}, {row['z_m']:.2f}) m "
                        f"in {row['frame_id']}"
                    )
                self.get_logger().info(
                    f"ID {tag_id}: {direction}; straight-line range {row['range_m']:.2f} m; "
                    f"face tilt {row['face_tilt_deg']:.0f} deg; "
                    f"RPY ({row['roll_deg']:.0f}, {row['pitch_deg']:.0f}, {row['yaw_deg']:.0f}) deg"
                )
        if labels:
            self.label_publisher.publish(MarkerArray(markers=labels))

    def close(self):
        if self.output is not None:
            self.output.close()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--family", default="Circle21h7")
    parser.add_argument("--id", type=int, dest="tag_id", help="Only report this tag ID")
    parser.add_argument("--csv", help="Append every valid pose sample to this CSV file")
    parser.add_argument("--print-every", type=float, default=0.5,
                        help="Minimum seconds between terminal lines per tag (default: 0.5)")
    parser.add_argument("--publish-labels", action="store_true",
                        help="Publish optional Foxglove 3D text on /apriltag/pose_readout")
    args = parser.parse_args()
    if args.tag_id is not None and args.tag_id < 0:
        parser.error("--id must be nonnegative")
    if not math.isfinite(args.print_every) or args.print_every < 0:
        parser.error("--print-every must be finite and nonnegative")

    rclpy.init(args=[])
    node = PoseRecorder(args.family, args.tag_id, args.csv, args.print_every,
                        args.publish_labels)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.close()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
