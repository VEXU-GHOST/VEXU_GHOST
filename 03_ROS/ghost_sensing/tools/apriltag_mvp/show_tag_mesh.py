#!/usr/bin/env python3
"""Optional Foxglove markers for currently visible Circle21h7 tags."""

import re
from hashlib import sha256
from pathlib import Path
from urllib.parse import quote

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from tf2_msgs.msg import TFMessage
from visualization_msgs.msg import Marker, MarkerArray


def mesh_uri_for_local_foxglove(mesh_path):
    """Use the shared Windows file for Foxglove Desktop; otherwise use Linux."""
    parts = mesh_path.parts
    if len(parts) > 3 and parts[1] == "mnt" and len(parts[2]) == 1 and parts[2].isalpha():
        return f"file:///{parts[2].upper()}:/{quote('/'.join(parts[3:]))}"
    return mesh_path.as_uri()


def rotate_vector(quaternion, vector):
    """Rotate a vector with a unit quaternion in xyzw order."""
    x, y, z, w = quaternion
    vx, vy, vz = vector
    tx, ty, tz = (2 * (y * vz - z * vy),
                  2 * (z * vx - x * vz),
                  2 * (x * vy - y * vx))
    return (vx + w * tx + y * tz - z * ty,
            vy + w * ty + z * tx - x * tz,
            vz + w * tz + x * ty - y * tx)


def multiply_quaternions(left, right):
    """Compose xyzw rotations: apply right, then left."""
    x1, y1, z1, w1 = left
    x2, y2, z2, w2 = right
    return (w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2,
            w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2,
            w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2,
            w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2)


class TagMeshOverlay(Node):
    def __init__(self):
        super().__init__("tag_mesh_overlay")
        self.declare_parameter("family", "Circle21h7")
        self.declare_parameter("mesh_dir", str(Path(__file__).resolve().parent / "april-tags-cad"))
        self.declare_parameter("asset_mode", "desktop")
        self.declare_parameter("tag_size", 0.095)
        self.declare_parameter("mesh_scale", 1.0)
        self.declare_parameter("show_id_labels", True)
        # The supplied VEX GLBs lie in their local YZ plane. These values
        # rotate that plane into the tag XY plane and center the CAD bounds
        # on the detector's tag frame. They affect visualization only.
        self.declare_parameter("cad_offset_xyz", [-0.03135, 0.0, 0.04895])
        self.declare_parameter("cad_rotation_xyzw", [0.0, 0.7071067811865476, 0.0, 0.7071067811865476])

        mesh_dir = Path(self.get_parameter("mesh_dir").value).expanduser().resolve()
        if not mesh_dir.is_dir():
            raise FileNotFoundError(f"Tag mesh directory is missing: {mesh_dir}")
        asset_mode = self.get_parameter("asset_mode").value
        if asset_mode not in ("desktop", "bridge"):
            raise ValueError("asset_mode must be desktop or bridge")
        self.family = self.get_parameter("family").value.removeprefix("tag")
        self.tag_size = float(self.get_parameter("tag_size").value)
        self.mesh_scale = float(self.get_parameter("mesh_scale").value)
        self.show_id_labels = bool(self.get_parameter("show_id_labels").value)
        if self.tag_size <= 0 or self.mesh_scale <= 0:
            raise ValueError("tag_size and mesh_scale must be positive")
        self.meshes = {}
        mesh_checksums = {}
        for path in mesh_dir.glob("*.glb"):
            match = re.search(r"_ID_(\d+)\.glb$", path.name, re.IGNORECASE)
            if match:
                tag_id = int(match.group(1))
                if tag_id in self.meshes:
                    raise ValueError(f"Multiple GLBs found for tag ID {tag_id}")
                self.meshes[tag_id] = (mesh_uri_for_local_foxglove(path)
                                       if asset_mode == "desktop" else path.as_uri())
                digest = sha256(path.read_bytes()).hexdigest()
                if digest in mesh_checksums:
                    self.get_logger().warn(
                        f"CAD for ID {tag_id} is identical to ID {mesh_checksums[digest]}; "
                        "the mesh artwork cannot distinguish these tags"
                    )
                else:
                    mesh_checksums[digest] = tag_id
        self.cad_offset_xyz = self.get_parameter("cad_offset_xyz").value
        self.cad_rotation_xyzw = self.get_parameter("cad_rotation_xyzw").value
        if len(self.cad_offset_xyz) != 3 or len(self.cad_rotation_xyzw) != 4:
            raise ValueError("cad_offset_xyz needs 3 values and cad_rotation_xyzw needs 4")
        self.active_ids = set()

        self.publisher = self.create_publisher(MarkerArray, "/apriltag/mesh_markers", 10)
        self.subscription = self.create_subscription(
            TFMessage, "/tf", self.on_transforms,
            qos_profile_sensor_data,
        )
        self.get_logger().info(f"CAD IDs: {sorted(self.meshes)}; other detected IDs use a plain square")

    def on_transforms(self, msg):
        # apriltag_ros sends all tag transforms from one camera image together.
        # Using those poses directly avoids a marker/TF arrival race in Foxglove.
        prefix = f"tag{self.family}:"
        visible = {}
        for transform in msg.transforms:
            if transform.child_frame_id.startswith(prefix):
                id_text = transform.child_frame_id[len(prefix):]
                if id_text.isdecimal():
                    visible[int(id_text)] = transform
        if not visible:
            return
        markers = []
        header = next(iter(visible.values())).header
        for tag_id in self.active_ids - set(visible):
            marker = Marker()
            marker.header = header
            marker.ns = "apriltag_visible"
            marker.id = tag_id
            marker.action = Marker.DELETE
            markers.append(marker)
            if self.show_id_labels:
                label = Marker()
                label.header = header
                label.ns = "apriltag_id_labels"
                label.id = tag_id
                label.action = Marker.DELETE
                markers.append(label)
        for tag_id, transform in visible.items():
            marker = Marker()
            marker.header = transform.header
            marker.ns = "apriltag_visible"
            marker.id = tag_id
            marker.action = Marker.ADD
            position = transform.transform.translation
            rotation = transform.transform.rotation
            tag_rotation = (rotation.x, rotation.y, rotation.z, rotation.w)
            if tag_id in self.meshes:
                marker.type = Marker.MESH_RESOURCE
                marker.mesh_resource = self.meshes[tag_id]
                marker.mesh_use_embedded_materials = True
                marker.scale.x = marker.scale.y = marker.scale.z = self.mesh_scale
                offset = rotate_vector(tag_rotation, [value * self.mesh_scale for value in self.cad_offset_xyz])
                marker.pose.position.x = position.x + offset[0]
                marker.pose.position.y = position.y + offset[1]
                marker.pose.position.z = position.z + offset[2]
                (marker.pose.orientation.x, marker.pose.orientation.y,
                 marker.pose.orientation.z, marker.pose.orientation.w) = multiply_quaternions(
                     tag_rotation, self.cad_rotation_xyzw)
            else:
                marker.type = Marker.CUBE
                marker.scale.x = marker.scale.y = self.tag_size
                marker.scale.z = 0.002
                marker.color.r, marker.color.g, marker.color.b = 0.2, 0.8, 1.0
                marker.pose.position.x = position.x
                marker.pose.position.y = position.y
                marker.pose.position.z = position.z
                (marker.pose.orientation.x, marker.pose.orientation.y,
                 marker.pose.orientation.z, marker.pose.orientation.w) = tag_rotation
            marker.color.a = 1.0
            marker.lifetime.nanosec = 500_000_000
            markers.append(marker)
            if self.show_id_labels:
                label = Marker()
                label.header = transform.header
                label.ns = "apriltag_id_labels"
                label.id = tag_id
                label.action = Marker.ADD
                label.type = Marker.TEXT_VIEW_FACING
                label.text = f"ID {tag_id}"
                label.pose.position.x = position.x
                label.pose.position.y = position.y - 0.7 * self.tag_size
                label.pose.position.z = position.z
                label.pose.orientation.w = 1.0
                label.scale.z = 0.025
                label.color.r = label.color.g = label.color.b = label.color.a = 1.0
                label.lifetime.nanosec = 500_000_000
                markers.append(label)
        if markers:
            self.publisher.publish(MarkerArray(markers=markers))
        self.active_ids = set(visible)


def main():
    rclpy.init()
    node = TagMeshOverlay()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
