"""Foxglove Bridge with access to this MVP's AprilTag GLBs only."""

import re
from pathlib import Path

from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    mesh_dir = Path(__file__).resolve().parent / "april-tags-cad"
    if not mesh_dir.is_dir():
        raise FileNotFoundError(f"Tag mesh directory is missing: {mesh_dir}")
    # The stock bridge permits package:// assets only. Permit precisely this
    # file:// assets in this directory with an ID-based GLB filename only.
    allowed_asset = "^" + re.escape(mesh_dir.as_uri()) + r"/[-\w]+_ID_[0-9]+\.glb$"
    return LaunchDescription([
        Node(
            package="foxglove_bridge",
            executable="foxglove_bridge",
            name="foxglove_bridge",
            output="screen",
            parameters=[{"asset_uri_allowlist": [allowed_asset]}],
        ),
    ])
