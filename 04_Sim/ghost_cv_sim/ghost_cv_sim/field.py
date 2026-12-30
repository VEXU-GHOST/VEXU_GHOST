"""Assembles the world from the V5RC Override field in the ghost_visualization_assets submodule.

The upstream model is SDF 1.9 for Gazebo Fortress. This sim runs Gazebo Classic, so the
meshes and wall collisions are copied into our own world. No ROS imports.
"""
import json
import os
import xml.etree.ElementTree as ET

from ghost_cv_sim import pieces, robot

ASSETS = os.path.join("09_External", "ghost_visualization_assets",
                      "gazebo_elements_vexu", "Gazebo_FT_World_Elements")
PLACEHOLDER = "<!-- FIELD -->"


def assets_dir(vexu_home):
    return os.path.join(vexu_home, ASSETS)


def check_assets(assets):
    meshes = [os.path.join(assets, "meshes", "colored", "material_%d.stl" % n) for n in range(1, 16)]
    for path in meshes:
        # A Git LFS pointer is a tiny text file; Gazebo would silently draw nothing.
        if not os.path.isfile(path) or os.path.getsize(path) < 1024:
            raise FileNotFoundError(
                "Field mesh %s is missing or is a Git LFS pointer. On your host: install git-lfs, "
                "then git submodule update --init 09_External/ghost_visualization_assets" % path)


def build_world(template, assets, physics, out_dir, robot_cfg=None, plugin_path=""):
    """Return (world SDF text, generated field data) with the field in place of PLACEHOLDER.

    With robot_cfg the drivable robot replaces the free-flying camera, and view.json (what the
    browser draws) is written to out_dir.
    """
    if PLACEHOLDER not in template:
        raise ValueError("world template has no %s marker" % PLACEHOLDER)
    check_assets(assets)
    data = pieces.generate(assets, out_dir, physics)
    # Floor and perimeter wall collisions come straight from the assets repo.
    walls = ET.parse(os.path.join(assets, "models", "field_collisions", "model.sdf")).getroot()
    wall_xml = "".join(ET.tostring(c, encoding="unicode") for c in walls.iter("collision"))
    field = ('<model name="field"><static>true</static><link name="link">%s%s%s</link></model>'
             % (data["scenery"], wall_xml, data["collisions"]))
    world = template.replace(PLACEHOLDER, field + data["pieces"])
    if robot_cfg:
        head, rest = world.split("<!-- FREECAM -->")
        world = head + rest.split("<!-- /FREECAM -->")[1]
        world = world.replace("<!-- ROBOT -->", robot.robot_sdf(robot_cfg, data["sockets"], plugin_path))
        view = dict(data["view"], robot=robot.parts(robot_cfg),
                    pieces={o["model"]: o["type"] for o in data["objects"] if "model" in o},
                    wheel_radius=robot_cfg["wheel_radius"], track_width=robot_cfg["track_width"],
                    top_speed=robot_cfg["top_speed"], max_turn=5.0)
        with open(os.path.join(out_dir, "view.json"), "w") as out:
            json.dump(view, out)
    return world, data
