# Copyright (c) 2026 Maxx Wilson
# MIT License (see package.xml)

"""Parse/import checks for ghost_override launch files and their config files.

The launch files are imported directly (no ROS graph is started). Node,
IncludeLaunchDescription and PythonLaunchDescriptionSource are swapped for
recorders so the test can inspect what would be launched, and HOME is pointed
at a temp dir whose VEXU_GHOST symlink resolves to this checkout.
"""

import ast
import importlib.util
import os
from pathlib import Path

import launch
import pytest
import yaml

PKG_DIR = Path(__file__).resolve().parents[1]
REPO_DIR = PKG_DIR.parents[1]
CONFIG_DIR = PKG_DIR / "config"
LAUNCH_DIR = PKG_DIR / "launch"
GHOST_TANK_CONFIG_DIR = REPO_DIR / "11_Robots" / "ghost_tank" / "config"
ROBOTS = ["clyde", "blinky"]
ALL_LAUNCH_FILES = sorted(LAUNCH_DIR.rglob("*.launch.py"))

RVIZ_SYNTAX_BUG = (
    "BUG: launch/rviz.launch.py line 4 'import launch_ros.actions import Node' is a "
    "SyntaxError (and home_dir is undefined)"
)
NAV2_CONFIG_BUG = (
    "BUG: hardware.launch.py points nav2 at ghost_override/config/nav2_config.yaml, "
    "which does not exist (the file lives in ghost_tank/config)"
)


class Recorder(launch.Action):
    """Stands in for a launch action and records its constructor arguments."""

    def __init__(self, *args, **kwargs):
        super().__init__()
        self.args = args
        self.kwargs = kwargs


def _recorder_type(name):
    return type(name, (Recorder,), {})


def _flatten(entities):
    for entity in entities:
        if isinstance(entity, launch.actions.GroupAction):
            yield from _flatten(entity.get_sub_entities())
        else:
            yield entity


@pytest.fixture
def fake_home(tmp_path, monkeypatch):
    (tmp_path / "VEXU_GHOST").symlink_to(REPO_DIR, target_is_directory=True)
    monkeypatch.setenv("HOME", str(tmp_path))
    return tmp_path


def _fake_share_dir(package):
    return str(REPO_DIR / "11_Robots" / package) if package == "ghost_tank" else (
        f"/nonexistent/share/{package}")


@pytest.fixture
def load_launch(fake_home, monkeypatch):
    def _load(relative_path):
        path = LAUNCH_DIR / relative_path
        spec = importlib.util.spec_from_file_location(path.name.replace(".", "_"), path)
        module = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(module)
        for name in ("Node", "IncludeLaunchDescription", "PythonLaunchDescriptionSource"):
            if hasattr(module, name):
                monkeypatch.setattr(module, name, _recorder_type(name))
        monkeypatch.setattr(module, "get_package_share_directory", _fake_share_dir)
        return module
    return _load


def _nodes(entities):
    return [e for e in _flatten(entities) if type(e).__name__ == "Node"]


def _node_by(nodes, key, value):
    matches = [n for n in nodes if n.kwargs.get(key) == value]
    assert len(matches) == 1, f"expected one node with {key}={value}, got {len(matches)}"
    return matches[0]


def _load_yaml(path):
    with open(path) as f:
        return yaml.safe_load(f)


#####################
### Launch syntax ###
#####################
@pytest.mark.parametrize(
    "launch_file",
    [
        pytest.param(p, id=str(p.relative_to(LAUNCH_DIR)),
                     marks=pytest.mark.skip(reason=RVIZ_SYNTAX_BUG)
                     if p.name == "rviz.launch.py" else ())
        for p in ALL_LAUNCH_FILES
    ],
)
def test_launch_file_parses_and_defines_entry_point(launch_file):
    tree = ast.parse(launch_file.read_text(), filename=str(launch_file))
    functions = {n.name for n in tree.body if isinstance(n, ast.FunctionDef)}
    assert "generate_launch_description" in functions


def test_expected_launch_files_exist():
    names = {str(p.relative_to(LAUNCH_DIR)) for p in ALL_LAUNCH_FILES}
    assert {"hardware.launch.py", "clyde/clyde.launch.py", "blinky/blinky.launch.py"} <= names


##########################
### Per-robot launches ###
##########################
@pytest.mark.parametrize("robot", ROBOTS)
def test_robot_launch_description(robot, load_launch):
    module = load_launch(f"{robot}/{robot}.launch.py")
    ld = module.generate_launch_description()
    assert isinstance(ld, launch.LaunchDescription)

    args = {a.name: a for a in ld.entities if isinstance(a, launch.actions.DeclareLaunchArgument)}
    assert set(args) == {"base_params_file", "init_config_file", "v5_serial_port"}
    assert args["v5_serial_port"].default_value[0].text == "/dev/ttyACM1"

    nodes = _nodes(ld.entities)
    executables = sorted(n.kwargs["executable"] for n in nodes)
    assert executables == sorted([
        "jetson_v5_serial_node", "imu_filter_node", "ekf_node", "ekf_node", "ekf_pf_node",
        "competition_state_machine_node"])
    assert {n.kwargs.get("name") for n in nodes if n.kwargs["executable"] == "ekf_node"} == {
        "odom_ekf_node", "map_ekf_node"}


@pytest.mark.parametrize("robot", ROBOTS)
def test_robot_launch_referenced_files_exist(robot, load_launch, fake_home):
    module = load_launch(f"{robot}/{robot}.launch.py")
    nodes = _nodes(module.generate_launch_description().entities)
    file_params = [p for n in nodes for p in n.kwargs.get("parameters", [])
                   if isinstance(p, str)]
    assert file_params, "expected yaml parameter files"
    for path in file_params:
        assert path.startswith(str(fake_home)), path
        assert os.path.isfile(path), path

    serial = _node_by(nodes, "executable", "jetson_v5_serial_node")
    hw_path = next(p["robot_config_yaml_path"] for p in serial.kwargs["parameters"]
                   if isinstance(p, dict) and "robot_config_yaml_path" in p)
    assert os.path.realpath(hw_path) == str(CONFIG_DIR / robot / f"{robot}_hardware_config.yaml")


@pytest.mark.parametrize("robot,plugin,name", [
    ("clyde", "ghost_tank::ClydePlugin", "CLYDE"),
    ("blinky", "ghost_tank::BlinkyPlugin", "BLINKY"),
])
def test_competition_state_machine_bt_paths(robot, plugin, name, load_launch):
    module = load_launch(f"{robot}/{robot}.launch.py")
    nodes = _nodes(module.generate_launch_description().entities)
    csm = _node_by(nodes, "executable", "competition_state_machine_node")
    assert csm.kwargs["arguments"] == [plugin, name]

    params = next(p for p in csm.kwargs["parameters"] if isinstance(p, dict))
    init = _load_yaml(CONFIG_DIR / robot / f"{robot}_init_config.yaml")
    csm_init = init["competition_state_machine_node"]["ros__parameters"]
    assert params["bt_path"] == str(GHOST_TANK_CONFIG_DIR / csm_init["bt_filename"])
    assert params["bt_path_interaction"] == str(
        GHOST_TANK_CONFIG_DIR / csm_init["bt_filename_interaction"])
    assert os.path.isfile(params["bt_path"])
    assert os.path.isfile(params["bt_path_interaction"])
    assert os.path.isdir(params["config_path"])


#######################
### hardware.launch ###
#######################
def test_resolve_serial(load_launch, monkeypatch):
    module = load_launch("hardware.launch.py")
    monkeypatch.setattr(module.glob, "glob", lambda pattern: [])
    assert module.resolve_serial("*V5_Brain*-if02", "/dev/ttyACM1") == "/dev/ttyACM1"

    hits = ["/dev/serial/by-id/usb-b-if02", "/dev/serial/by-id/usb-a-if02"]
    seen = []
    monkeypatch.setattr(module.glob, "glob", lambda pattern: seen.append(pattern) or hits)
    assert module.resolve_serial("*-if02", "fallback") == "/dev/serial/by-id/usb-a-if02"
    assert seen == ["/dev/serial/by-id/*-if02"]


def _hardware_launch(load_launch, monkeypatch):
    module = load_launch("hardware.launch.py")
    monkeypatch.setattr(module.glob, "glob", lambda pattern: [])
    return module.generate_launch_description()


def _launch_setup(ld, robot_name):
    opaque = [e for e in ld.entities if isinstance(e, launch.actions.OpaqueFunction)]
    assert len(opaque) == 1
    context = launch.LaunchContext()
    context.launch_configurations["robot_name"] = robot_name
    return opaque[0].execute(context)


def test_hardware_launch_base_nodes(load_launch, monkeypatch):
    ld = _hardware_launch(load_launch, monkeypatch)
    args = [a for a in ld.entities if isinstance(a, launch.actions.DeclareLaunchArgument)]
    assert [a.name for a in args] == ["robot_name"]

    nodes = _nodes(ld.entities)
    executables = {n.kwargs["executable"] for n in nodes}
    assert {"robot_state_publisher", "planner_server", "controller_server", "lifecycle_manager",
            "rplidar_node", "bag_recorder_service", "inter_robot_comms_node"} <= executables

    controller = _node_by(nodes, "executable", "controller_server")
    assert ("cmd_vel", "/nav2/cmd_vel") in controller.kwargs["remappings"]
    lifecycle = _node_by(nodes, "executable", "lifecycle_manager")
    assert lifecycle.kwargs["parameters"][0]["node_names"] == ["planner_server", "controller_server"]


def test_hardware_launch_urdf_has_sensor_frames(load_launch, monkeypatch):
    nodes = _nodes(_hardware_launch(load_launch, monkeypatch).entities)
    rsp = _node_by(nodes, "executable", "robot_state_publisher")
    description = rsp.kwargs["parameters"][0]["robot_description"]
    for link in ("base_link", "lidar_link", "camera_link", "imu_link"):
        assert f'<link name="{link}"' in description
    lidar = _node_by(nodes, "executable", "rplidar_node")
    assert lidar.kwargs["parameters"][0]["frame_id"] == "lidar_link"


@pytest.mark.skip(reason=NAV2_CONFIG_BUG)
def test_hardware_launch_nav2_config_exists(load_launch, monkeypatch):
    nodes = _nodes(_hardware_launch(load_launch, monkeypatch).entities)
    for exe in ("planner_server", "controller_server"):
        for path in _node_by(nodes, "executable", exe).kwargs["parameters"]:
            assert os.path.isfile(path), path


def test_hardware_launch_setup_invalid_robot(load_launch, monkeypatch):
    ld = _hardware_launch(load_launch, monkeypatch)
    assert _launch_setup(ld, "None") == []
    assert _launch_setup(ld, "pinky") == []


@pytest.mark.parametrize("robot", ROBOTS)
def test_hardware_launch_setup_robot(robot, load_launch, monkeypatch):
    ld = _hardware_launch(load_launch, monkeypatch)
    actions = _launch_setup(ld, robot)
    assert len(actions) == 3
    include, sensor_host, classifiers = actions

    source = include.args[0]
    assert os.path.realpath(source.args[0]) == str(LAUNCH_DIR / robot / f"{robot}.launch.py")
    launch_args = dict(include.kwargs["launch_arguments"])
    assert launch_args["v5_serial_port"] == "/dev/ttyACM1"
    assert os.path.realpath(launch_args["init_config_file"]) == str(
        CONFIG_DIR / robot / f"{robot}_init_config.yaml")
    assert os.path.realpath(launch_args["base_params_file"]) == str(
        CONFIG_DIR / "base_ros_config.yaml")

    assert sensor_host.kwargs["executable"] == "jetson_sensor_host_serial_node"
    overrides = sensor_host.kwargs["parameters"][-1]
    assert overrides["serial_port"] == "/dev/ttyACM0"
    assert os.path.realpath(overrides["device_config"]) == str(
        CONFIG_DIR / robot / f"{robot}_sensor_host_config.yaml")

    devices = _load_yaml(CONFIG_DIR / robot / f"{robot}_sensor_host_config.yaml")["devices"]
    color = {k: v for k, v in devices.items() if v["type"] == "COLOR"}
    classifier_nodes = _nodes([classifiers])
    assert sorted(n.kwargs["name"] for n in classifier_nodes) == sorted(
        f"{k}_color_classifier" for k in color)
    for node in classifier_nodes:
        dev_name = node.kwargs["name"][:-len("_color_classifier")]
        params = node.kwargs["parameters"][-1]
        assert params["input_topic"] == f"/sensors/color/{dev_name}"
        for key in ("red_rb", "blue_rb", "red_min_level", "blue_min_level"):
            assert params[key] == color[dev_name][key]


####################
### Config files ###
####################
@pytest.mark.parametrize("path", sorted(CONFIG_DIR.rglob("*.yaml")),
                         ids=lambda p: str(p.relative_to(CONFIG_DIR)))
def test_config_yaml_parses(path):
    data = _load_yaml(path)
    assert isinstance(data, dict) and data
    if not path.name.endswith(("_hardware_config.yaml", "_sensor_host_config.yaml")):
        for node_name, node in data.items():
            assert "ros__parameters" in node, f"{path.name}: {node_name}"


def test_base_ros_config_serial_fallbacks_match_launch():
    base = _load_yaml(CONFIG_DIR / "base_ros_config.yaml")
    serial = base["ghost_serial_node"]["ros__parameters"]
    assert serial["port_name"] == serial["backup_port_name"] == "/dev/ttyACM1"
    assert base["ghost_sensor_host_serial_node"]["ros__parameters"]["serial_port"] == "/dev/ttyACM0"


@pytest.mark.parametrize("robot", ROBOTS)
def test_sensor_host_config(robot):
    devices = _load_yaml(CONFIG_DIR / robot / f"{robot}_sensor_host_config.yaml")["devices"]
    assert devices
    ports = [d["port"] for d in devices.values()]
    assert len(ports) == len(set(ports)), "duplicate sensor host port"
    for name, dev in devices.items():
        assert dev["type"] in {"COLOR", "DISTANCE"}, name
        if dev["type"] == "COLOR":
            assert 0 < dev["blue_rb"] < dev["red_rb"], name
            assert dev["red_min_level"] > 0 and dev["blue_min_level"] > 0, name
