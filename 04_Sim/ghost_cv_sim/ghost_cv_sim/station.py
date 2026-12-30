"""Driver station behind the web page: robot and piece poses out, driver commands in."""
import json
import os
import time

from gazebo_msgs.msg import ModelStates
from geometry_msgs.msg import Twist
from rclpy.serialization import deserialize_message
from std_msgs.msg import Float64, String
from std_srvs.srv import Empty


class DriverStation:
    def __init__(self, node, view_file):
        with open(view_file) as f:
            self.view = json.load(f)
        self.mesh_dir = os.path.dirname(view_file)
        self.meshes = {m["mesh"] for m in self.view["static"]}
        self.meshes |= {m["mesh"] for parts in self.view["types"].values() for m in parts}
        self.state = {"models": {}, "lift": 0.0, "held": ""}
        self._last = 0.0
        self._cmd = node.create_publisher(Twist, "/cv_sim/cmd_vel", 5)
        self._lift = node.create_publisher(Float64, "/cv_sim/lift", 5)
        self._claw = node.create_publisher(String, "/cv_sim/claw", 5)
        self._reset = node.create_client(Empty, "/reset_world")
        # raw=True: only decode the messages that are actually used.
        node.create_subscription(ModelStates, "/cv_sim/model_states", self._on_models, 1, raw=True)
        node.create_subscription(String, "/cv_sim/robot_state", self._on_robot, 5)

    def _on_models(self, data):
        if time.monotonic() - self._last < 1 / 32:
            return
        self._last = time.monotonic()
        msg = deserialize_message(data, ModelStates)
        models = {k: v for k, v in self.state["models"].items() if k == "robot"}
        for name, p in zip(msg.name, msg.pose):
            if name.startswith(("piece_", "cvobj_")):
                q = p.orientation
                models[name] = [round(v, 4) for v in (p.position.x, p.position.y, p.position.z,
                                                      q.x, q.y, q.z, q.w)]
        self.state = dict(self.state, models=models)

    def _on_robot(self, msg):
        update = json.loads(msg.data)
        models = dict(self.state["models"], robot=update.pop("robot"))
        self.state = dict(self.state, models=models, **update)

    def control(self, body):
        """Handle one command from the page. Called from the web server thread."""
        def number(key, limit):
            return max(-limit, min(limit, float(body.get(key, 0.0))))

        if body.get("reset"):
            self._reset.call_async(Empty.Request())
            return
        if body.get("claw") in ("toggle", "flip"):
            self._claw.publish(String(data=body["claw"]))
            return
        twist = Twist()
        twist.linear.x = number("v", self.view["top_speed"])
        twist.angular.z = number("w", 2 * self.view["top_speed"] / self.view["track_width"])
        self._cmd.publish(twist)
        self._lift.publish(Float64(data=number("lift", 1.0)))
