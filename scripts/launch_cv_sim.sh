#!/bin/bash
# Launch the CV test simulator (Gazebo field + looking-around camera + model scoring).
# Extra args are passed to ros2 launch, e.g.:  ./scripts/launch_cv_sim.sh backend:=color_blob mode:=random
# Live results: http://localhost:8090
if [ -z "${VEXU_IN_DOCKER}" ]; then
	pkill -f gz
fi
source "$VEXU_HOME/install/setup.bash"
if [ -n "${VEXU_IN_DOCKER}" ]; then
	# ROS_LOCALHOST_ONLY would override the profile and its larger image buffer.
	export ROS_LOCALHOST_ONLY=0
	export FASTRTPS_DEFAULT_PROFILES_FILE="$VEXU_HOME/04_Sim/ghost_cv_sim/config/fastdds.xml"
fi
# The noVNC display has no GLX, which the simulated camera needs, so render on a private
# virtual X server in Docker. Pass gui:=true to use the noVNC desktop instead.
render=()
if [ -n "${VEXU_IN_DOCKER}" ] && [[ " $* " != *" gui:=true "* ]] && command -v xvfb-run >/dev/null; then
	render=(xvfb-run -a -s "-screen 0 1280x1024x24")
fi
"${render[@]}" ros2 launch ghost_cv_sim cv_sim.launch.py "$@"
