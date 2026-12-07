#!/bin/bash
# Shared settings for scripts/ci/*.sh. Source, don't execute.

if [ -z "${VEXU_HOME}" ]; then
    echo "Failure: repository path variable VEXU_HOME is unset."
    exit 1
fi

CI_RESULTS="${CI_RESULTS:-$VEXU_HOME/ci_results}"
mkdir -p "$CI_RESULTS"

# Same skip list as scripts/build.sh (packages without CI-buildable deps).
CI_SKIP_PACKAGES=(
    behaviortree_cpp
    behaviortree_ros2
    btcpp_ros2_interfaces
    btcpp_ros2_samples
    rplidar_ros
    ghost_swerve
    plotjuggler
    plotjuggler_ros
    librealsense2
    # Firmware SDKs: built by scripts/build/sensor_host.sh, not colcon.
    pico_sdk
    picotool
)

# Packages built but not tested in CI (ghost_sim needs a running Gazebo).
CI_SKIP_TEST_PACKAGES=(
    ghost_sim
)

source_ros() {
    set +u
    # shellcheck source=/dev/null
    source /opt/ros/humble/setup.bash
    if [ -f "$VEXU_HOME/install/setup.bash" ]; then
        # shellcheck source=/dev/null
        source "$VEXU_HOME/install/setup.bash"
    fi
}

write_status() {
    # write_status <name> <pass|fail|skip> [detail]
    printf '%s\n%s\n' "$2" "${3:-}" > "$CI_RESULTS/$1.status"
}
