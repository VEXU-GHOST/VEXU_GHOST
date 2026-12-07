#!/bin/bash
# Builds the ROS workspace. Set CI_COVERAGE=1 to add gcov instrumentation.
set -o pipefail
source "$(dirname "$0")/common.sh"
source_ros

cd "$VEXU_HOME"
export PATH="/usr/lib/ccache:$PATH"

cmake_args=(-DCMAKE_EXPORT_COMPILE_COMMANDS=ON)
if [ "${CI_COVERAGE:-0}" == "1" ]; then
    cmake_args+=(
        "-DCMAKE_C_FLAGS=--coverage"
        "-DCMAKE_CXX_FLAGS=--coverage"
        "-DCMAKE_EXE_LINKER_FLAGS=--coverage"
        "-DCMAKE_SHARED_LINKER_FLAGS=--coverage"
    )
fi

echo "--- Building ROS workspace ---"
if colcon build --symlink-install \
    --packages-skip "${CI_SKIP_PACKAGES[@]}" \
    --event-handlers console_cohesion+ \
    --cmake-args "${cmake_args[@]}" 2>&1 | tee "$CI_RESULTS/build.log"; then
    write_status build pass
else
    write_status build fail "colcon build failed; see the build log artifact"
    exit 1
fi
