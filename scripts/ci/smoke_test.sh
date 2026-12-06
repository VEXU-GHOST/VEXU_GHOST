#!/bin/bash
# CI smoke test: runs ghost_util's test_smoke after scripts/ci/build_ros.sh.
# The full test suite is not run yet; this only proves tests build and execute.
set -o pipefail
source "$(dirname "$0")/common.sh"
source_ros
cd "$VEXU_HOME"

colcon test --packages-select ghost_util --ctest-args -R '^test_smoke$' \
    --event-handlers console_direct+ 2>&1 | tee "$CI_RESULTS/smoke.log"
colcon test-result --test-result-base build/ghost_util --verbose
