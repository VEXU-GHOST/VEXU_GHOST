#!/bin/bash
# CI smoke test: runs ghost_util's test_smoke after scripts/ci/build_ros.sh.
# The full test suite is not run yet; this only proves tests build and execute.
set -o pipefail
source "$(dirname "$0")/common.sh"
source_ros
cd "$VEXU_HOME"

result="build/ghost_util/test_results/ghost_util/test_smoke.gtest.xml"
rm -f "$result"

colcon test --packages-select ghost_util --ctest-args -R '^test_smoke$' \
    --return-code-on-test-failure \
    --event-handlers console_direct+ 2>&1 | tee "$CI_RESULTS/smoke.log" || exit 1

if [ ! -f "$result" ]; then
    echo "Failure: test_smoke did not produce $result"
    exit 1
fi
colcon test-result --test-result-base build/ghost_util --verbose
