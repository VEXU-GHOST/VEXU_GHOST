#!/bin/bash
# Runs colcon tests (one retry per failing test), then gates on stable tests only.
# Exit code is non-zero only if a test listed in scripts/ci/stable_tests.txt fails.
set -o pipefail
source "$(dirname "$0")/common.sh"
source_ros

cd "$VEXU_HOME"

echo "--- Running tests ---"
colcon test \
    --packages-skip "${CI_SKIP_PACKAGES[@]}" "${CI_SKIP_TEST_PACKAGES[@]}" \
    --retest-until-pass 2 \
    --event-handlers console_direct+ 2>&1 | tee "$CI_RESULTS/test.log"

colcon test-result --all --verbose > "$CI_RESULTS/test-result.txt" 2>&1 || true

python3 "$VEXU_HOME/scripts/ci/test_gate.py" \
    --build-base "$VEXU_HOME/build" \
    --stable "$VEXU_HOME/scripts/ci/stable_tests.txt" \
    --out "$CI_RESULTS"
