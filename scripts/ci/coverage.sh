#!/bin/bash
# Summarizes line coverage of first-party code after test_ros.sh (needs CI_COVERAGE=1 build).
# Never fails the job.
source "$(dirname "$0")/common.sh"
cd "$VEXU_HOME"

if ! command -v gcovr >/dev/null 2>&1; then
    write_status coverage skip "gcovr not installed"
    exit 0
fi

gcovr --root "$VEXU_HOME" \
    --object-directory "$VEXU_HOME/build" \
    --filter '0[1-9]_[A-Za-z]+/' --filter '1[01]_[A-Za-z]+/' \
    --exclude '.*/test/.*' --exclude '09_External/.*' --exclude '.*/src/shared/.*' \
    --exclude '(.+/)?build/.*' --exclude '(.+/)?install/.*' \
    --gcov-ignore-errors=all --gcov-ignore-parse-errors=all \
    --print-summary \
    --json-summary "$CI_RESULTS/coverage.json" \
    --xml "$CI_RESULTS/coverage.xml" \
    --txt "$CI_RESULTS/coverage.txt" 2>&1 | tail -5 \
    && write_status coverage pass || write_status coverage skip "gcovr failed"
exit 0
