#!/bin/bash
# Compiles the V5 PROS firmware for one robot: scripts/ci/firmware_pros.sh <ROBOT>
# Needs ghost_v5_interfaces built (for generate_pros_header) and arm-none-eabi-gcc.
set -o pipefail
source "$(dirname "$0")/common.sh"

ROBOT="${1:?usage: firmware_pros.sh <ROBOT> (a key in robots.yaml, e.g. CLYDE)}"
STATUS="pros-$ROBOT"
cd "$VEXU_HOME"

if ! grep -q "^${ROBOT}:" robots.yaml; then
    write_status "$STATUS" fail "$ROBOT is not listed in robots.yaml"
    exit 1
fi

# generate_pros_header always reads $VEXU_HOME/robots.yaml, so select the robot
# there and restore the file afterwards.
cp robots.yaml "$CI_RESULTS/robots.yaml.bak"
trap 'cp "$CI_RESULTS/robots.yaml.bak" "$VEXU_HOME/robots.yaml"' EXIT
sed -i -E "s/^selected_robot[[:space:]]*:.*/selected_robot: ${ROBOT}/" robots.yaml
if ! grep -qx "selected_robot: ${ROBOT}" robots.yaml; then
    write_status "$STATUS" fail "could not set selected_robot to $ROBOT in robots.yaml"
    exit 1
fi

log="$CI_RESULTS/pros-$ROBOT.log"
{
    bash scripts/build/update_symlinks.sh &&
    build/ghost_v5_interfaces/generate_pros_header robots.yaml &&
    make -C 02_V5/ghost_pros clean &&
    make -C 02_V5/ghost_pros -j"$(nproc)"
} 2>&1 | tee "$log"
rc=$?

if [ $rc -eq 0 ]; then
    mkdir -p "$CI_RESULTS/firmware/pros-$ROBOT"
    cp 02_V5/ghost_pros/bin/*.bin "$CI_RESULTS/firmware/pros-$ROBOT/"
    write_status "$STATUS" pass
else
    write_status "$STATUS" fail "PROS build failed for $ROBOT"
    exit 1
fi
