#!/bin/bash
# Compiles the RP2040 sensor host firmware (no flashing).
set -o pipefail
source "$(dirname "$0")/common.sh"
cd "$VEXU_HOME"

if bash scripts/build/sensor_host.sh -b 2>&1 | tee "$CI_RESULTS/sensor-host.log"; then
    mkdir -p "$CI_RESULTS/firmware/sensor-host"
    cp 02_V5/ghost_sensor_host/host_firmware/polling_firmware/build/polling_firmware.uf2 \
        "$CI_RESULTS/firmware/sensor-host/"
    write_status sensor-host pass
else
    write_status sensor-host fail "sensor host build failed"
    exit 1
fi
