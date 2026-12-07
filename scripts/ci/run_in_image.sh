#!/bin/bash
# Runs a command inside the CI image with the repo mounted at /vexu:
#   scripts/ci/run_in_image.sh <image> <command...>
# Used by .github/workflows/ci.yml; also handy to reproduce CI locally.
set -e
IMAGE="$1"
shift
REPO="$(cd "$(dirname "$0")/../.." && pwd)"
mkdir -p "$REPO/.ccache"
docker run --rm \
    -v "$REPO:/vexu" -w /vexu \
    -v "$REPO/.ccache:/root/.ccache" \
    -e VEXU_HOME=/vexu -e CI=true \
    -e CI_COVERAGE="${CI_COVERAGE:-0}" \
    -e CCACHE_DIR=/root/.ccache -e CCACHE_MAXSIZE=2G \
    --entrypoint bash "$IMAGE" -c 'git config --global --add safe.directory /vexu && '"$*"
