#!/usr/bin/env bash
# Install prebuilt Ghost .deb dependencies (CasADi, IPOPT, BT.CPP, etc.).
# Root-friendly copy of scripts/setup_submodules.sh without sudo/git submodule.

set -euo pipefail

PKGS=(
  matplotlibcpp
  mumps
  ipopt
  casadi
  rplidar
  btcpp
  btros2
  btros2-interfaces
)

arch=$(dpkg --print-architecture)
if [[ "$arch" != "amd64" && "$arch" != "arm64" ]]; then
  echo "Failure: Unsupported architecture: $arch. ghost_dependencies provides amd64/arm64 only."
  exit 1
fi

cd "${VEXU_HOME:?VEXU_HOME must be set}"

# Dockerfile build sets VEXU_SKIP_APT=1: the base image already installed these and the lists are fresh.
# Manual re-runs via vexu-install-ghost-debs.sh still need this.
if [ -z "${VEXU_SKIP_APT:-}" ]; then
  apt-get update
  apt-get install -y --no-install-recommends libgfortran5 liblapack-dev pkg-config swig wget ca-certificates
fi

# Download all Ghost .debs in parallel into a temp dir (keeps /vexu bind mount clean)
# and install them in a single apt-get pass so dependencies resolve once.
# TODO: publish ghost_dependencies as a real apt repo (signed Release + GPG key)
# so this becomes `apt-get install ghost-<pkg>` — drops the wget/apt dance and
# gives us versioning, signature verification, and automatic dependency resolution.
tmp=$(mktemp -d)
trap 'rm -rf "$tmp"' EXIT

echo "Downloading Ghost .deb packages for ${arch}..."
printf '%s\n' "${PKGS[@]}" | xargs -P 8 -I{} \
  wget -q "https://github.com/VEXU-GHOST/ghost_dependencies/raw/main/deb/ghost-{}-${arch}.deb" \
    -O "$tmp/ghost-{}-${arch}.deb"

# Ensure the _apt user can read the local .debs without warnings.
chmod 755 "$tmp"
chmod 644 "$tmp"/*.deb

echo "Installing Ghost .deb packages..."
apt-get install -y --no-install-recommends --reinstall "$tmp"/ghost-*-"${arch}".deb

# Do not delete /var/lib/apt/lists/* here: rosdep runs apt-get install next and needs the index.
if [ -z "${VEXU_SKIP_APT:-}" ]; then
  apt-get clean
fi
