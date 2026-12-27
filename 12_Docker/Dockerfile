# ROS 2 Humble development image for VEXU_GHOST (Ubuntu 22.04 / Jammy).
# Build from repository root: docker compose build
#
# For native arm64 / NVIDIA Jetson Orin Nano builds:
#   VEXU_PLATFORM=linux/arm64 VEXU_BASE_IMAGE=ros:humble-ros-base-jammy docker compose build
#
# Ghost .deb packages (CasADi, BT.CPP, …) and rosdep system deps are installed here so
# `docker compose run --rm` is self-contained — no in-container init step required.
# Rebuild the image (`docker compose build`) after changing dependency declarations or
# bumping Ghost .debs.
#
# The container runs as root. Files created through the /vexu bind mount are root-owned
# on the host; `sudo rm -rf build install log` or `docker compose exec vexu rm ...` to
# clean. Traded for a much simpler image (no user/sudoers/UID-matching plumbing).

ARG BASE_IMAGE=osrf/ros:humble-desktop-jammy

# First stage: extract just the package.xml manifests using the same base image (avoids
# pulling busybox and Docker Hub 429 rate limits). The final stage's rosdep layer is
# keyed on this stage's output, so edits to non-manifest files don't bust rosdep cache.
FROM ${BASE_IMAGE} AS manifests
RUN --mount=type=bind,target=/src \
    set -e; mkdir -p /manifests; cd /src; \
    find . -type f -name package.xml | while IFS= read -r f; do \
      mkdir -p "/manifests/$(dirname "$f")"; \
      cp "$f" "/manifests/$f"; \
    done

FROM ${BASE_IMAGE}
ARG TARGETARCH
ARG INSTALL_GZ_FORTRESS=auto

ENV DEBIAN_FRONTEND=noninteractive
ENV LANG=C.UTF-8
ENV VEXU_HOME=/vexu
ENV VEXU_IN_DOCKER=1
ENV ROS_DISTRO=humble
ENV GZ_VERSION=fortress
ENV PROS_CLI_VERSION=3.5.6
# Single-container DDS isolation (avoids multicast issues on Docker Desktop / macOS).
# Compose may override.
ENV ROS_LOCALHOST_ONLY=1
ENV LD_LIBRARY_PATH=/usr/local/lib/
ENV GAZEBO_PLUGIN_PATH=/vexu/build/ghost_sim
WORKDIR /vexu

# Base apt toolchain + what install_ghost_debs.sh and rosdep need.
# BuildKit cache mounts keep downloaded .debs and apt lists out of image layers
# while speeding up rebuilds. docker-clean is temporarily disabled during build
# and restored at the end of the rosdep step for runtime parity.
RUN if [ -f /etc/apt/apt.conf.d/docker-clean ]; then \
      mv /etc/apt/apt.conf.d/docker-clean /etc/apt/apt.conf.d/docker-clean.disabled; \
    fi && \
    echo 'Binary::apt::APT::Keep-Downloaded-Packages "true";' > /etc/apt/apt.conf.d/keep-cache

RUN --mount=type=cache,id=apt-cache-${TARGETARCH},target=/var/cache/apt,sharing=locked \
    --mount=type=cache,id=apt-lists-${TARGETARCH},target=/var/lib/apt/lists,sharing=locked \
    apt-get update && apt-get install -y --no-install-recommends \
      git \
      git-lfs \
      curl \
      wget \
      ca-certificates \
      openssh-client \
      ccache \
      cmake \
      build-essential \
      gdb \
      gdbserver \
      valgrind \
      vim \
      less \
      libgoogle-glog-dev \
      libgtest-dev \
      libgfortran5 \
      liblapack-dev \
      pkg-config \
      swig \
      libi2c-dev \
      libi2c0 \
      python3-pip \
      python3-colcon-common-extensions \
      python3-rosdep \
      python3-vcstool \
      apt-rdepends \
      ros-humble-xacro \
      sox \
      libsox-fmt-mp3 \
      qtwayland5 \
      libxkbcommon0 && \
    (rosdep init || true)

# Gazebo Fortress + ROS 2 Humble bridge (ign gazebo/service, ros_gz_sim, ros_gz_bridge).
# Coexists cleanly with Gazebo Classic 11 (ghost_sim). Enabled by default on amd64;
# skipped by default on arm64 (Jetson Orin Nano) unless INSTALL_GZ_FORTRESS=1.
RUN --mount=type=cache,id=apt-cache-${TARGETARCH},target=/var/cache/apt,sharing=locked \
    --mount=type=cache,id=apt-lists-${TARGETARCH},target=/var/lib/apt/lists,sharing=locked \
    if [ "${INSTALL_GZ_FORTRESS}" = "1" ] || [ "${INSTALL_GZ_FORTRESS}" = "true" ] || \
       { [ "${INSTALL_GZ_FORTRESS}" = "auto" ] && [ "${TARGETARCH}" != "arm64" ]; }; then \
      ([ -n "$(ls -A /var/lib/apt/lists 2>/dev/null)" ] || apt-get update) && \
      apt-get install -y --no-install-recommends \
        ignition-fortress \
        ros-humble-ros-gz; \
    fi

# Python tooling in its own layer so pip pin changes don't re-run apt.
# Pin numpy<2 (piper-tts -> onnxruntime otherwise installs numpy 2.x, breaking
# apt-installed cv2/matplotlib/cv_bridge) and sentry-sdk<2 (pros-cli 3.5.6
# imports configure_scope, removed in sentry-sdk 2.x).
RUN --mount=type=cache,id=pip-${TARGETARCH},target=/root/.cache/pip \
    pip3 install --upgrade pip && \
    pip3 install \
      colcon-lint \
      setuptools==61 \
      "numpy<2" \
      "sentry-sdk<2" \
      piper-tts==1.2.0 \
      "pros-cli==${PROS_CLI_VERSION}"

# Ghost-provided .debs (CasADi, IPOPT, BT.CPP, …).
COPY 12_Docker/install_ghost_debs.sh /usr/local/share/vexu/install_ghost_debs.sh
# Strip CR before running: this script is COPY'd from the build context, so a CRLF
# checkout (Windows clone predating .gitattributes' eol=lf) would otherwise fail the
# image build here. The repo tree itself needs no such treatment -- it arrives at
# runtime via the bind mount, not COPY; see scripts/fix_line_endings.sh for that.
RUN --mount=type=cache,id=apt-cache-${TARGETARCH},target=/var/cache/apt,sharing=locked \
    --mount=type=cache,id=apt-lists-${TARGETARCH},target=/var/lib/apt/lists,sharing=locked \
    sed -i 's/\r$//' /usr/local/share/vexu/install_ghost_debs.sh && \
    chmod +x /usr/local/share/vexu/install_ghost_debs.sh && \
    mkdir -p /vexu && \
    ([ -n "$(ls -A /var/lib/apt/lists 2>/dev/null)" ] || apt-get update) && \
    VEXU_HOME=/vexu VEXU_SKIP_APT=1 bash /usr/local/share/vexu/install_ghost_debs.sh

# Resolve rosdep dependencies from the manifests stage via bind mount (keeps /vexu
# clean in the image layer and still keys BuildKit cache on package.xml content).
# Batching resolved apt packages into one apt-get install with --no-install-recommends
# avoids ~18 sequential apt invocations and ~100 MB of unneeded Recommends.
# On arm64 (e.g. Jetson Orin Nano), gazebo_ros/gazebo_plugins don't exist and build.sh
# skips ghost_sim*, so skip Gazebo rosdep keys automatically.
RUN --mount=type=bind,from=manifests,source=/manifests,target=/tmp/manifests \
    --mount=type=cache,id=apt-cache-${TARGETARCH},target=/var/cache/apt,sharing=locked \
    --mount=type=cache,id=apt-lists-${TARGETARCH},target=/var/lib/apt/lists,sharing=locked \
    set -e; \
    apt-get update && rosdep update && \
    SKIP_KEYS="--skip-keys behaviortree_cpp --skip-keys behaviortree_ros2 --skip-keys btcpp_ros2_interfaces --skip-keys btcpp_ros2_samples --skip-keys rplidar_ros --skip-keys librealsense2 --skip-keys realsense2_camera"; \
    if [ "${TARGETARCH}" = "arm64" ]; then \
      SKIP_KEYS="${SKIP_KEYS} --skip-keys gazebo --skip-keys gazebo_dev --skip-keys gazebo_ros --skip-keys gazebo_plugins --skip-keys gazebo_msgs"; \
    fi; \
    pkgs=$(rosdep install --from-paths /tmp/manifests --ignore-src -r -y --simulate ${SKIP_KEYS} \
      | sed -n 's/^ *apt-get install -y //p'); \
    if [ -n "$pkgs" ]; then \
      apt-get install -y --no-install-recommends $pkgs || { \
        echo "WARNING: batched rosdep apt-get install failed; falling back to rosdep install (re-enables Recommends)" >&2; \
        rosdep install --from-paths /tmp/manifests --ignore-src -r -y ${SKIP_KEYS}; \
      }; \
    fi; \
    rm -f /etc/apt/apt.conf.d/keep-cache && \
    if [ -f /etc/apt/apt.conf.d/docker-clean.disabled ]; then \
      mv /etc/apt/apt.conf.d/docker-clean.disabled /etc/apt/apt.conf.d/docker-clean; \
    fi

COPY 12_Docker/entrypoint.sh /usr/local/bin/vexu-entrypoint.sh
# Manual re-run wrapper (bind-mounted repo so edits to install_ghost_debs.sh apply
# without rebuilding the image), bashrc hook for `docker compose exec` shells,
# persistent history file, and system-level git safe.directory (host ~/.gitconfig
# is bind-mounted read-only so `--global` fails).
RUN printf '%s\n' \
    '#!/usr/bin/env bash' \
    'set -eo pipefail' \
    'exec bash /vexu/12_Docker/install_ghost_debs.sh "$@"' \
    > /usr/local/bin/vexu-install-ghost-debs.sh && \
    sed -i 's/\r$//' /usr/local/bin/vexu-entrypoint.sh && \
    chmod +x /usr/local/bin/vexu-entrypoint.sh /usr/local/bin/vexu-install-ghost-debs.sh && \
    echo '[ -f /vexu/12_Docker/bashrc ] && . /vexu/12_Docker/bashrc' >> /etc/bash.bashrc && \
    mkdir -p /commandhistory && touch /commandhistory/.bash_history && \
    git config --system --add safe.directory /vexu

ENTRYPOINT ["/usr/local/bin/vexu-entrypoint.sh"]
CMD ["bash"]
