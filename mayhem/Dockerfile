# syntax=docker/dockerfile:1.7
#
# Commit image for ros2_controllers (ROS 2 rolling controllers, ament/cmake).
#
# STANDALONE form (does not build on the org savantenvs base image): ROS 2 rolling ships binary packages only for
# Ubuntu (REP 2000; Debian is source-only Tier 3), and the controllers need ~40 ROS packages
# (rclcpp, ros2_control, generate_parameter_library, ...) at the exact rolling ABI. So this image
# starts from the official ROS rolling image pinned by digest and replicates the org base contract
# (SPEC §6.1): clang + libFuzzer/ASan/UBSan runtimes, the standalone driver, the build-contract ENV,
# and the identities mayhem 2000 / agent 1000 / sandbox 10000.
#
# Build (from the repo root):
#   DOCKER_BUILDKIT=1 docker build -f mayhem/Dockerfile --build-arg COMMIT=$(git rev-parse HEAD) -t tag .

# ros:rolling-ros-base (Ubuntu 26.04), 2026-12-02.
FROM ros:rolling-ros-base@sha256:302c8389cf66783fd1d00e66ee0a32b69d45a04efcfe25663c6b5f2845b3a7d4

ARG COMMIT
ARG REPO_URL
# SOURCE_DATE_EPOCH stays an ARG (an empty ENV breaks clang). packages.ros.org has no snapshot
# service, so it is recorded as provenance only.
ARG SOURCE_DATE_EPOCH
ARG SANITIZER_FLAGS
ARG COVERAGE_FLAGS=
ARG MAYHEM_JOBS=

ENV DEBIAN_FRONTEND=noninteractive
USER root

# Toolchain (stock clang + its compiler-rt for libFuzzer/ASan/UBSan) + triage tools + every ROS
# package the joint_trajectory_controller build and its tests need (its package.xml depends).
RUN apt-get update && apt-get install -yq --no-install-recommends \
      clang lld llvm libclang-rt-dev \
      gdb file less \
      libexpected-dev \
      ros-rolling-ros2-control-cmake \
      ros-rolling-angles \
      ros-rolling-backward-ros \
      ros-rolling-controller-interface \
      ros-rolling-control-msgs \
      ros-rolling-control-toolbox \
      ros-rolling-generate-parameter-library \
      ros-rolling-hardware-interface \
      ros-rolling-pluginlib \
      ros-rolling-rclcpp \
      ros-rolling-rclcpp-action \
      ros-rolling-rclcpp-lifecycle \
      ros-rolling-realtime-tools \
      ros-rolling-rsl \
      ros-rolling-trajectory-msgs \
      ros-rolling-urdf \
      ros-rolling-ament-cmake-gmock \
      ros-rolling-controller-manager \
      ros-rolling-ros2-control-test-assets \
      ros-rolling-hardware-interface-testing \
 && rm -rf /var/lib/apt/lists/*

# Canonical LLVM run-once driver (non-fuzzer reproducer main), pinned to the clang-21 release.
ADD --checksum=sha256:4c385730c2d961a5d25e1e57b3760fb36a88e7b53e48a8a42994b4d25e097382 \
    https://raw.githubusercontent.com/llvm/llvm-project/llvmorg-21.1.8/compiler-rt/lib/fuzzer/standalone/StandaloneFuzzTargetMain.c \
    /opt/mayhem/StandaloneFuzzTargetMain.c
RUN chmod 0644 /opt/mayhem/StandaloneFuzzTargetMain.c

# The org build contract (same values as ghcr.io/savantenvs/base), the ROS environment that
# /opt/ros/rolling/setup.bash would set (baked so build.sh, test.sh and Mayhem need no entrypoint),
# and a localhost-only ROS graph.
ENV CC=clang CXX=clang++ \
    LIB_FUZZING_ENGINE=-fsanitize=fuzzer \
    STANDALONE_FUZZ_MAIN=/opt/mayhem/StandaloneFuzzTargetMain.c \
    SANITIZER_FLAGS="-fsanitize=address,undefined -fno-sanitize-recover=all -fno-omit-frame-pointer -g" \
    SRC=/mayhem \
    ROS_DISTRO=rolling ROS_VERSION=2 ROS_PYTHON_VERSION=3 \
    AMENT_PREFIX_PATH=/opt/ros/rolling \
    CMAKE_PREFIX_PATH=/opt/ros/rolling/opt/sdformat_vendor:/opt/ros/rolling/opt/gz_math_vendor:/opt/ros/rolling/opt/gz_utils_vendor:/opt/ros/rolling/opt/gz_tools_vendor:/opt/ros/rolling/opt/gz_cmake_vendor \
    GZ_CONFIG_PATH=/opt/ros/rolling/opt/sdformat_vendor/share/gz \
    LD_LIBRARY_PATH=/opt/ros/rolling/opt/sdformat_vendor/lib:/opt/ros/rolling/opt/gz_math_vendor/lib:/opt/ros/rolling/opt/gz_utils_vendor/lib:/opt/ros/rolling/lib/x86_64-linux-gnu:/opt/ros/rolling/opt/gz_tools_vendor/lib:/opt/ros/rolling/opt/gz_cmake_vendor/lib:/opt/ros/rolling/lib \
    PATH=/opt/ros/rolling/opt/gz_tools_vendor/bin:/opt/ros/rolling/bin:/usr/local/sbin:/usr/local/bin:/usr/sbin:/usr/bin:/sbin:/bin \
    PYTHONPATH=/opt/ros/rolling/opt/sdformat_vendor/lib/python:/opt/ros/rolling/opt/gz_math_vendor/lib/python:/opt/ros/rolling/lib/python3.14/site-packages \
    ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST \
    RCUTILS_LOGGING_MIN_SEVERITY=FATAL \
    ROS_HOME=/tmp/.ros \
    ROS_LOG_DIR=/tmp/.ros/log

# Identities (do not change the UIDs). The ROS image ships an `ubuntu` user at 1000: remove it.
RUN (userdel -r ubuntu 2>/dev/null || true) \
 && groupadd -g 10000 sandbox && useradd -u 10000 -g 10000 -M -s /usr/sbin/nologin sandbox \
 && groupadd -g 1000  agent   && useradd -u 1000  -g 1000  -m -s /bin/bash       agent \
 && groupadd -g 2000  mayhem  && useradd -u 2000  -g 2000  -m -s /bin/bash       mayhem \
 && mkdir -p /mayhem /opt/toolchains/ccache \
 && chown -R 2000:2000 /mayhem /opt/toolchains/ccache && chmod 0700 /opt/toolchains/ccache

USER mayhem
WORKDIR /mayhem
COPY --chown=2000:2000 . /mayhem

RUN bash mayhem/build.sh

RUN if [ -f mayhem/test.sh ]; then bash mayhem/test.sh; else echo "no mayhem/test.sh"; fi

LABEL org.opencontainers.image.source="${REPO_URL}" \
      org.opencontainers.image.revision="${COMMIT}" \
      rlenv.tier="commit" \
      rlenv.source_date_epoch="${SOURCE_DATE_EPOCH}" \
      rlenv.user="mayhem"

USER mayhem
WORKDIR /mayhem
