#!/bin/bash
# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 Amer Ghazal

# Builds the example node. The Overlume library must be installed, or point overlume_DIR at a
# staged prefix: OVERLUME_DIR=<prefix>/lib/cmake/overlume ros/colcon_build.sh

set -e

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

set +u
source /opt/ros/humble/setup.bash
set -u
# colcon snapshots its whole environment into ros/build and ros/log; the build needs neither token.
unset MAPBOX_TOKEN CESIUM_ION_TOKEN
# A user-level pytest plugin that does not match the system pytest breaks ament's pytest probe.
export PYTEST_ADDOPTS="${PYTEST_ADDOPTS:--p no:anyio}"

cd "${SCRIPT_DIR}"
colcon build \
    --symlink-install \
    --event-handlers console_direct+ \
    --cmake-args \
        -DCMAKE_BUILD_TYPE="${CMAKE_BUILD_TYPE:-Release}" \
        ${OVERLUME_DIR:+-Doverlume_DIR="${OVERLUME_DIR}"} \
        "$@"
