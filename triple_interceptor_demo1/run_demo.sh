#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
BUILD_DIR="${SCRIPT_DIR}/build"
WORLD_FILE="${SCRIPT_DIR}/worlds/triple_interceptor.world"

"${SCRIPT_DIR}/build.sh"

export GAZEBO_PLUGIN_PATH="${BUILD_DIR}:${GAZEBO_PLUGIN_PATH:-}"
export GAZEBO_MODEL_PATH="${SCRIPT_DIR}/models:${GAZEBO_MODEL_PATH:-}"

gazebo "${WORLD_FILE}" --verbose "$@"
