#!/usr/bin/env bash
# Optional, inside the image with the official SDK mounted read-only.
set -eo pipefail
sdk=/opt/sharpa-wave-sdk
g++ -std=c++17 -I"$sdk/include" -Isrc/sharpa_mujoco/include src/sharpa_mujoco/test/native_sdk.cpp \
  -L"$sdk/lib" -lsharpa-wave-sdk -o /tmp/sdk-link-test
/ws/install/sharpa_mujoco/lib/sharpa_mujoco/emulator --no-viewer &
pid=$!
trap 'kill -INT "$pid" 2>/dev/null || true; wait "$pid" || true' EXIT
PYTHONPATH="$sdk/sample/ROS:$PYTHONPATH" python3 src/sharpa_mujoco/test/ros_check.py --sdk
