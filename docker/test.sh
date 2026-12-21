#!/usr/bin/env bash
# Run inside the built image with --network none.
set -eo pipefail
cd /ws
bin=/ws/install/sharpa_mujoco/lib/sharpa_mujoco
config=/ws/install/sharpa_mujoco/share/sharpa_mujoco/config
./build/sharpa_mujoco/scenarios
stop_server() {
  if [[ -n "${pid:-}" ]]; then
    kill -INT "$pid" 2>/dev/null || true
    wait "$pid" || true
    pid=
  fi
}
trap stop_server EXIT
"$bin/emulator" --no-viewer --ros-args --params-file "$config/fixed.yaml" &
pid=$!
python3 src/sharpa_mujoco/test/ros_check.py
"$bin/finger_demo"
stop_server
"$bin/emulator" --no-viewer --ros-args --params-file "$config/mobile.yaml" -p side:=left &
pid=$!
"$bin/gesture_demo" --ros-args -p side:=left
stop_server

# Native GLFW window on a disposable, container-local X server.
LIBGL_ALWAYS_SOFTWARE=true xvfb-run -a -s "-screen 0 1600x1080x24" /ws/test-viewer.sh
