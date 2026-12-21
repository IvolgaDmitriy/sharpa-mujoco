#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/.."
usage() {
  echo 'Usage: ./docker/run.sh [fixed|mobile] [right|left] [--no-viewer]'
  echo 'Defaults: fixed right, with the MuJoCo window open.'
}

mode=
side=
emulator_args=()
for arg in "$@"; do
  case "$arg" in
    -h|--help) usage; exit 0 ;;
    --no-viewer) emulator_args=(--no-viewer) ;;
    fixed|mobile)
      [[ -z $mode ]] || { usage >&2; exit 2; }
      mode=$arg ;;
    right|left)
      [[ -z $side ]] || { usage >&2; exit 2; }
      side=$arg ;;
    *) echo "Unknown argument: $arg" >&2; usage >&2; exit 2 ;;
  esac
done
mode=${mode:-fixed}
side=${side:-right}

options=()
if (( ${#emulator_args[@]} == 0 )); then
  auth=${XAUTHORITY:-$HOME/.Xauthority}
  if [[ -z ${DISPLAY:-} || ! -f $auth || ! -r $auth ]]; then
    echo 'MuJoCo needs DISPLAY and a readable Xauthority file. Use --no-viewer or make run-headless without a display.' >&2
    exit 1
  fi
  options+=(--hostname "$(hostname)" -e DISPLAY -e XAUTHORITY=/tmp/xauth
    -v "$auth:/tmp/xauth:ro" -v /tmp/.X11-unix:/tmp/.X11-unix:ro)
fi
exec docker run --rm --name "w01-$side" --network none --init \
  --user "$(id -u):$(id -g)" -e HOME=/tmp "${options[@]}" \
  -v "$PWD/src/sharpa_mujoco/config:/config:ro" sharpa-mujoco:jazzy \
  /ws/install/sharpa_mujoco/lib/sharpa_mujoco/emulator "${emulator_args[@]}" --ros-args \
  --params-file "/config/$mode.yaml" -p "side:=$side"
