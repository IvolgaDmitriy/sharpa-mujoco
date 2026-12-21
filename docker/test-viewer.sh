#!/usr/bin/env bash
# Called by test.sh inside xvfb-run.
set -euo pipefail
bin=/ws/install/sharpa_mujoco/lib/sharpa_mujoco
log=$(mktemp)
"$bin/emulator" --ros-args -p base_mode:=mobile -p viewer:=true \
  --log-level sharpa_mujoco:=debug >"$log" 2>&1 &
pid=$!
cleanup() {
  kill -INT "$pid" 2>/dev/null || true
  wait "$pid" || true
  cat "$log"
}
trap cleanup EXIT

wait_for() {
  for attempt in {1..100}; do
    if grep -Fq "$1" "$log"; then return; fi
    sleep 0.05
  done
  echo "Timed out waiting for $1" >&2
  return 1
}
wait_for "left=open right=open"
window=$(xdotool search --onlyvisible --name '^MuJoCo : right_sharpa_wave')
xdotool windowfocus --sync "$window"
xdotool key Tab
wait_for "left=closed right=open"
xdotool key shift+Tab
wait_for "left=closed right=closed"
xdotool key Tab
wait_for "left=open right=closed"
xdotool key shift+Tab

xdotool key space
wait_for "Paused at"
xdotool key Right
sleep 0.2
xdotool key space
wait_for "Running at"
python3 src/sharpa_mujoco/test/viewer_rate.py
"$bin/gesture_demo" &
demo=$!
sleep 1.7
xdotool key space
sleep 1
xdotool key space
wait "$demo"
python3 - "$log" <<'PY'
import re
import sys
from pathlib import Path

log = Path(sys.argv[1]).read_text()
times = [float(t) for t in re.findall(r'(?:Paused|Running) at ([0-9.]+) s', log)]
assert len(times) == 4, times
assert abs(times[1] - times[0] - 0.002) < 1e-6, times
assert times[3] == times[2], times
assert log.count('left=open right=open') >= 2
print('Native Simulate panels, pause, single step and resume passed')
PY
