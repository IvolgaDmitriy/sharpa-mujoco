# Controls

## Run the demos

After `make build`, open two terminals in the repository root. If you followed
the [quick start](../README.md#build-and-run) and the viewer is open, go
straight to `make fingers` in the second terminal.

| Demo | Terminal 1 | Terminal 2 |
| --- | --- | --- |
| Flex each finger over 10 seconds | `make run` | `make fingers` |
| Move the palm, point, make a V sign and open the hand | `make run MODE=mobile SIDE=left` | `make gestures SIDE=left` |

The viewer requires X11 or XWayland, `DISPLAY` and a readable Xauthority file.
Use `make run-headless` with the same options to run without a display.
Close the viewer or press Ctrl+C in terminal 1 to stop the emulator.
Run `make help` for all commands.

## Hand and base

Each container simulates one hand. Set `SIDE=right` (default) or `SIDE=left`
on both the emulator and demo commands. Choose the base with `MODE`.

- [`fixed`](../src/sharpa_mujoco/config/fixed.yaml) (default) locks the palm in
  place. Only the fingers move.
- [`mobile`](../src/sharpa_mujoco/config/mobile.yaml) lets a controller
  [move the palm](ros2.md#move-the-base-and-reset) in six degrees of freedom.
  A MuJoCo `mocap` body follows the latest pose on the next step. The base has
  no speed limit or inertia and does not react to contact forces. For smooth
  motion, send intermediate poses as in [gesture_demo](../src/sharpa_mujoco/src/gestures.cpp).

To change the starting pose, edit the selected YAML file on the host and restart
the emulator. The container mounts the files read-only. No rebuild is needed.

| Parameter | Meaning | Example |
| --- | --- | --- |
| `base_xyz` | Palm position in `world`, in meters | `[0.0, 0.0, 0.15]` |
| `base_xyzw` | Orientation as a ROS quaternion, here 90° around Z | `[0.0, 0.0, 0.70710678, 0.70710678]` |
| `timeout_ms` | Simulation time before the fingers hold their measured positions | `500` (default), `0` disables the timeout |
