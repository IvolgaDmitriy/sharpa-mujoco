# ROS 2 interface

The emulator and controller run as separate processes in the same Docker
container on ROS domain `73`. The emulator uses the same topic names as the
physical hand. Keep the container isolated with the default `--network none`.

## Topics and services

Prefix each name with `/wave/right/` or `/wave/left/`. Directions are relative
to the emulator.

| Name | Direction | ROS 2 type | Data |
| --- | --- | --- | --- |
| `joint_commands` | In | `sensor_msgs/msg/JointState` | 22 target angles in radians |
| `joint_states` | Out | `sensor_msgs/msg/JointState` | Position (rad), velocity (rad/s) and actuator torque (N·m) |
| `base_command` | In | `geometry_msgs/msg/PoseStamped` | Absolute palm pose in `world`, mobile mode only |
| `base_pose` | Out | `geometry_msgs/msg/PoseStamped` | Measured palm pose in either mode |
| `paused` | Out | `std_msgs/msg/Bool` | Viewer pause state |
| `tactile/{finger}/force6d` | Out | `geometry_msgs/msg/WrenchStamped` | Net contact force (N) and torque (N·m) in the fingertip elastomer frame |
| `reset` | Service | `std_srvs/srv/Trigger` | Restore the starting pose and clear joint motion and targets |

With the right hand running, use `make shell` in a second terminal.
Inspect feedback inside the container.

```bash
ros2 topic echo --once /wave/right/joint_states
ros2 topic echo --once /wave/right/tactile/index/force6d
ros2 topic hz /wave/right/joint_states --window 500
```

Press Ctrl+C to stop measuring and `exit` to leave the shell.
The default physics step is 2 ms. The node targets 500 Hz and stamps feedback
with its ROS clock. Command subscriptions use reliable delivery with a queue
depth of one. Subscribe to `paused` with transient local durability to receive
the current state immediately. While paused, the emulator ignores joint and
base commands but continues to publish feedback and accept reset requests.

## Run a Python script

Start the right hand with `make run` or `make run-headless`. In a second **host**
terminal, run the [example](../examples/move_finger.py) from the repository root.

```bash
docker exec -i w01-right /entrypoint.sh python3 - < examples/move_finger.py
```

The script reads `joint_states`, copies the current angles, sets `index_MCP_FE`
to 0.48 rad and publishes the full vector to `joint_commands`. It prints the
measured angle once the error falls below 0.04 rad. If it times out, check
that the emulator is running and unpaused and that no demo is sending commands.

Replace `examples/move_finger.py` with your own file. Docker passes the script
through standard input to the container's Python interpreter. ROS 2 and `rclpy`
are already installed there. For a script with local imports, copy its directory
into the running container and run the entry point by path.

```bash
docker cp ./my_controller w01-right:/tmp/my_controller
docker exec -it w01-right /entrypoint.sh python3 /tmp/my_controller/main.py
```

For the left hand, use `w01-left`, the `/wave/left/` namespace and the `sim_left`
feedback frame. The container is removed when the emulator stops.

## Joint commands

Set `position` to exactly 22 finite angles in radians. Leave `name` empty or
copy the complete ordered list from `joint_states`. The emulator ignores
`velocity` and `effort` in commands.

| Index | Finger | Joint suffixes in order |
| --- | --- | --- |
| 0–4 | `thumb` | `CMC_FE`, `CMC_AA`, `MCP_FE`, `MCP_AA`, `DIP` |
| 5–8 | `index` | `MCP_FE`, `MCP_AA`, `PIP`, `DIP` |
| 9–12 | `middle` | `MCP_FE`, `MCP_AA`, `PIP`, `DIP` |
| 13–16 | `ring` | `MCP_FE`, `MCP_AA`, `PIP`, `DIP` |
| 17–21 | `pinky` | `CMC_FE`, `MCP_FE`, `MCP_AA`, `PIP`, `DIP` |

Join the finger and suffix with an underscore. For example, index 5 is
`index_MCP_FE`. In the [W01 model](https://github.com/sharpa-robotics/sharpa-urdf-usd-xml/tree/8007f8aba499373bf6cae0e5c2d8fd10148cae36/wave_01),
the ROS names `thumb_DIP` and `pinky_CMC_FE` map to `thumb_IP` and `pinky_CMC`.

To bend the right index finger and set the other targets to zero, open
`make shell` while the right hand is running and send one command.

```bash
ros2 topic pub --once /wave/right/joint_commands sensor_msgs/msg/JointState \
  '{position: [0, 0, 0, 0, 0, 0.48, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0]}'
ros2 topic echo --once /wave/right/joint_states --field position
```

The emulator applies [W01 soft limits](../src/sharpa_mujoco/src/limits.hpp)
and limits lateral movement based on measured flexion. After
[`timeout_ms`](controls.md#hand-and-base) without a valid joint command, the
fingers hold their measured positions. The base retains its last pose.

## Move the base and reset

Start `make run MODE=mobile SIDE=left` in one terminal and `make shell SIDE=left`
in another. In the container, set the palm position to 10 cm along the world
X axis, read the pose and reset the hand.

```bash
ros2 topic pub --once /wave/left/base_command geometry_msgs/msg/PoseStamped \
  '{header: {frame_id: world}, pose: {position: {x: 0.10}, orientation: {w: 1.0}}}'
ros2 topic echo --once /wave/left/base_pose
ros2 service call /wave/left/reset std_srvs/srv/Trigger '{}'
```

Use `world` or an empty `frame_id`. The emulator normalizes valid quaternions
and rejects other frames, nonfinite values and quaternions with near-zero norm.

## Controller integration

The [finger demo](../src/sharpa_mujoco/src/controller.cpp) uses
[`wave::Client`](../src/sharpa_mujoco/include/sharpa_mujoco/client.hpp) with
a single-threaded executor. Spin the node until `get_states()` returns 22 angles.
Call `set_joint_position()` with a `std::vector<float>` and check subsequent
feedback to confirm motion. A successful return only confirms publication.

The same [`control_tick`](../src/sharpa_mujoco/src/policy.hpp) template accepts
a configured `sharpa::SharpaWave` device. The SDK's ROS server may leave
velocity and effort arrays empty. See the [SDK test and limitations](tests.md#sharpa-sdk)
before reusing a controller on hardware.
