# ROS 2 interface

The emulator and controller run as separate processes in the same Docker
container on ROS domain `73`. The emulator uses the same topic names as the
physical hand. Keep the container isolated with the default `--network none`.

## Topics and services

Prefix each name with `/wave/right/` or `/wave/left/`. Directions are relative
to the emulator.

| Name | Direction | ROS 2 type | Data |
| --- | --- | --- | --- |
| `joint_commands` | In | `sharpa_mujoco/msg/MitCommand` | MIT targets, gains and feedforward torques for 22 joints |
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
to 0.48 rad and publishes one MIT command with zero desired velocity and
feedforward torque. It prints the measured angle once the error falls below
0.04 rad. If it times out, check that the emulator is running and unpaused
and that no demo is sending commands.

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

The emulator accepts only [MIT commands](../src/sharpa_mujoco/msg/MitCommand.msg).
Publishers that sent `sensor_msgs/msg/JointState` to `joint_commands` must switch
to `sharpa_mujoco/msg/MitCommand`. Feedback still uses `JointState`.

Each of the five control fields is a fixed array of 22 finite `float64`
values in SDK order. Both gains must be nonnegative.
Leave `name` empty or copy the complete ordered list from `joint_states`.

| Field | Meaning | Unit |
| --- | --- | --- |
| `q_des` | Desired joint angle | rad |
| `dq_des` | Desired joint velocity | rad/s |
| `kp` | Position gain, ≥ 0 | N·m/rad |
| `kd` | Velocity gain, ≥ 0 | N·m·s/rad |
| `feed_forward` | Feedforward joint torque | N·m |

MuJoCo computes the actuator torque for each joint using the equation in the
[W01 manual, §2.4.6](https://sharpa-robotics.github.io/sharpa-docs/?lang=en#2-4-6-mit-control-2).

```text
tau = kp * (q_des - q) + kd * (dq_des - dq) + feed_forward
```

Here `q` and `dq` are the measured angle and velocity. The emulator applies
[W01 soft limits](../src/sharpa_mujoco/src/limits.hpp) to `q_des` each step,
including lateral limits based on measured flexion. ROS initializes omitted
arrays to zero. Set the gains explicitly for tracking. With both gains zero,
only `feed_forward` contributes torque.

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
ros2 topic pub --once /wave/right/joint_commands sharpa_mujoco/msg/MitCommand '
q_des: [0, 0, 0, 0, 0, 0.48, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0]
dq_des: &zeros [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0]
kp: [20, 20, 8, 25, 4, 5, 25, 4, 1, 5, 25, 4, 1, 5, 25, 4, 1, 2, 5, 25, 4, 1]
kd: [0.5, 0.5, 0.2, 0.25, 0.1, 0.2, 0.25, 0.1, 0.01, 0.2, 0.25,
     0.1, 0.01, 0.2, 0.25, 0.1, 0.01, 0.01, 0.2, 0.25, 0.1, 0.01]
feed_forward: *zeros'
ros2 topic echo --once /wave/right/joint_states --field position
```

After [`timeout_ms`](controls.md#hand-and-base) without a valid command the
emulator holds the measured angles, clears `dq_des` and `feed_forward` and
restores the [example gains from §2.4.6](../src/sharpa_mujoco/include/sharpa_mujoco/mit.hpp).
The base retains its last pose. Invalid commands leave the last valid command
and its timeout unchanged.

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

In a separate ROS 2 package, add `<depend>sharpa_mujoco</depend>` to
`package.xml`. Link your executable to the exported CMake target.

```cmake
find_package(sharpa_mujoco REQUIRED)
target_link_libraries(my_controller PRIVATE sharpa_mujoco::client)
```

The [finger demo](../src/sharpa_mujoco/src/controller.cpp) uses
[`wave::Client`](../src/sharpa_mujoco/include/sharpa_mujoco/client.hpp) with
a single-threaded executor. Include `sharpa_mujoco/client.hpp` and spin the
node until `get_states()` returns 22 angles.
The C++ helper `wave::MitCommand` initializes gains from the W01 manual example
and sets the other three arrays to zero. Override any joint before publishing.

```cpp
wave::MitCommand cmd;
cmd.q_des[5] = 0.48;
cmd.dq_des[5] = 0.1;
cmd.kp[5] = 5.0;
cmd.kd[5] = 0.2;
cmd.feed_forward[5] = 0.01;
auto result = device.set_mit_control(cmd);
```

A zero `result.code` confirms publication. Check subsequent feedback to
confirm motion. The emulator always uses MIT. The native Sharpa SDK requires
[selecting MIT](https://sharpa-robotics.github.io/sharpa-docs/?lang=en#2-4-3-control-mode-2)
and configuring `mit_kp` and `mit_kd` separately through `set_parameter`.
Its `set_mit_control` accepts position, velocity and feedforward torque.
See the [SDK test and limitations](tests.md#sharpa-sdk).
