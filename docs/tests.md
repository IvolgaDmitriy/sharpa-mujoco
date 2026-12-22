# Tests

Run the simulation suite from the repository root.

```bash
make test
```

The [test runner](../docker/test.sh) builds on the C++ tests in `make build`.
It runs the scenarios, ROS 2 checks and viewer tests in Docker with networking
disabled. No physical hand, host display or Sharpa SDK is required.

## Physics

[GoogleTest](../src/sharpa_mujoco/test/scenarios.cpp) runs each scenario on
both hands, for ten tests in total.

| Scenario | What must pass |
| --- | --- |
| `FixedWorkspace` | Across 200 poses of 125 steps each, the base stays fixed. Each fingertip spans over 25 mm per axis and stays within 240 mm of the base. The hand makes contact with itself. |
| `OneFingerAtATime` | Each finger flexes and extends over two seconds. RMS tracking error stays below 0.08 rad, idle joints stay within 0.1 rad of zero and each fingertip moves over 20 mm. |
| `MobileGestures` | The palm follows the commanded pose at every step. At the point, V and open-hand stops, each joint is within 0.08 rad of its target. Reset restores the starting pose. |
| `MitTorque` | Actuator torque follows the MIT equation on every joint over multiple steps. The test covers clipping, feedforward alone, hold and reset. |
| `InputValidation` | The hand rejects invalid poses, nonfinite MIT fields and negative gains. Soft limits and flexion-dependent joint limits constrain targets. |

## ROS 2

The [fixed-base check](../src/sharpa_mujoco/test/ros_check.py) reads joint,
palm and fingertip feedback, commands the right index finger, checks the MIT
torque against measured position and velocity, waits for timeout hold and calls reset.
It deliberately sends malformed commands, so `Invalid W01 joint command` is expected.

The runner also exercises both demos. The [gesture demo](../src/sharpa_mujoco/src/gestures.cpp)
waits up to 500 ms for fresh palm and joint feedback at each stop and checks
the palm pose and every joint angle.

## Viewer

The [viewer test](../docker/test-viewer.sh) opens MuJoCo Simulate under Xvfb
with software rendering. It toggles both panels, pauses, advances one 2 ms
step and resumes. A second pause during the gesture demo must leave simulation
time unchanged.

The [rate check](../src/sharpa_mujoco/test/viewer_rate.py) samples `joint_states`
timestamps for two seconds. The average must reach 400 Hz, with at least 70%
of intervals between 0.5 and 4 ms.

## Sharpa SDK

This optional test uses an unpacked [Sharpa Wave SDK](https://github.com/sharpa-robotics/sharpa-wave-sdk/releases)
with the MIT API.
Set `SDK_DIR` to the directory containing `include/`, `lib/` and `sample/ROS/`.

```bash
make test-sdk SDK_DIR=/opt/sharpa-wave-sdk
```

The [SDK test](../docker/test-sdk.sh) mounts the SDK read-only and compiles
and links a [C++ MIT adapter](../src/sharpa_mujoco/test/native_sdk.cpp) against
the vendor library. It checks the mode, parameter and command API signatures
without connecting to hardware. The vendor's Python ROS client reads joint
feedback. Its position-only publisher cannot send the emulator's
[`MitCommand`](ros2.md#joint-commands).

The emulator does not register as an SDK device or implement firmware
interpolation, other control modes or raw and deformation image streams.
MuJoCo contact forces are uncalibrated. The simulated dynamics have not been
validated on a physical hand.
