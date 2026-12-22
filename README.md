# sharpa-mujoco
<p align="center">
  <a href="src/sharpa_mujoco/package.xml"><img src="https://img.shields.io/badge/dynamic/xml?url=https%3A%2F%2Fraw.githubusercontent.com%2FIvolgaDmitriy%2Fsharpa-mujoco%2Fmain%2Fsrc%2Fsharpa_mujoco%2Fpackage.xml&amp;query=%2Fpackage%2Fversion%2Ftext%28%29&amp;label=version&amp;color=8b5cf6" alt="Project version"></a>
  <a href="LICENSE"><img src="https://img.shields.io/badge/license-MIT-lightgrey" alt="MIT license"></a>
  <img src="https://img.shields.io/badge/platform-Linux%20x86--64-3776ab" alt="Platform: Linux x86-64">
  <img src="https://img.shields.io/badge/C%2B%2B-17-3776ab" alt="C++17">
  <img src="https://img.shields.io/badge/ROS%202-Jazzy-3776ab" alt="ROS 2 Jazzy">
  <a href="https://github.com/google-deepmind/mujoco/releases/tag/3.7.0"><img src="https://img.shields.io/badge/MuJoCo-3.7.0-3776ab" alt="MuJoCo 3.7.0"></a>
</p>

**sharpa-mujoco** uses [MuJoCo](https://mujoco.org/) to emulate the
[Sharpa Wave W01](https://www.sharpa.com/pages/w01) hand for debugging and testing
[ROS 2](https://docs.ros.org/en/jazzy/) controllers without physical hardware.
It supports [MIT impedance control](docs/ros2.md#joint-commands) of all 22 joints
on either hand with a fixed or moving base.

The simulation loop and viewer integration are based on
[unitree_mujoco](https://github.com/unitreerobotics/unitree_mujoco).

## Build and run

```bash
git clone https://github.com/IvolgaDmitriy/sharpa-mujoco.git
cd sharpa-mujoco
make init    # Fetch the W01 model.
make build   # Build the Docker image and run C++ tests.
make run     # Open the X11 viewer, or use make run-headless.
```

## Usage

- [Run the finger and gesture demos](docs/controls.md#run-the-demos)
- [Choose a hand, base mode and starting pose](docs/controls.md#hand-and-base)
- [Explore ROS 2 topics and services](docs/ros2.md#topics-and-services)
- [Run a Python script alongside the emulator](docs/ros2.md#run-a-python-script)
- [Send joint commands in the correct order](docs/ros2.md#joint-commands)
- [Move the base and reset the hand](docs/ros2.md#move-the-base-and-reset)
- [Connect a C++ controller](docs/ros2.md#controller-integration)
- [Run the tests](docs/tests.md) and [check Sharpa SDK compatibility](docs/tests.md#sharpa-sdk)

## Disclaimer

**sharpa-mujoco** is an unofficial project. It is not affiliated with or endorsed
by Sharpa. Sharpa, its affiliates and its licensors retain all rights to the
Sharpa name, logos, trademarks and the Sharpa Wave W01 product.

The project's original code is provided "as is" under the [MIT License](LICENSE),
without warranty. To the extent permitted by law, the authors and copyright holders
accept no liability for claims or damages arising from its use. Third-party
components retain their own licenses.
