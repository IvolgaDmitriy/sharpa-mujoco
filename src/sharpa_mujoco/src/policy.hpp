#pragma once

#include <cmath>
#include <vector>

// Example policy shared by wave::Client and an already configured sharpa::SharpaWave.
template <class Device>
bool control_tick(Device& device, double seconds) {
  const auto state = device.get_states();
  if (state.angles.size() != 22) return false;
  constexpr int flex[] = {0, 5, 9, 13, 18};
  const int finger = static_cast<int>(seconds / 2) % 5;
  const float s = static_cast<float>(0.5 * (1 - std::cos(3.141592653589793 * seconds)));
  std::vector<float> target(22);
  target[flex[finger]] = 0.45f * s;
  target[flex[finger] + 2] = 0.55f * s;
  target[flex[finger] + (finger == 0 ? 4 : 3)] = 0.35f * s;
  return device.set_joint_position(target).code == 0;
}
