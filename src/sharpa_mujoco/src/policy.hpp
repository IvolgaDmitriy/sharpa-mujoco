#pragma once

#include <cmath>

#include "sharpa_mujoco/mit.hpp"

// Example policy shared by wave::Client and the native SDK compile probe.
template <class Device>
bool control_tick(Device& device, double seconds) {
  const auto state = device.get_states();
  if (state.angles.size() != wave::dofs) return false;
  constexpr int flex[] = {0, 5, 9, 13, 18};
  const int finger = static_cast<int>(seconds / 2) % 5;
  constexpr double pi = 3.141592653589793;
  const double s = 0.5 * (1 - std::cos(pi * seconds));
  const double ds = 0.5 * pi * std::sin(pi * seconds);
  wave::MitCommand cmd;
  auto bend = [&](int offset, double angle) {
    const int i = flex[finger] + offset;
    cmd.q_des[i] = angle * s;
    cmd.dq_des[i] = angle * ds;
  };
  bend(0, 0.45);
  bend(2, 0.55);
  bend(finger == 0 ? 4 : 3, 0.35);
  return device.set_mit_control(cmd).code == 0;
}
