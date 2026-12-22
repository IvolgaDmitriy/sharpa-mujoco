#pragma once

#include <array>
#include <cmath>

namespace wave {
inline constexpr int dofs = 22;
using Joints = std::array<double, dofs>;

struct MitCommand {
  Joints q_des{}, dq_des{};
  // Gains from the W01 manual, section 2.4.6. Used for demos, reset and timeout hold.
  Joints kp{20, 20, 8, 25, 4, 5, 25, 4, 1, 5, 25, 4, 1, 5, 25, 4, 1, 2, 5, 25, 4, 1};
  Joints kd{0.5, 0.5,  0.2, 0.25, 0.1, 0.2,  0.25, 0.1, 0.01, 0.2, 0.25,
            0.1, 0.01, 0.2, 0.25, 0.1, 0.01, 0.01, 0.2, 0.25, 0.1, 0.01};
  Joints feed_forward{};

  bool valid() const {
    for (int i = 0; i < dofs; ++i) {
      if (!std::isfinite(q_des[i]) || !std::isfinite(dq_des[i]) || !std::isfinite(kp[i]) ||
          !std::isfinite(kd[i]) || !std::isfinite(feed_forward[i]) || kp[i] < 0 || kd[i] < 0)
        return false;
    }
    return true;
  }
};
}  // namespace wave
