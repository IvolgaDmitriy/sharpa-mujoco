#pragma once

#include <algorithm>

#include "firmware.hpp"
#include "hand.hpp"

namespace wave {
inline Joints limited(Joints target, const Joints& current) {
  for (int i = 0; i < dofs; ++i) target[i] = std::clamp(target[i], lower[i], upper[i]);
  for (const auto& table : lookups) {
    double x = (current[table.flex] * 180 / mjPI - min_angle_deg) / step_deg;
    x = std::clamp(x, 0.0, double(count - 1));
    const int i = std::min(static_cast<int>(x), count - 2);
    auto limit = [&](int bound) {
      return (i + 1 - x) * table.range[i][bound] + (x - i) * table.range[i + 1][bound];
    };
    target[table.side] = std::clamp(target[table.side], limit(0), limit(1));
  }
  return target;
}
}  // namespace wave
