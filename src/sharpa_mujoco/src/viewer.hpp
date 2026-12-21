#pragma once

#include <simulate.h>

#include "hand.hpp"

namespace wave {
// Simulate owns all panels, GLFW callbacks, playback controls and history.
// The camera, visual options and perturbation must outlive Simulate.
class Viewer {
  mjvCamera camera_{};
  mjvOption options_{};
  mjvPerturb perturb_{};

 public:
  Viewer();
  void load(Hand& hand);
  mujoco::Simulate sim;
};
}  // namespace wave
