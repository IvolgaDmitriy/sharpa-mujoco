#include "viewer.hpp"

#include <glfw_adapter.h>

namespace wave {
Viewer::Viewer()
    : sim(std::make_unique<mujoco::GlfwAdapter>(), &camera_, &options_, &perturb_,
          /*is_passive=*/false) {
  mjv_defaultPerturb(&perturb_);
}

// Called by the physics thread. Load waits for the native RenderLoop.
void Viewer::load(Hand& hand) {
  sim.Load(hand.model(), hand.data(), hand.model()->names);
  mujoco::MutexLock lock(sim.mtx);
  const auto base = hand.base();
  mju_copy3(camera_.lookat, base.xyz.data());
  camera_.lookat[2] += 0.1;
  camera_.distance = hand.model()->nmocap ? 0.85 : 0.4;
  camera_.azimuth = 160;
  camera_.elevation = -15;
  options_.geomgroup[3] = 0;
}
}  // namespace wave
