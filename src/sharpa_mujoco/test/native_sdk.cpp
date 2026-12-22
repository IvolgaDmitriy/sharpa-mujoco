// Compile/link probe only. No device discovery or hardware commands.
#include <SharpaWaveSDK.h>

#include "../src/policy.hpp"

// The SDK accepts only the three time-varying vectors in each command.
struct SdkProbe {
  sharpa::SharpaWave& device;
  auto get_states() { return device.get_states(); }
  auto set_mit_control(const wave::MitCommand& cmd) {
    return device.set_mit_control({cmd.q_des.begin(), cmd.q_des.end()},
                                  {cmd.dq_des.begin(), cmd.dq_des.end()},
                                  {cmd.feed_forward.begin(), cmd.feed_forward.end()});
  }
};

// The demo's fixed mit_kp and mit_kd arrays are configured once, as JSON.
bool check_mit_api(sharpa::SharpaWave& device, const std::string& gains_json) {
  SdkProbe probe{device};
  return device.set_control_mode(sharpa::ControlMode::MIT).code == 0 &&
         device.set_parameter(gains_json).code == 0 && control_tick(probe, 0.);
}

int main() { return 0; }
