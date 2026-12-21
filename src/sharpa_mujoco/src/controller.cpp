#include <chrono>

#include "policy.hpp"
#include "sharpa_mujoco/client.hpp"

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>("finger_demo");
  wave::Client device(*node, node->declare_parameter<std::string>("side", "right"));
  rclcpp::WallRate rate(100);
  using Clock = std::chrono::steady_clock;
  const auto start = Clock::now();
  while (rclcpp::ok()) {
    rclcpp::spin_some(node);
    if (device.paused() || control_tick(device, 0.)) break;
    if (Clock::now() - start > std::chrono::seconds(5)) {
      RCLCPP_ERROR(node->get_logger(), "No W01 feedback or command subscriber");
      return 1;
    }
    rate.sleep();
  }
  for (int n = 0; n <= 1000 && rclcpp::ok();) {
    rclcpp::spin_some(node);
    if (!device.paused()) {
      if (!control_tick(device, n / 100.)) return 1;
      ++n;
    }
    rate.sleep();
  }
  rclcpp::shutdown();
}
