#include <array>
#include <chrono>
#include <cmath>
#include <geometry_msgs/msg/pose_stamped.hpp>

#include "sharpa_mujoco/client.hpp"

using Base = geometry_msgs::msg::PoseStamped;
using Pose = std::array<double, 7>;  // x, y, z, qx, qy, qz, qw

// Drive the two ROS channels separately and check measured state at every stop.
int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>("gesture_demo");
  const auto side = node->declare_parameter<std::string>("side", "right");
  wave::Client device(*node, side);
  const auto ns = "wave/" + side + "/";
  auto pub = node->create_publisher<Base>(ns + "base_command", 1);
  Pose from{};
  bool ready = false;
  auto sub = node->create_subscription<Base>(ns + "base_pose", 1, [&](const Base& msg) {
    const auto& p = msg.pose.position;
    const auto& q = msg.pose.orientation;
    from = {p.x, p.y, p.z, q.x, q.y, q.z, q.w};
    ready = true;
  });
  rclcpp::WallRate rate(100);
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);
  for (int n = 0; n < 500; ++n) {
    executor.spin_some();
    if (ready && pub->get_subscription_count() && device.get_states().angles.size() == 22) break;
    rate.sleep();
  }
  if (!ready || !pub->get_subscription_count() || device.get_states().angles.size() != 22) {
    RCLCPP_ERROR(node->get_logger(), "Start emulator with base_mode:=mobile");
    return 1;
  }
  const Pose stops[] = {{0.11, -0.06, 0.05, 0.28, 0, 0, 0.96},
                        {-0.1, 0.04, -0.02, 0, -0.28, 0, 0.96},
                        {0., 0., 0., 0., 0., 0., 1.}};
  const char* labels[] = {"point", "V", "open"};
  std::vector<float> fingers(22);
  for (int k = 0; k < 3; ++k) {
    const Pose start = from;
    const auto& goal = stops[k];
    std::vector<float> gesture(22);
    for (int i : {9, 13, 18}) {
      if (k == 2 || (k == 1 && i == 9)) continue;
      gesture[i] = 0.72;
      gesture[i + 2] = 1.;
      gesture[i + 3] = 0.65;
    }
    for (int n = 1; n <= 200;) {
      if (!rclcpp::ok()) return 1;
      executor.spin_some();
      if (device.paused()) {
        rate.sleep();
        continue;
      }
      if (n <= 100) {
        const double a = 0.5 - 0.5 * std::cos(0.01 * M_PI * n);
        Pose x;
        double dot = 0.;
        for (int j = 3; j < 7; ++j) dot += start[j] * goal[j];
        for (int j = 0; j < 7; ++j)
          x[j] = (1 - a) * start[j] + a * goal[j] * (j >= 3 && dot < 0 ? -1 : 1);
        const double norm = std::sqrt(x[3] * x[3] + x[4] * x[4] + x[5] * x[5] + x[6] * x[6]);
        Base msg;
        msg.header.stamp = node->now();
        msg.header.frame_id = "world";
        auto& p = msg.pose.position;
        auto& q = msg.pose.orientation;
        p.x = x[0];
        p.y = x[1];
        p.z = x[2];
        q.x = x[3] / norm;
        q.y = x[4] / norm;
        q.z = x[5] / norm;
        q.w = x[6] / norm;
        pub->publish(msg);
      }
      auto target = fingers;
      const double blend = std::clamp((n - 100) / 50., 0., 1.);
      for (int i = 0; i < 22; ++i)
        target[i] = static_cast<float>(fingers[i] + blend * (gesture[i] - fingers[i]));
      const auto result = device.set_joint_position(target);
      if (result.code) {
        RCLCPP_ERROR(node->get_logger(), "%s: %s", labels[k], result.message.c_str());
        return 1;
      }
      ++n;
      rate.sleep();
    }
    fingers = gesture;
    // Check both channels after the final hold, not the cached samples from the loop.
    ready = false;
    const auto previous = device.feedback_count();
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(500);
    while (!ready || device.feedback_count() == previous) {
      if (!rclcpp::ok()) return 1;
      if (std::chrono::steady_clock::now() >= deadline) {
        RCLCPP_ERROR(node->get_logger(), "%s: timeout waiting for fresh base and joint feedback",
                     labels[k]);
        return 1;
      }
      executor.spin_once(std::chrono::milliseconds(10));
    }
    double dot = 0.;
    for (int j = 0; j < 3; ++j) {
      if (std::abs(from[j] - goal[j]) > 1e-5) {
        RCLCPP_ERROR(node->get_logger(), "%s: base position off target on axis %c", labels[k],
                     "xyz"[j]);
        return 1;
      }
    }
    for (int j = 3; j < 7; ++j) dot += from[j] * goal[j];
    if (std::abs(dot) < 0.99999) {
      RCLCPP_ERROR(node->get_logger(), "%s: base orientation off target", labels[k]);
      return 1;
    }
    auto measured = device.get_states().angles;
    if (measured.size() != 22 ||
        !std::all_of(measured.begin(), measured.end(), [](float q) { return std::isfinite(q); })) {
      RCLCPP_ERROR(node->get_logger(), "%s: invalid joint feedback", labels[k]);
      return 1;
    }
    double error = 0.;
    int worst = 0;
    for (int i = 0; i < 22; ++i) {
      const double delta = std::abs(measured[i] - gesture[i]);
      if (delta > error) {
        worst = i;
        error = delta;
      }
    }
    if (error > 0.08) {
      RCLCPP_ERROR(node->get_logger(),
                   "%s: joint[%d] target %.5f, measured %.5f, error %.5f rad exceeds 0.08 rad",
                   labels[k], worst, gesture[worst], measured[worst], error);
      return 1;
    }
    RCLCPP_INFO(node->get_logger(), "%s max joint error %.5f rad", labels[k], error);
  }
  rclcpp::shutdown();
}
