#pragma once

#include <cstdint>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/bool.hpp>
#include <vector>

#include "sharpa_mujoco/mit.hpp"
#include "sharpa_mujoco/msg/mit_command.hpp"

namespace wave {
struct State {
  std::vector<float> angles, velocities, torques;
};
struct Error {
  int code;
  std::string message;
};

// Spin the supplied node on the calling thread. State is empty before first feedback.
class Client {
  using JointState = sensor_msgs::msg::JointState;
  using MitMessage = sharpa_mujoco::msg::MitCommand;

 public:
  Client(rclcpp::Node& node, const std::string& side) : node_(node) {
    if (side != "left" && side != "right") throw std::invalid_argument("Invalid side");
    const std::string ns = "wave/" + side + "/";
    pub_ = node.create_publisher<MitMessage>(ns + "joint_commands", 1);
    pause_sub_ = node.create_subscription<std_msgs::msg::Bool>(
        ns + "paused", rclcpp::QoS(1).transient_local(),
        [this](const std_msgs::msg::Bool& msg) { paused_ = msg.data; });
    sub_ =
        node.create_subscription<JointState>(ns + "joint_states", 1, [this](const JointState& msg) {
          state_.angles.assign(msg.position.begin(), msg.position.end());
          state_.velocities.assign(msg.velocity.begin(), msg.velocity.end());
          state_.torques.assign(msg.effort.begin(), msg.effort.end());
          ++feedback_count_;
        });
  }
  State get_states() const { return state_; }
  bool paused() const { return paused_ && pause_sub_->get_publisher_count() != 0; }
  std::uint64_t feedback_count() const { return feedback_count_; }
  Error set_mit_control(const MitCommand& cmd) {
    if (!cmd.valid()) return {1, "Expected finite MIT values and nonnegative gains"};
    if (!pub_->get_subscription_count()) return {2, "No command subscriber"};
    MitMessage msg;
    msg.header.stamp = node_.now();
    msg.q_des = cmd.q_des;
    msg.dq_des = cmd.dq_des;
    msg.kp = cmd.kp;
    msg.kd = cmd.kd;
    msg.feed_forward = cmd.feed_forward;
    pub_->publish(msg);
    return {0, {}};
  }

 private:
  rclcpp::Node& node_;
  State state_;
  bool paused_ = false;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr pause_sub_;
  std::uint64_t feedback_count_ = 0;
  rclcpp::Publisher<MitMessage>::SharedPtr pub_;
  rclcpp::Subscription<JointState>::SharedPtr sub_;
};
}  // namespace wave
