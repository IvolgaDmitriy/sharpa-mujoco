#include <chrono>
#include <future>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/wrench_stamped.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <thread>

#include "hand.hpp"
#include "sharpa_mujoco/msg/mit_command.hpp"
#include "viewer.hpp"

namespace wave {
using MitMessage = sharpa_mujoco::msg::MitCommand;
using JointState = sensor_msgs::msg::JointState;
using Base = geometry_msgs::msg::PoseStamped;
using Wrench = geometry_msgs::msg::WrenchStamped;
using Trigger = std_srvs::srv::Trigger;
using Paused = std_msgs::msg::Bool;
using Clock = std::chrono::steady_clock;
using namespace std::chrono_literals;

class Emulator : public rclcpp::Node {
 public:
  explicit Emulator(const rclcpp::NodeOptions& options) : Node("sharpa_mujoco", options) {
    const auto side = declare_parameter<std::string>("side", "right");
    const auto mode = declare_parameter<std::string>("base_mode", "fixed");
    if (mode != "fixed" && mode != "mobile") throw std::invalid_argument("Invalid base_mode");
    auto p = declare_parameter<std::vector<double>>("base_xyz", {0., 0., 0.});
    auto q = declare_parameter<std::vector<double>>("base_xyzw", {0., 0., 0., 1.});
    if (p.size() != 3 || q.size() != 4) throw std::invalid_argument("Expected xyz and xyzw");
    Pose initial{{p[0], p[1], p[2]}, {q[3], q[0], q[1], q[2]}};
    timeout_ = std::chrono::milliseconds(declare_parameter<int>("timeout_ms", 500));
    if (timeout_.count() < 0) throw std::invalid_argument("Negative timeout_ms");
    hand_ = std::make_unique<Hand>(side, mode == "mobile", initial);
    if (declare_parameter<bool>("viewer", true)) viewer_ = std::make_unique<Viewer>();
    const std::string ns = "wave/" + side + "/";
    joint_.name.assign(hand_->names.begin(), hand_->names.end());
    joint_.header.frame_id = "sim_" + side;
    base_.header.frame_id = "world";
    joint_pub_ = create_publisher<JointState>(ns + "joint_states", 10);
    base_pub_ = create_publisher<Base>(ns + "base_pose", 1);
    paused_pub_ = create_publisher<Paused>(ns + "paused", rclcpp::QoS(1).transient_local());
    paused_pub_->publish(paused_);
    for (int i = 0; i < fingers; ++i) {
      forces_[i].header.frame_id = ns + "tactile/" + finger_names[i];
      force_pub_[i] = create_publisher<Wrench>(forces_[i].header.frame_id + "/force6d", 1);
    }
    joint_sub_ =
        create_subscription<MitMessage>(ns + "joint_commands", 1, [this](const MitMessage& msg) {
          if (paused_.data) return;
          if ((msg.name.empty() || msg.name == joint_.name) &&
              hand_->command({msg.q_des, msg.dq_des, msg.kp, msg.kd, msg.feed_forward})) {
            active_ = true;
            last_command_time_ = hand_->data()->time;
            return;
          }
          RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000, "Invalid W01 joint command");
        });
    if (mode == "mobile") {
      base_sub_ = create_subscription<Base>(ns + "base_command", 1, [this](const Base& msg) {
        if (paused_.data) return;
        const auto& p = msg.pose.position;
        const auto& q = msg.pose.orientation;
        if ((!msg.header.frame_id.empty() && msg.header.frame_id != "world") ||
            !hand_->move({{p.x, p.y, p.z}, {q.w, q.x, q.y, q.z}}))
          RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000, "Invalid world pose");
      });
    }
    reset_ = create_service<Trigger>(
        // rclcpp matches the service callback's shared pointers by value.
        // NOLINTNEXTLINE(performance-unnecessary-value-param)
        ns + "reset", [this](Trigger::Request::SharedPtr, Trigger::Response::SharedPtr response) {
          resetHand();
          response->success = true;
        });
    RCLCPP_INFO(get_logger(), "W01 %s, %s base, MuJoCo %s, %s", side.c_str(), mode.c_str(),
                mj_versionString(), viewer_ ? "viewer enabled" : "headless");
  }

  void run() {
    if (!viewer_) return simulate();

    auto& sim = viewer_->sim;
    auto physics = std::async(std::launch::async, [this, &sim] {
      try {
        viewer_->load(*hand_);
        simulate();
      } catch (...) {
        sim.exitrequest.store(1);
        throw;
      }
      if (!sim.exitrequest.load()) sim.exitrequest.store(1);
    });
    sim.RenderLoop();
    // Closing the window during the initial upload must unblock Simulate::Load.
    {
      mujoco::MutexLock lock(sim.mtx);
      sim.loadrequest = 0;
      sim.cond_loadrequest.notify_all();
    }
    physics.get();
  }

 private:
  void resetHand() {
    hand_->reset();
    active_ = false;
  }

  void simulate() {
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(get_node_base_interface());
    auto* sim = viewer_ ? &viewer_->sim : nullptr;
    auto tick = Clock::now();
    double step_budget = 0.;
    double previous_time = 0.;
    int panels = -1;
    while (rclcpp::ok() && !(sim && sim->exitrequest.load())) {
      {
        // RenderLoop holds this same mutex during PollEvents and Sync, then
        // releases it before drawing. Never sleep with the mutex held.
        mujoco::MutexLock lock;
        if (sim) lock = mujoco::MutexLock(sim->mtx);
        if (sim) {
          const int visible = sim->ui0_enable | (sim->ui1_enable << 1);
          if (visible != panels) {
            panels = visible;
            RCLCPP_DEBUG(get_logger(), "Simulate panels: left=%s right=%s",
                         sim->ui0_enable ? "open" : "closed", sim->ui1_enable ? "open" : "closed");
          }
        }
        const bool paused = sim && !sim->run;
        if (paused != paused_.data) {
          paused_.data = paused;
          paused_pub_->publish(paused_);
          RCLCPP_INFO(get_logger(), "%s at %.3f s", paused ? "Paused" : "Running",
                      hand_->data()->time);
        }
        // Native reset and history navigation can move simulation time backwards.
        if (hand_->data()->time < previous_time) {
          active_ = false;
          hand_->command(MitCommand{hand_->controls()});
        }
        executor.spin_some();
        if (paused) {
          step_budget = 0.;
          mj_forward(hand_->model(), hand_->data());
        } else {
          const double scale = sim ? sim->percentRealTime[sim->real_time_index] / 100. : 1.;
          step_budget += 0.002 * scale;
          const double timestep = hand_->model()->opt.timestep;
          // Bound catch-up when the native Physics panel changes the timestep.
          step_budget = std::min(step_budget, 20 * timestep);
          while (timestep > 0 && step_budget >= timestep) {
            step_budget -= timestep;
            // The ROS controller owns the actuators while its commands are fresh.
            // Otherwise use Simulate's Control sliders in the same SDK order.
            if (sim && !active_) hand_->command(MitCommand{hand_->controls()});
            if (active_ && timeout_.count() &&
                hand_->data()->time - last_command_time_ >
                    std::chrono::duration<double>(timeout_).count()) {
              active_ = false;
              hand_->hold();
            }
            hand_->step();
            if (sim) sim->AddToHistory();
          }
        }
        previous_time = hand_->data()->time;
        publish();
      }
      tick += 2ms;
      const auto now = Clock::now();
      if (tick + 20ms < now) tick = now;
      std::this_thread::sleep_until(tick);
    }
  }

  void publish() {
    joint_.header.stamp = base_.header.stamp = now();
    const auto q = hand_->position(), v = hand_->velocity(), tau = hand_->torque();
    joint_.position.assign(q.begin(), q.end());
    joint_.velocity.assign(v.begin(), v.end());
    joint_.effort.assign(tau.begin(), tau.end());
    joint_pub_->publish(joint_);
    const auto pose = hand_->base();
    auto& p = base_.pose.position;
    auto& r = base_.pose.orientation;
    p.x = pose.xyz[0];
    p.y = pose.xyz[1];
    p.z = pose.xyz[2];
    r.w = pose.wxyz[0];
    r.x = pose.wxyz[1];
    r.y = pose.wxyz[2];
    r.z = pose.wxyz[3];
    base_pub_->publish(base_);
    for (int i = 0; i < fingers; ++i) {
      if (!force_pub_[i]->get_subscription_count()) continue;
      forces_[i].header.stamp = joint_.header.stamp;
      auto& w = forces_[i].wrench;
      const auto f = hand_->wrench(i);
      w.force.x = f[0];
      w.force.y = f[1];
      w.force.z = f[2];
      w.torque.x = f[3];
      w.torque.y = f[4];
      w.torque.z = f[5];
      force_pub_[i]->publish(forces_[i]);
    }
  }
  std::unique_ptr<Hand> hand_;
  std::unique_ptr<Viewer> viewer_;
  bool active_ = false;
  std::chrono::milliseconds timeout_{};
  double last_command_time_ = 0.;
  Paused paused_;
  rclcpp::Publisher<Paused>::SharedPtr paused_pub_;
  JointState joint_;
  Base base_;
  std::array<Wrench, fingers> forces_;
  rclcpp::Publisher<JointState>::SharedPtr joint_pub_;
  rclcpp::Subscription<MitMessage>::SharedPtr joint_sub_;
  rclcpp::Publisher<Base>::SharedPtr base_pub_;
  rclcpp::Subscription<Base>::SharedPtr base_sub_;
  std::array<rclcpp::Publisher<Wrench>::SharedPtr, fingers> force_pub_;
  rclcpp::Service<Trigger>::SharedPtr reset_;
};
}  // namespace wave

int main(int argc, char** argv) {
  const auto args = rclcpp::init_and_remove_ros_arguments(argc, argv);
  try {
    rclcpp::NodeOptions options;
    for (size_t i = 1; i < args.size(); ++i) {
      if (args[i] != "--no-viewer") throw std::invalid_argument("Unknown argument: " + args[i]);
      options.append_parameter_override("viewer", false);
    }
    wave::Emulator(options).run();
  } catch (const std::exception& e) {
    RCLCPP_ERROR(rclcpp::get_logger("sharpa_mujoco"), "%s", e.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
}
