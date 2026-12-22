#include <gtest/gtest.h>

#include <cmath>
#include <iostream>
#include <random>

#include "limits.hpp"

namespace wave {
namespace {
class W01 : public testing::TestWithParam<std::string> {};
INSTANTIATE_TEST_SUITE_P(Both, W01, testing::Values("right", "left"));

const Pose mount{{0.14, -0.08, 0.18}, {0.8, 0., 0.6, 0.}};
void check_pose(const Pose& actual, const Pose& expected) {
  for (int i = 0; i < 3; ++i) EXPECT_NEAR(actual.xyz[i], expected.xyz[i], 1e-9);
  EXPECT_NEAR(std::abs(mju_dot(actual.wxyz.data(), expected.wxyz.data(), 4)), 1., 1e-9);
}

TEST_P(W01, FixedWorkspace) {
  Hand hand(GetParam(), false, mount);
  ASSERT_FALSE(hand.move({}));
  ASSERT_EQ(hand.model()->nmocap, 0);
  std::mt19937 rng(42);
  std::array<Point, fingers> lo, hi;
  for (int f = 0; f < fingers; ++f) lo[f] = hi[f] = hand.tip(f);
  bool contact = false;
  // Measure dynamic poses after 250 ms, including an open hand.
  for (int n = 0; n < 200; ++n) {
    Joints target{};
    if (n) {
      for (int i = 0; i < dofs; ++i)
        target[i] = std::uniform_real_distribution<double>(lower[i], upper[i])(rng);
    }
    ASSERT_TRUE(hand.command(MitCommand{target}));
    for (int step = 0; step < 125; ++step) hand.step();
    check_pose(hand.base(), mount);
    for (int f = 0; f < fingers; ++f) {
      const auto p = hand.tip(f);
      const auto force = hand.wrench(f);
      for (double x : force) ASSERT_TRUE(std::isfinite(x));
      if (mju_norm3(force.data()) > 1e-4) contact = true;
      ASSERT_LT(mju_dist3(p.data(), mount.xyz.data()), 0.24);
      for (int k = 0; k < 3; ++k) {
        lo[f][k] = std::min(lo[f][k], p[k]);
        hi[f][k] = std::max(hi[f][k], p[k]);
      }
    }
  }
  for (int f = 0; f < fingers; ++f) {
    std::cout << finger_names[f] << " xyz span (mm)";
    for (int k = 0; k < 3; ++k) {
      const double span = hi[f][k] - lo[f][k];
      std::cout << " " << span * 1000;
      EXPECT_GT(span, 0.025);
    }
    std::cout << '\n';
  }
  EXPECT_TRUE(contact);
  EXPECT_NEAR(hand.data()->time, 50., 1e-8);
}

TEST_P(W01, OneFingerAtATime) {
  Hand hand(GetParam(), false, mount);
  for (int f = 0; f < fingers; ++f) {
    double error = 0., excursion = 0., idle = 0.;
    const auto start = hand.tip(f);
    int samples = 0;
    for (int n = 0; n <= 1000; ++n) {
      const double s = (1. - std::cos(2 * mjPI * n / 1000)) / 2;
      Joints target{};
      for (int i = offsets[f]; i < offsets[f + 1]; ++i)
        target[i] = s * std::min(0.55, upper[i] * 0.4);
      ASSERT_TRUE(hand.command(MitCommand{target}));
      hand.step();
      check_pose(hand.base(), mount);
      excursion = std::max(excursion, mju_dist3(start.data(), hand.tip(f).data()));
      auto measured = hand.position();
      for (int i = 0; i < dofs; ++i) {
        ASSERT_TRUE(std::isfinite(measured[i]));
        if (i >= offsets[f] && i < offsets[f + 1]) {
          error += std::pow(measured[i] - target[i], 2);
          ++samples;
        } else
          idle = std::max(idle, std::abs(measured[i]));
      }
    }
    double rms = std::sqrt(error / samples);
    std::cout << finger_names[f] << " rms (rad) " << rms << " idle max (rad) " << idle
              << " tip travel (mm) " << excursion * 1000 << '\n';
    EXPECT_LT(rms, 0.08);
    EXPECT_LT(idle, 0.1);
    EXPECT_GT(excursion, 0.02);
  }
}

TEST_P(W01, MobileGestures) {
  Hand hand(GetParam(), true, mount);
  ASSERT_EQ(hand.model()->nmocap, 1);
  Pose from = mount;
  const Pose stops[] = {
      {{-0.12, 0.08, 0.32}, {0.8, 0.6, 0., 0.}}, {{0.0, 0.15, 0.2}, {0.8, 0., 0., 0.6}}, mount};
  for (int k = 0; k < 3; ++k) {
    for (int n = 1; n <= 500; ++n) {
      const double a = n / 500.;
      Pose pose;
      for (int i = 0; i < 3; ++i) pose.xyz[i] = from.xyz[i] * (1 - a) + stops[k].xyz[i] * a;
      for (int i = 0; i < 4; ++i) pose.wxyz[i] = from.wxyz[i] * (1 - a) + stops[k].wxyz[i] * a;
      ASSERT_TRUE(pose.normalize());
      ASSERT_TRUE(hand.move(pose));
      hand.step();
      check_pose(hand.base(), pose);
    }
    // Point, V sign, open. Bend only the selected fingers.
    Joints gesture{};
    for (int f = k == 0 ? 2 : k == 1 ? 3 : 5; f < fingers; ++f) {
      const int end = offsets[f + 1];
      gesture[end - 4] = 0.72;
      gesture[end - 2] = 1.0;
      gesture[end - 1] = 0.65;
    }
    ASSERT_TRUE(hand.command(MitCommand{gesture}));
    for (int n = 0; n < 250; ++n) hand.step();
    check_pose(hand.base(), stops[k]);
    for (int i = 0; i < dofs; ++i)
      EXPECT_NEAR(hand.position()[i], gesture[i], 0.08) << "stop " << k << " " << hand.names[i];
    from = stops[k];
  }
  hand.reset();
  check_pose(hand.base(), mount);
  EXPECT_EQ(hand.position(), Joints{});
}

TEST_P(W01, MitTorque) {
  Hand hand(GetParam(), false, mount);
  MitCommand cmd;
  for (int i = 0; i < dofs; ++i) {
    cmd.q_des[i] = 0.002 * (i + 1);
    cmd.dq_des[i] = -0.02 * i;
    cmd.kp[i] = 2. + 0.1 * i;
    cmd.kd[i] = 0.05 + 0.001 * i;
    cmd.feed_forward[i] = 0.01 * (i - 10);
  }
  cmd.q_des[5] = 3.;
  cmd.kp[8] = cmd.kd[8] = 0.;
  ASSERT_TRUE(hand.command(cmd));
  for (int n = 0; n < 10; ++n) {
    const auto target = limited(cmd.q_des, hand.position());
    hand.step();
    const auto q = hand.position(), dq = hand.velocity(), tau = hand.torque();
    for (int i = 0; i < dofs; ++i) {
      const double expected = cmd.kp[i] * (target[i] - q[i]) + cmd.kd[i] * (cmd.dq_des[i] - dq[i]) +
                              cmd.feed_forward[i];
      EXPECT_NEAR(tau[i], expected, 1e-10) << hand.names[i];
    }
  }
  const auto held = limited(hand.position(), hand.position());
  hand.hold();
  hand.step();
  const MitCommand defaults;
  for (int i = 0; i < dofs; ++i) {
    EXPECT_NEAR(
        hand.torque()[i],
        defaults.kp[i] * (held[i] - hand.position()[i]) - defaults.kd[i] * hand.velocity()[i],
        1e-10);
  }
  ASSERT_TRUE(hand.command(cmd));
  hand.reset();
  EXPECT_EQ(hand.torque(), Joints{});
}

TEST_P(W01, InputValidation) {
  Hand hand(GetParam(), true, mount);
  EXPECT_FALSE(hand.move({{}, {0, 0, 0, 0}}));
  EXPECT_FALSE(hand.move({{NAN, 0, 0}, {1, 0, 0, 0}}));
  for (auto field : {&MitCommand::q_des, &MitCommand::dq_des, &MitCommand::kp, &MitCommand::kd,
                     &MitCommand::feed_forward}) {
    MitCommand cmd;
    (cmd.*field)[2] = INFINITY;
    EXPECT_FALSE(hand.command(cmd));
    (cmd.*field)[2] = NAN;
    EXPECT_FALSE(hand.command(cmd));
  }
  for (auto gain : {&MitCommand::kp, &MitCommand::kd}) {
    MitCommand cmd;
    (cmd.*gain)[2] = -1.;
    EXPECT_FALSE(hand.command(cmd));
  }
  Joints target{};
  target.fill(5.);
  auto clipped = limited(target, {});
  for (int i = 0; i < dofs; ++i) EXPECT_LE(clipped[i], upper[i]);
  Joints bent{};
  bent[5] = upper[5];
  EXPECT_GT(limited(target, bent)[6], clipped[6]);
  hand.step();
  check_pose(hand.base(), mount);
}
}  // namespace
}  // namespace wave
