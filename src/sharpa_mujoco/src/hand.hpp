#pragma once

#include <mujoco/mujoco.h>

#include <array>
#include <memory>
#include <string>

namespace wave {
constexpr int dofs = 22;
constexpr int fingers = 5;
using Joints = std::array<double, dofs>;
using Point = std::array<double, 3>;
struct Pose {
  Point xyz{};
  std::array<double, 4> wxyz{1, 0, 0, 0};
  bool normalize();
};

inline constexpr const char* finger_names[] = {"thumb", "index", "middle", "ring", "pinky"};
inline constexpr int offsets[] = {0, 5, 9, 13, 17, 22};

class Hand {
 public:
  Hand(const std::string& side, bool mobile, Pose initial);
  bool move(Pose pose);
  Pose base() const;
  Point tip(int finger) const;
  std::array<double, 6> wrench(int finger) const;
  void reset();
  bool command(const Joints& position);
  void hold();
  void step();
  Joints position() const;
  Joints velocity() const;
  Joints torque() const;
  Joints controls() const;
  mjModel* model() { return m_.get(); }
  const mjModel* model() const { return m_.get(); }
  mjData* data() { return d_.get(); }
  std::array<std::string, dofs> names;

 private:
  std::unique_ptr<mjModel, decltype(&mj_deleteModel)> m_{nullptr, mj_deleteModel};
  std::unique_ptr<mjData, decltype(&mj_deleteData)> d_{nullptr, mj_deleteData};
  int root_, mocap_;
  std::array<int, fingers> distal_;
  std::array<int, fingers> pads_;
  std::array<int, dofs> q_, v_, actuator_;
  Joints target_{};
};
}  // namespace wave
