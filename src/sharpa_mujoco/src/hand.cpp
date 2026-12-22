#include "hand.hpp"

#include <algorithm>
#include <ament_index_cpp/get_package_share_directory.hpp>
#include <cmath>
#include <stdexcept>

#include "limits.hpp"

namespace wave {
namespace {
constexpr const char* sdk_order[] = {
    "thumb_CMC_FE",  "thumb_CMC_AA", "thumb_MCP_FE", "thumb_MCP_AA", "thumb_IP",
    "index_MCP_FE",  "index_MCP_AA", "index_PIP",    "index_DIP",    "middle_MCP_FE",
    "middle_MCP_AA", "middle_PIP",   "middle_DIP",   "ring_MCP_FE",  "ring_MCP_AA",
    "ring_PIP",      "ring_DIP",     "pinky_CMC",    "pinky_MCP_FE", "pinky_MCP_AA",
    "pinky_PIP",     "pinky_DIP"};

int lookup(const mjModel* model, mjtObj type, const std::string& name) {
  int id = mj_name2id(model, type, name.c_str());
  if (id < 0) throw std::runtime_error("Missing MJCF object " + name);
  return id;
}
Joints read(const mjtNum* values, const std::array<int, dofs>& indices) {
  Joints result;
  for (int i = 0; i < dofs; ++i) result[i] = values[indices[i]];
  return result;
}
}  // namespace

bool Pose::normalize() {
  for (auto x : xyz)
    if (!std::isfinite(x)) return false;
  double norm = mju_norm(wxyz.data(), 4);
  if (!std::isfinite(norm) || norm < 1e-9) return false;
  for (auto& x : wxyz) x /= norm;
  return true;
}

Hand::Hand(const std::string& side, bool mobile, Pose initial) {
  if (side != "left" && side != "right") throw std::invalid_argument("side must be left or right");
  if (!initial.normalize()) throw std::invalid_argument("Invalid initial base pose");
  const auto path = ament_index_cpp::get_package_share_directory("sharpa_mujoco") + "/models/" +
                    side + "_sharpa_wave_high_fidelity/" + side + "_sharpa_wave.xml";
  char error[2048]{};
  std::unique_ptr<mjSpec, decltype(&mj_deleteSpec)> spec(
      mj_parseXML(path.c_str(), nullptr, error, sizeof(error)), mj_deleteSpec);
  if (!spec) throw std::runtime_error(path + ": " + error);
  const auto root_name = side + "_hand_C_MC";
  auto* body = mjs_findBody(spec.get(), root_name.c_str());
  if (!body) throw std::runtime_error("Missing palm " + root_name);
  body->mocap = mobile;
  mju_copy3(body->pos, initial.xyz.data());
  mju_copy4(body->quat, initial.wxyz.data());
  m_.reset(mj_compile(spec.get(), nullptr));
  if (!m_) throw std::runtime_error(mjs_getError(spec.get()));
  auto* m = m_.get();
  m->opt.timestep = 0.002;
  m->opt.integrator = mjINT_IMPLICITFAST;
  root_ = lookup(m, mjOBJ_BODY, root_name);
  mocap_ = m->body_mocapid[root_];
  for (int i = 0; i < fingers; ++i)
    distal_[i] = lookup(m, mjOBJ_BODY, side + "_" + finger_names[i] + "_DP");
  pads_.fill(-1);
  for (int g = 0; g < m->ngeom; ++g) {
    const char* name = mj_id2name(m, mjOBJ_GEOM, g);
    if (!name || std::string(name).find("_elastomer_") == std::string::npos) continue;
    for (int i = 0; i < fingers; ++i)
      if (m->geom_bodyid[g] == distal_[i]) pads_[i] = g;
  }
  for (int g : pads_)
    if (g < 0) throw std::runtime_error("Missing elastomer geometry");
  for (int i = 0; i < dofs; ++i) {
    names[i] = side + "_" + sdk_order[i];
    const int j = lookup(m, mjOBJ_JOINT, names[i]);
    q_[i] = m->jnt_qposadr[j];
    v_[i] = m->jnt_dofadr[j];
    actuator_[i] = lookup(m, mjOBJ_ACTUATOR, names[i] + "_ctrl");
    const int a = actuator_[i];
    if (m->actuator_trnid[2 * a] != j || m->jnt_type[j] != mjJNT_HINGE ||
        m->actuator_trntype[a] != mjTRN_JOINT || m->actuator_gear[6 * a] != 1 ||
        m->actuator_gaintype[a] != mjGAIN_FIXED || m->actuator_biastype[a] != mjBIAS_AFFINE)
      throw std::runtime_error("Unexpected transmission " + names[i]);
  }
  // ROS sample uses two names that differ from the SDK manual and MJCF.
  for (int i = 0; i < dofs; ++i) names[i] = sdk_order[i];
  names[4] = "thumb_DIP";
  names[17] = "pinky_CMC_FE";
  d_.reset(mj_makeData(m));
  reset();
}

void Hand::reset() {
  mj_resetData(m_.get(), d_.get());
  command(MitCommand{});
  mj_forward(m_.get(), d_.get());
}
bool Hand::move(Pose pose) {
  if (mocap_ < 0 || !pose.normalize()) return false;
  mju_copy3(d_->mocap_pos + 3 * mocap_, pose.xyz.data());
  mju_copy4(d_->mocap_quat + 4 * mocap_, pose.wxyz.data());
  return true;
}
Pose Hand::base() const {
  Pose pose;
  mju_copy3(pose.xyz.data(), d_->xpos + 3 * root_);
  mju_copy4(pose.wxyz.data(), d_->xquat + 4 * root_);
  return pose;
}
Point Hand::tip(int finger) const {
  // URDF: DP -> elastomer -> fingertip, expressed along the local DP x axis.
  const int id = distal_.at(finger);
  Point point;
  const Point local{finger == 0 ? 0.027611 : 0.026009, 0, 0};
  mju_mulMatVec3(point.data(), d_->xmat + 9 * id, local.data());
  mju_addTo3(point.data(), d_->xpos + 3 * id);
  return point;
}
std::array<double, 6> Hand::wrench(int finger) const {
  const int pad = pads_.at(finger);
  const int body = distal_[finger];
  std::array<double, 6> result{};
  for (int i = 0; i < d_->ncon; ++i) {
    const auto& c = d_->contact[i];
    if (c.geom[0] != pad && c.geom[1] != pad) continue;
    const int sign = c.geom[1] == pad ? 1 : -1;
    double contact[6], force[3], torque[3], arm[3], moment[3];
    mj_contactForce(m_.get(), d_.get(), i, contact);
    mju_mulMatTVec3(force, c.frame, contact);
    mju_mulMatTVec3(torque, c.frame, contact + 3);
    mju_sub3(arm, c.pos, d_->xpos + 3 * body);
    mju_cross(moment, arm, force);
    mju_addTo3(torque, moment);
    for (int k : {0, 3}) {
      double local[3];
      mju_mulMatTVec3(local, d_->xmat + 9 * body, k == 0 ? force : torque);
      // URDF elastomer frame relative to DP: RPY (+pi/2, -pi/2, 0).
      result[k] += sign * local[2];
      result[k + 1] -= sign * local[0];
      result[k + 2] -= sign * local[1];
    }
  }
  return result;
}

Joints Hand::position() const { return read(d_->qpos, q_); }
Joints Hand::velocity() const { return read(d_->qvel, v_); }
Joints Hand::controls() const { return read(d_->ctrl, actuator_); }
Joints Hand::torque() const { return read(d_->qfrc_actuator, v_); }

bool Hand::command(const MitCommand& cmd) {
  if (!cmd.valid()) return false;
  q_des_ = cmd.q_des;
  // MuJoCo evaluates gain * ctrl + bias[0] + bias[1] * q + bias[2] * dq.
  // Keep ctrl in radians for the viewer and let implicitfast integrate damping.
  for (int i = 0; i < dofs; ++i) {
    const int a = actuator_[i];
    m_->actuator_gainprm[mjNGAIN * a] = cmd.kp[i];
    auto* bias = m_->actuator_biasprm + mjNBIAS * a;
    bias[0] = cmd.kd[i] * cmd.dq_des[i] + cmd.feed_forward[i];
    bias[1] = -cmd.kp[i];
    bias[2] = -cmd.kd[i];
  }
  return true;
}
void Hand::hold() { command(MitCommand{position()}); }
void Hand::step() {
  auto ctrl = limited(q_des_, position());
  for (int i = 0; i < dofs; ++i) d_->ctrl[actuator_[i]] = ctrl[i];
  mj_step(m_.get(), d_.get());
  // mj_step leaves world transforms at the beginning of the integration step.
  mj_forward(m_.get(), d_.get());
}
}  // namespace wave
