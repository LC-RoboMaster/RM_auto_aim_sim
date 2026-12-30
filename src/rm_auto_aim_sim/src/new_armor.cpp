#include "rm_auto_aim_sim/new_armor.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace rm_auto_aim_sim {
namespace {
constexpr int kDigits[4] = {1, 3, 4, 7};

int Id(const mjModel* model, mjtObj type, const std::string& name) {
  const int id = mj_name2id(model, type, name.c_str());
  if (id < 0) throw std::runtime_error("New armor object missing: " + name);
  return id;
}
}  // namespace

bool NewArmorTarget::IsValidNumber(int number) {
  return number == 1 || number == 3 || number == 4 || number == 7;
}

NewArmorTarget::NewArmorTarget(const Config& config, mjModel* model) : model_(model) {
  const int center_body = Id(model, mjOBJ_BODY, "new_armor_center");
  center_mocap_ = model->body_mocapid[center_body];
  if (center_mocap_ < 0) throw std::runtime_error("new_armor_center must be a mocap body");
  const int joint = Id(model, mjOBJ_JOINT, "new_armor_spin");
  qpos_ = model->jnt_qposadr[joint];
  dof_ = model->jnt_dofadr[joint];
  for (int i = 0; i < 4; ++i)
    bodies_[i] = Id(model, mjOBJ_BODY, "new_armor_" + std::to_string(i));
  for (int slot = 0; slot < 4; ++slot)
    led_materials_[slot] =
        Id(model, mjOBJ_MATERIAL, "new_armor_led_" + std::to_string(kDigits[slot]));

  settings_.center = {config.new_armor_x, config.new_armor_y, config.new_armor_z};
  settings_.r1 = config.new_armor_r1;
  settings_.r2 = config.new_armor_r2;
  settings_.h1 = config.new_armor_h1;
  settings_.h2 = config.new_armor_h2;
  settings_.tilt = config.new_armor_tilt_deg * mjPI / 180.0;
  settings_.angular_speed = config.new_armor_angular_speed;
  settings_.angle = config.new_armor_initial_angle;
  settings_.color = config.new_armor_color == "blue" ? 1 : 0;
  settings_.light_whiteness = config.new_armor_light_whiteness;
  settings_.number = config.new_armor_number;
  if (!IsValidNumber(settings_.number))
    throw std::runtime_error("new_armor_number must be 1, 3, 4 or 7");
  initial_ = settings_;
  ApplyMaterials();
}

void NewArmorTarget::Configure(const NewArmorSettings& value, mjData* data) {
  for (double x : value.center)
    if (!std::isfinite(x)) throw std::runtime_error("New armor XYZ invalid");
  if (!std::isfinite(value.r1) || !std::isfinite(value.r2) || value.r1 < .08 || value.r2 < .08 ||
      value.r1 > 5 || value.r2 > 5 || !std::isfinite(value.h1) || !std::isfinite(value.h2) ||
      value.h1 < .08 || value.h2 < .08 || value.h1 > 5 || value.h2 > 5 ||
      !std::isfinite(value.angular_speed) || std::abs(value.angular_speed) > 30 ||
      !std::isfinite(value.angle) || !std::isfinite(value.tilt) ||
      std::abs(value.tilt) > mjPI / 3 || value.color < 0 || value.color > 1 ||
      !std::isfinite(value.light_whiteness) || value.light_whiteness < 0 ||
      value.light_whiteness > 1 || !IsValidNumber(value.number))
    throw std::runtime_error("New armor settings out of range");
  settings_ = value;
  for (int i = 0; i < 4; ++i) {
    const double phase = i * mjPI / 2;
    const double radius = i % 2 ? value.r2 : value.r1;
    auto* pos = model_->body_pos + 3 * bodies_[i];
    pos[0] = radius * std::cos(phase);
    pos[1] = radius * std::sin(phase);
    pos[2] = i % 2 ? value.h2 : value.h1;
    // Local +X is the front normal; negative Y rotation tips it toward the sky (S124: 15 deg).
    const mjtNum yaw[4] = {std::cos(phase / 2), 0, 0, std::sin(phase / 2)};
    const mjtNum tilt[4] = {std::cos(value.tilt / 2), 0, -std::sin(value.tilt / 2), 0};
    mju_mulQuat(model_->body_quat + 4 * bodies_[i], yaw, tilt);
  }
  ApplyMaterials();
  // Preserve authored scene bounds so parked modules/projectiles never move clip planes.
  const mjStatistic statistics = model_->stat;
  mj_setConst(model_, data);
  model_->stat = statistics;
  Apply(data);
  mj_forward(model_, data);
}

void NewArmorTarget::SetLightWhiteness(double whiteness) {
  if (!std::isfinite(whiteness) || whiteness < 0 || whiteness > 1)
    throw std::runtime_error("LED whiteness must be in [0,1]");
  settings_.light_whiteness = whiteness;
  ApplyMaterials();
}

void NewArmorTarget::ApplyMaterials() {
  const double base[3] = {settings_.color == 0 ? 1.0 : .02, settings_.color == 0 ? .03 : .12,
                          settings_.color == 0 ? .02 : 1.0};
  for (int slot = 0; slot < 4; ++slot) {
    auto* rgba = model_->mat_rgba + 4 * led_materials_[slot];
    if (kDigits[slot] == settings_.number) {
      for (int axis = 0; axis < 3; ++axis)
        rgba[axis] = static_cast<float>(base[axis] + (1.0 - base[axis]) * settings_.light_whiteness);
      rgba[3] = 1.0f;
      model_->mat_emission[led_materials_[slot]] = 1.0f;
    } else {
      rgba[0] = rgba[1] = rgba[2] = rgba[3] = 0.0f;
      model_->mat_emission[led_materials_[slot]] = 0.0f;
    }
  }
}

void NewArmorTarget::Apply(mjData* data) const {
  auto* center = data->mocap_pos + 3 * center_mocap_;
  if (!enabled_) {
    center[0] = 1000.0;
    center[1] = 1000.0 + 10.0 * center_mocap_;
    center[2] = -1000.0;
    data->qpos[qpos_] = settings_.angle;
    data->qvel[dof_] = 0;
    return;
  }
  std::copy(settings_.center.begin(), settings_.center.end(), center);
  data->qpos[qpos_] = settings_.angle;
  data->qvel[dof_] = settings_.angular_speed;
}

void NewArmorTarget::Advance(double dt, mjData* data) {
  if (!enabled_) return;
  settings_.angle = std::remainder(settings_.angle + dt * settings_.angular_speed, 2 * mjPI);
  Apply(data);
}

void NewArmorTarget::SetEnabled(bool enabled, mjData* data) {
  if (enabled_ == enabled) return;
  enabled_ = enabled;
  ApplyMaterials();
  Apply(data);
  mj_forward(model_, data);
}

void NewArmorTarget::Reset(mjData* data) { Configure(initial_, data); }

}  // namespace rm_auto_aim_sim
