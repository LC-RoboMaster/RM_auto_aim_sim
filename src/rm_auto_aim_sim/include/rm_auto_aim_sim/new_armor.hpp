#pragma once

#include <mujoco/mujoco.h>

#include <array>

#include "rm_auto_aim_sim/config.hpp"

namespace rm_auto_aim_sim {

// Pose controls for the RM 2027 dot-matrix four-plate target. Same conventions as
// TargetSettings: world metres, radians and signed rad/s; heights are plate centres
// relative to the axis origin (world plate Z = center[2] + h1/h2).
struct NewArmorSettings {
  std::array<double, 3> center{-2.0, 0.0, 0.0};
  double r1 = 0.2, r2 = 0.2, h1 = 0.8, h2 = 0.8;
  double tilt = 15.0 * mjPI / 180.0;
  double angular_speed = 1.65, angle = 0;
  double light_whiteness = 0.06;
  int color = 1;          // 0 red, 1 blue.
  int number = 3;         // Robot number on all four plates: 1 (heavy), 3/4 (infantry), 7 (sentry).
};

// Standalone new-version four-plate module. Independent of legacy ArmorTarget / RuneTarget;
// only shares the same pose servo conventions, lamp colour/whiteness formula and hitbox layout.
class NewArmorTarget {
 public:
  NewArmorTarget(const Config& config, mjModel* model);
  const NewArmorSettings& Settings() const { return settings_; }
  void Configure(const NewArmorSettings& settings, mjData* data);
  void Apply(mjData* data) const;
  void Advance(double dt, mjData* data);
  void Reset(mjData* data);
  void SetLightWhiteness(double whiteness);
  // Runtime module switch. Disabled module is parked outside the arena (invisible and
  // unreachable), while its pose/appearance settings survive for re-enabling.
  bool Enabled() const { return enabled_; }
  void SetEnabled(bool enabled, mjData* data);
  static bool IsValidNumber(int number);

 private:
  void ApplyMaterials();
  bool enabled_ = true;
  mjModel* model_;
  NewArmorSettings settings_, initial_;
  int center_mocap_, qpos_, dof_;
  std::array<int, 4> bodies_{};
  std::array<int, 4> led_materials_{};  // slots for digits 1, 3, 4, 7.
};

}  // namespace rm_auto_aim_sim
