#include <cmath>
#include <iostream>
#include <stdexcept>
#include <string>

#include "rm_auto_aim_sim/engine.hpp"

namespace aim = rm_auto_aim_sim;

namespace {
void Check(bool ok, const char* reason) {
  if (!ok) throw std::runtime_error(reason);
}
bool Near(double a, double b, double eps = 1e-6) { return std::abs(a - b) < eps; }

int MatId(const mjModel* model, int digit) {
  return mj_name2id(model, mjOBJ_MATERIAL, ("new_armor_led_" + std::to_string(digit)).c_str());
}

void CheckOnlyDigitVisible(const mjModel* model, int visible_digit, int color, double whiteness) {
  for (int d : {1, 3, 4, 7}) {
    const int mid = MatId(model, d);
    Check(mid >= 0, "Missing new armor LED material");
    const auto* rgba = model->mat_rgba + 4 * mid;
    const float emission = model->mat_emission[mid];
    if (d == visible_digit) {
      Check(rgba[3] == 1.0f && emission == 1.0f, "Selected digit material must be opaque and emissive");
      const float red[3] = {1.0f, .03f, .02f};
      const float blue[3] = {.02f, .12f, 1.0f};
      const float* base = color == 0 ? red : blue;
      for (int c = 0; c < 3; ++c)
        Check(std::abs(rgba[c] - (base[c] + (1 - base[c]) * whiteness)) < 1e-5,
              "LED material colour/whiteness formula mismatch");
    } else {
      Check(rgba[3] == 0.0f && emission == 0.0f, "Unselected digit material must be hidden and dark");
    }
  }
}
}  // namespace

int main(int argc, char** argv) {
  try {
    Check(argc == 2, "Pass config YAML");
    auto config = aim::Config::Load(argv[1]);
    config.new_armor_enabled = false;  // Explicit: code fallback also false, never pollutes old scenes.
    config.projectile_pool_size = 8;
    aim::Engine engine(config);
    auto* target = engine.NewArmor();
    Check(target != nullptr, "NewArmor module missing from lab.xml");
    Check(!target->Enabled(), "NewArmor must start disabled when new_armor_enabled=false");

    // Disabled module is parked far outside the arena and has no effect on old modules.
    Check(engine.Target() != nullptr && engine.Outpost() != nullptr && engine.Rune() != nullptr,
          "Existing target modules must remain present");
    const int center_body_id = mj_name2id(engine.Model(), mjOBJ_BODY, "new_armor_center");
    const int mocap_id_0 = engine.Model()->body_mocapid[center_body_id];
    Check(engine.Data()->mocap_pos[3 * mocap_id_0] > 500.0 &&
              engine.Data()->mocap_pos[3 * mocap_id_0 + 2] < -500.0,
          "Disabled new armor must be parked outside arena at startup");
    Check(!engine.State().new_armor_enabled, "StateFrame must report new_armor_enabled=false");

    // Enable and compare kinematics against legacy four-plate ArmorTarget under identical settings.
    target->SetEnabled(true, engine.Data());
    Check(target->Enabled() && engine.State().new_armor_enabled, "Enable switch did not take effect");
    aim::TargetSettings legacy = engine.Target()->Settings();
    legacy.center = {2, 3, .1};
    legacy.r1 = .6;
    legacy.r2 = .9;
    legacy.h1 = .5;
    legacy.h2 = .8;
    legacy.tilt = 15.0 * mjPI / 180.0;
    legacy.angular_speed = 2.0;
    legacy.angle = 0.3;
    legacy.color = 1;
    engine.Target()->Configure(legacy, engine.Data());

    auto settings = target->Settings();
    settings.center = legacy.center;
    settings.r1 = legacy.r1;
    settings.r2 = legacy.r2;
    settings.h1 = legacy.h1;
    settings.h2 = legacy.h2;
    settings.tilt = legacy.tilt;
    settings.angular_speed = legacy.angular_speed;
    settings.angle = legacy.angle;
    target->Configure(settings, engine.Data());
    // Re-apply both poses after the last mj_setConst so both hinge qpos values are current.
    engine.Target()->Apply(engine.Data());
    target->Apply(engine.Data());
    mj_forward(engine.Model(), engine.Data());
    Check(engine.Model()->stat.extent == 25, "Configure changed clipping extent");

    for (int i = 0; i < 4; ++i) {
      const int b_new = mj_name2id(engine.Model(), mjOBJ_BODY, ("new_armor_" + std::to_string(i)).c_str());
      const int b_old = mj_name2id(engine.Model(), mjOBJ_BODY, ("armor_" + std::to_string(i)).c_str());
      for (int axis = 0; axis < 3; ++axis) {
        Check(Near(engine.Data()->xpos[3 * b_new + axis], engine.Data()->xpos[3 * b_old + axis]),
              "New armor plate position differs from legacy armor");
        for (int r = 0; r < 3; ++r)
          Check(Near(engine.Data()->xmat[9 * b_new + 3 * r + axis],
                     engine.Data()->xmat[9 * b_old + 3 * r + axis]),
                "New armor plate orientation differs from legacy armor");
      }
      Check(Near(engine.Data()->xmat[9 * b_new + 6], std::sin(mjPI / 12)),
            "Front normal must point 15 degrees upward");
    }
    for (int s = 0; s < 200; ++s) engine.Step();
    Check(Near(target->Settings().angle, std::remainder(0.3 + 200 * 0.0005 * 2.0, 2 * mjPI)),
          "New armor spin advance mismatch");

    // Digit switching (1/3/4/7) and colour/whiteness switches via unique materials.
    for (int i = 0; i < 4; ++i) {
      for (int digit : {1, 3, 4, 7}) {
        const int gid = mj_name2id(engine.Model(), mjOBJ_GEOM,
                                  ("new_armor_" + std::to_string(i) + "_led_" + std::to_string(digit)).c_str());
        const int mesh_id = mj_name2id(engine.Model(), mjOBJ_MESH, ("new_armor_leds_" + std::to_string(digit)).c_str());
        Check(gid >= 0 && mesh_id >= 0 && engine.Model()->geom_dataid[gid] == mesh_id,
              "Digit geom must reference its corresponding LED mesh");
        Check(engine.Model()->geom_contype[gid] == 0 && engine.Model()->geom_conaffinity[gid] == 0,
              "LED visual geoms must not collide");
      }
      const int hb = mj_name2id(engine.Model(), mjOBJ_GEOM, ("new_armor_hitbox_" + std::to_string(i)).c_str());
      Check(hb >= 0 && engine.Model()->geom_contype[hb] == 1 && engine.Model()->geom_conaffinity[hb] == 2,
            "New armor hitbox must collide with projectiles");
    }
    for (int digit : {1, 3, 4, 7}) {
      settings = target->Settings();
      settings.number = digit;
      settings.color = 0;
      settings.light_whiteness = 0.1;
      target->Configure(settings, engine.Data());
      CheckOnlyDigitVisible(engine.Model(), digit, 0, 0.1);
      settings.color = 1;
      target->Configure(settings, engine.Data());
      CheckOnlyDigitVisible(engine.Model(), digit, 1, 0.1);
    }
    settings = target->Settings();
    settings.number = 3;
    settings.color = 1;
    target->Configure(settings, engine.Data());
    target->SetLightWhiteness(0.65);
    CheckOnlyDigitVisible(engine.Model(), 3, 1, 0.65);

    // Invalid settings rejected without corrupting current settings.
    auto bad = target->Settings();
    bool threw = false;
    try {
      bad.number = 2;  // 2 is engineering sticker, not one of 2027 robot LED digits 1/3/4/7.
      target->Configure(bad, engine.Data());
    } catch (const std::runtime_error&) {
      threw = true;
    }
    Check(threw && target->Settings().number == 3, "Invalid digit 2 must be rejected");
    for (int invalid_digit : {0, 5, -1, 9}) {
      threw = false;
      try {
        bad = target->Settings();
        bad.number = invalid_digit;
        target->Configure(bad, engine.Data());
      } catch (const std::runtime_error&) {
        threw = true;
      }
      Check(threw, "Out-of-set digit must be rejected");
    }
    for (auto mutate : {0, 1, 2}) {
      auto candidate = config;
      if (mutate == 0) candidate.new_armor_number = 6;
      if (mutate == 1) candidate.new_armor_color = "green";
      if (mutate == 2) candidate.new_armor_light_whiteness = 1.5;
      bool rejected = false;
      try {
        candidate.Validate();
      } catch (const std::runtime_error&) {
        rejected = true;
      }
      Check(rejected, "Config::Validate must reject invalid new_armor parameters");
    }

    // Disable parks outside arena, preserves settings, and re-enables restoring pose.
    settings = target->Settings();
    settings.center = {4.0, -1.0, 0.2};
    settings.angle = 1.1;
    settings.angular_speed = 0.8;
    target->Configure(settings, engine.Data());
    target->SetEnabled(false, engine.Data());
    const int center_body = mj_name2id(engine.Model(), mjOBJ_BODY, "new_armor_center");
    const int mocap = engine.Model()->body_mocapid[center_body];
    Check(engine.Data()->mocap_pos[3 * mocap] > 500.0 && engine.Data()->mocap_pos[3 * mocap + 2] < -500.0,
          "Disabled new armor must park far outside arena");
    Check(Near(target->Settings().angle, 1.1) && Near(target->Settings().center[0], 4.0),
          "Disable must not erase settings");
    target->SetEnabled(true, engine.Data());
    Check(Near(engine.Data()->mocap_pos[3 * mocap], 4.0) &&
              Near(engine.Data()->mocap_pos[3 * mocap + 1], -1.0),
          "Re-enable must restore previous centre");
    target->SetEnabled(false, engine.Data());
    for (int s = 0; s < 100; ++s) engine.Step();
    Check(Near(target->Settings().angle, 1.1), "Disabled module must not spin");

    // Ballistic projectile hits on new armor hitboxes: counted in armor_hits + new_armor_plate_hits,
    // with target_type "new_armor", without touching legacy per-plate plate_hits.
    config = engine.GetConfig();
    auto pool = aim::ProjectilePool(config, engine.Model());
    pool.Reset(engine.Data());
    settings = target->Settings();
    settings.center = {5, 0, 0};
    settings.r1 = settings.r2 = .6;
    settings.h1 = settings.h2 = .8;
    settings.tilt = 15.0 * mjPI / 180.0;
    settings.angle = 0;
    settings.angular_speed = 0;
    target->SetEnabled(true, engine.Data());
    target->Configure(settings, engine.Data());
    // Also park legacy armor & rune & outpost so only new armor sits in the firing lane.
    if (engine.Target()) engine.Target()->SetEnabled(false, engine.Data());
    if (engine.Outpost()) engine.Outpost()->SetEnabled(false, engine.Data());
    if (engine.Rune()) engine.Rune()->SetEnabled(false, engine.Data());

    aim::Pose muzzle;
    muzzle.position = {3.5, 0, .8};
    auto advance = [&](int steps) {
      for (int i = 0; i < steps; ++i) {
        pool.BeforeStep(engine.Data());
        target->Apply(engine.Data());
        mj_step(engine.Model(), engine.Data());
        pool.AfterStep(engine.Data());
      }
    };
    // Plate 2 is at local (-0.6, 0, h1=0.8) -> world (4.4, 0, 0.8), facing outward -X.
    Check(pool.Spawn(engine.Data(), muzzle), "Spawn failed");
    advance(150);
    Check(pool.StatisticsShots() == 1 && pool.ArmorHits() == 1 && pool.NewArmorPlateHits()[2] == 1,
          "New armor ballistic hit not counted");
    Check(pool.PlateHits()[2] == 0 && pool.OutpostPlateHits()[0] == 0,
          "New armor hit must not increment legacy per-plate counters");
    advance(500);
    Check(pool.ArmorHits() == 1 && pool.NewArmorPlateHits()[2] == 1, "Repeated contact double-counted");
    auto events = pool.TakeHitEvents();
    bool found_new_event = false;
    for (const auto& e : events) {
      if (e.target_type == "new_armor") {
        found_new_event = true;
        Check(e.armor_hit && e.armor_index == 2 && e.geom_name == "new_armor_hitbox_2",
              "New armor HitEvent fields wrong");
      }
    }
    Check(found_new_event, "Missing new_armor HitEvent");

    // Stats epoch reset with in-flight bullets: old bullet must not pollute new epoch.
    pool.ResetStatistics();
    Check(pool.StatisticsShots() == 0 && pool.ArmorHits() == 0 &&
              pool.NewArmorPlateHits()[2] == 0,
          "Stats reset did not clear new armor counters");
    pool.Spawn(engine.Data(), muzzle);
    pool.ResetStatistics();
    advance(150);
    Check(pool.StatisticsShots() == 0 && pool.ArmorHits() == 0 && pool.NewArmorPlateHits()[2] == 0,
          "Old in-flight bullet polluted new epoch");

    // Disabled new armor cannot be hit even by shots through its former position.
    target->SetEnabled(false, engine.Data());
    pool.Reset(engine.Data());
    pool.Spawn(engine.Data(), muzzle);
    advance(200);
    Check(pool.ArmorHits() == 0 && pool.NewArmorPlateHits()[2] == 0,
          "Disabled (parked) new armor must not collect hits");

    std::cout << "PASS: new armor enable/park, pose identical to legacy four-plate, spin, digit 1/3/4/7 "
                 "material switching, red/blue/whiteness, validation, ballistic hit stats isolation, "
                 "epoch reset, disabled cannot be hit.\n";
    return 0;
  } catch (const std::exception& error) {
    std::cerr << "FAIL: " << error.what() << '\n';
    return 1;
  }
}
