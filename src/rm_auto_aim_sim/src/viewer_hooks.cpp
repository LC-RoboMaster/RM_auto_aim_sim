#include "rm_auto_aim_sim/viewer_hooks.hpp"

#include <GLFW/glfw3.h>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <deque>
#include <string>
#include <thread>

#include "glfw_adapter.h"
#include "rm_auto_aim_sim/sensor_worker.hpp"
#include "simulate.h"

namespace rm_auto_aim_sim {
namespace {
Engine* engine = nullptr;
SensorWorker* sensor = nullptr;
int mode_ui = 0, view_ui = 0, direction_ui = 0, plots_ui = 1;
// Right-hand menu layout. The mjuiDef definition[] table in AddViewerMenu is the single
// source of truth; every section/item access in this file goes through these constants so
// inserting an item cannot silently shift another panel's handler.
// Section order: 0 AUTO AIM LAB, 1 POWER RUNE (5 ARMS), 2 ARMOR (4 PLATES),
// 3 NEW ARMOR (4 PLATES), 4 OUTPOST (3 PLATES), 5 CAMERA / LIGHT, 6 HIT STATISTICS,
// 7 PERFORMANCE. All accesses use the section variables below, never literal indices.
constexpr int kControlSection = 0, kRuneSection = 1, kTargetSection = 2,
              kNewTargetSection = 3, kOutpostSection = 4, kCameraSection = 5,
              kStatsSection = 6, kPerformanceSection = 7;
int control_section = -1, target_section = -1, new_target_section = -1, outpost_section = -1,
    rune_section = -1;
int camera_section = -1, stats_section = -1, performance_section = -1;
// AUTO AIM LAB
constexpr int kControlModeItem = 0;
constexpr int kControlViewItem = 1;
constexpr int kControlAnglesItem = 2;
constexpr int kControlYawContinuousItem = 4;
// ARMOR (4 PLATES)
constexpr int kTargetResetHeadingItem = 8;
constexpr int kTargetGeometryItem = 9;
constexpr int kTargetNormalUpItem = 10;
constexpr int kTargetHeadingItem = 12;
constexpr int kTargetEnabledItem = 13;
// NEW ARMOR (4 PLATES)
constexpr int kNewTargetResetHeadingItem = 9;
constexpr int kNewTargetGeometryItem = 10;
constexpr int kNewTargetHeadingItem = 13;
constexpr int kNewTargetEnabledItem = 14;
// OUTPOST (3 PLATES)
constexpr int kOutpostResetHeadingItem = 9;
constexpr int kOutpostHeadingItem = 11;
constexpr int kOutpostEnabledItem = 13;
// POWER RUNE (5 ARMS)
constexpr int kRuneCenterItem = 0;
constexpr int kRuneDistanceItem = 1;
constexpr int kRuneLateralItem = 2;
constexpr int kRuneHeightItem = 3;
constexpr int kRuneHeadingItem = 4;
constexpr int kRuneSizeItem = 5;
constexpr int kRuneColorItem = 6;
constexpr int kRuneDirectionItem = 7;
constexpr int kRuneRestartItem = 8;
constexpr int kRuneResetItem = 9;
constexpr int kRuneAimItem = 10;
constexpr int kRuneLedItem = 11;
constexpr int kRuneAutoStartItem = 12;
constexpr int kRuneStrictItem = 13;
constexpr int kRuneStateItem = 14;
constexpr int kRuneGeometryItem = 15;
constexpr int kRuneEnabledItem = 16;
// CAMERA / LIGHT
constexpr int kCameraApplyIntrinsicsItem = 2;
constexpr int kCameraSceneLightItem = 3;
constexpr int kCameraBlackSkyItem = 4;
constexpr int kCameraAlbedoItem = 5;
constexpr int kCameraLedControlsItem = 6;
constexpr int kCameraStatusItem = 8;
constexpr int kCameraShaderItem = 9;
constexpr int kCameraShadowsItem = 10;
constexpr int kCameraExposureItem = 11;
constexpr int kCameraBloomItem = 12;
constexpr int kCameraLampIntensityItem = 13;
constexpr int kCameraRestoreItem = 14;
constexpr int kCameraOpacityItem = 15;
// HIT STATISTICS
constexpr int kStatsSessionItem = 0;
constexpr int kStatsArmorItem = 1;
constexpr int kStatsPoolItem = 2;
constexpr int kStatsResetItem = 3;
constexpr int kStatsShowChartsItem = 4;
constexpr int kStatsOutpostItem = 5;
constexpr int kStatsRuneHitsItem = 6;
constexpr int kStatsRuneArmsItem = 7;
constexpr int kStatsNewArmorItem = 8;
// PERFORMANCE
constexpr int kPerfCameraItem = 0;
constexpr int kPerfStagesItem = 1;
constexpr int kPerfOutputItem = 2;
constexpr int kPerfProcessItem = 3;
constexpr int kPerfShowPlotsItem = 4;
int performance_plots_ui = 0;
TargetSettings target_ui, outpost_ui;
NewArmorSettings new_target_ui;
RuneSettings rune_ui;
// Runtime module switches (the "Enabled" checkbox at the bottom of each target panel).
int target_enabled_ui = 1, outpost_enabled_ui = 0, rune_enabled_ui = 0, new_target_enabled_ui = 0;
int new_number_ui = 2, new_direction_ui = 0;
double new_speed_ui = 0, new_armor_tilt_ui = 15;
// POWER RUNE widgets that translate to RuneSettings fields (center/color/whiteness bind
// directly). Direction is explicit: 0 = CW (-1), 1 = CCW (+1), never "random". The position
// sliders are relative to the gimbal base: distance = center.x - base.x, lateral =
// center.y - base.y, height = center.z (absolute world height, matching Height [m]).
int rune_size_ui = 0, rune_direction_ui = 0, rune_auto_start_ui = 1, rune_strict_ui = 1;
double rune_heading_ui = 0;
double rune_distance_ui = 4.0, rune_lateral_ui = 0.0, rune_height_ui = 2.6;
int outpost_direction_ui = 0, yaw_continuous_ui = 1;
double outpost_speed_ui = 0, outpost_diameter_ui = .55, outpost_plane_ui = 75;
double armor_tilt_ui = 15;
CameraIntrinsics camera_ui{};
double speed_ui = 0, brightness_ui = 1, albedo_ui = 1, lamp_white_ui = 0;
int dark_sky_ui = 0;
int shader_ui = 1, shadows_ui = 0;
double projectile_opacity_ui = 1;
double exposure_ui = 1, bloom_ui = .55, lamp_intensity_ui = 4;
bool camera_was_fixed = false;
mjvCamera saved_free_camera{};
mjvFigure angles_figure{}, rate_figure{};
mjvFigure timing_figure{}, process_figure{};
struct Sample {
  double time, pitch, yaw, rate;
};
std::deque<Sample> history;
struct PerfSample {
  double time, render, transfer, readback, publish, cpu, rss;
};
std::deque<PerfSample> perf_history;
double last_perf_sample = -1;
double last_sample = -1;
double last_rune_readout = -1;
std::uint64_t epoch = 0;

bool FirstPerson(const mujoco::Simulate* sim) {
  return sim->cam.type == mjCAMERA_FIXED && sim->cam.fixedcamid == engine->CameraId();
}
void ChangeView(mujoco::Simulate* sim, bool update_ui = true) {
  if (view_ui == 1) {
    if (sim->cam.type == mjCAMERA_FREE) saved_free_camera = sim->cam;
    sim->cam.type = mjCAMERA_FIXED;
    sim->cam.fixedcamid = engine->CameraId();
    sim->camera = engine->CameraId() + 2;
    camera_was_fixed = true;
  } else {
    sim->cam = saved_free_camera;
    sim->cam.type = mjCAMERA_FREE;
    sim->camera = 0;
    camera_was_fixed = false;
  }
  if (!update_ui) return;  // Initial menus are resized and drawn by the caller.
  mjui_update(-1, -1, &sim->ui0, &sim->uistate, &sim->platform_ui->mjr_context());
  if (control_section >= 0)
    mjui_update(control_section, kControlViewItem, &sim->ui1, &sim->uistate,
                &sim->platform_ui->mjr_context());
}
void Color(float* to, float r, float g, float b) {
  to[0] = r;
  to[1] = g;
  to[2] = b;
}
void Theme(mjUI& ui) {
  auto& c = ui.color;
  Color(c.master, .055f, .065f, .085f);
  Color(c.sectpane, .085f, .10f, .13f);
  Color(c.secttitle, .12f, .15f, .19f);
  Color(c.secttitle2, .12f, .15f, .19f);
  Color(c.separator, .10f, .12f, .16f);
  Color(c.separator2, .10f, .12f, .16f);
  Color(c.button, .13f, .26f, .34f);
  Color(c.select, .15f, .23f, .30f);
  Color(c.select2, .10f, .15f, .20f);
  Color(c.edit, .12f, .15f, .19f);
  Color(c.slider, .10f, .17f, .21f);
  Color(c.slider2, .22f, .72f, .72f);
  Color(c.check, .22f, .72f, .72f);
  Color(c.thumb, .25f, .33f, .39f);
  Color(c.fontactive, .89f, .94f, .97f);
  Color(c.fontinactive, .42f, .50f, .57f);
  ui.spacing.total = 330;
  ui.spacing.label = 130;
  ui.spacing.section = 8;
  ui.spacing.cornersect = 0;
  ui.spacing.cornersep = 0;
}
void Figure(mjvFigure& fig, const char* title, const char* label) {
  mjv_defaultFigure(&fig);
  std::snprintf(fig.title, sizeof(fig.title), "%s", title);
  std::snprintf(fig.xlabel, sizeof(fig.xlabel), "%s", label);
  std::strcpy(fig.yformat, "%.2f");
  fig.flg_legend = 1;
  fig.flg_extend = 0;
  fig.flg_symmetric = 0;
  fig.gridsize[0] = 4;
  fig.gridsize[1] = 4;
  fig.figurergba[0] = .055f;
  fig.figurergba[1] = .065f;
  fig.figurergba[2] = .085f;
  fig.figurergba[3] = .94f;
  Color(fig.panergba, .085f, .10f, .13f);
  Color(fig.gridrgb, .20f, .25f, .30f);
  Color(fig.linergb[0], .25f, .85f, .80f);
  Color(fig.linergb[1], .95f, .65f, .28f);
}
void Error(mujoco::Simulate* sim, const char* message) {
  if (camera_section < 0) return;
  auto& text = sim->ui1.sect[camera_section].item[kCameraStatusItem].multi;
  std::snprintf(text.name[0], mjMAXUINAME, "%s", message);
}
void RestoreCameraLook(mujoco::Simulate* sim) {
  const auto& config = engine->GetConfig();
  brightness_ui = config.lighting_brightness;
  dark_sky_ui = config.dark_sky;
  albedo_ui = config.environment_albedo;
  lamp_white_ui = config.armor_light_whiteness;
  shader_ui = config.camera_shader;
  shadows_ui = config.camera_shadows;
  exposure_ui = config.camera_exposure;
  bloom_ui = config.camera_bloom;
  lamp_intensity_ui = config.camera_lamp_intensity;
  projectile_opacity_ui = config.camera_projectile_opacity;
  if (sensor) sensor->SetProjectileOpacity(projectile_opacity_ui);
  engine->SetBrightness(brightness_ui);
  engine->Environment().SetDarkSky(dark_sky_ui != 0);
  engine->Environment().SetAlbedo(albedo_ui);
  if (engine->Target()) {
    engine->Target()->SetLightWhiteness(lamp_white_ui);
    target_ui.light_whiteness = lamp_white_ui;
  }
  if (engine->Outpost()) {
    engine->Outpost()->SetLightWhiteness(config.outpost_light_whiteness);
    outpost_ui.light_whiteness = config.outpost_light_whiteness;
  }
  if (engine->Rune()) {
    engine->Rune()->SetLightWhiteness(config.rune_light_whiteness);
    rune_ui.light_whiteness = config.rune_light_whiteness;
  }
  if (engine->NewArmor()) {
    engine->NewArmor()->SetLightWhiteness(config.new_armor_light_whiteness);
    new_target_ui.light_whiteness = config.new_armor_light_whiteness;
    if (new_target_section >= 0)
      mjui_update(new_target_section, -1, &sim->ui1, &sim->uistate,
                  &sim->platform_ui->mjr_context());
  }
  if (sensor)
    sensor->SetRendering(shader_ui != 0, shadows_ui != 0, exposure_ui,
                         bloom_ui, lamp_intensity_ui);
  Error(sim, "YAML camera look restored");
}

// ---------------------------------------------------------------------------
// NEW ARMOR (4 PLATES) helpers
// ---------------------------------------------------------------------------
int NumberIndexFromValue(int number) {
  switch (number) {
    case 1: return 0;
    case 3: return 1;
    case 4: return 2;
    case 7: return 3;
    default: return 1;  // 3 (infantry) fallback
  }
}
int NumberValueFromIndex(int index) {
  constexpr int kNumbers[4] = {1, 3, 4, 7};
  return index >= 0 && index < 4 ? kNumbers[index] : 3;
}
void SyncNewTargetUiFromSettings() {
  if (engine && engine->NewArmor()) new_target_ui = engine->NewArmor()->Settings();
  new_target_enabled_ui = engine && engine->NewArmor() && engine->NewArmor()->Enabled() ? 1 : 0;
  new_number_ui = NumberIndexFromValue(new_target_ui.number);
  new_speed_ui = std::abs(new_target_ui.angular_speed);
  new_direction_ui = new_target_ui.angular_speed < 0 ? 1 : 0;
  new_armor_tilt_ui = new_target_ui.tilt * 180.0 / mjPI;
}

// ---------------------------------------------------------------------------
// POWER RUNE panel helpers
// ---------------------------------------------------------------------------
// Assemble RuneSettings from the POWER RUNE widgets plus the live settings. Rule durations,
// seed and the startup activation count have no widgets and are preserved from Settings().
// The Direction select is always explicit CW/CCW, so Configure() never receives "random".
RuneSettings RuneSettingsFromUi() {
  RuneSettings settings = engine && engine->Rune() ? engine->Rune()->Settings() : rune_ui;
  settings.center = rune_ui.center;
  settings.heading = rune_heading_ui;
  settings.big = rune_size_ui != 0;
  settings.direction = rune_direction_ui ? 1 : -1;
  settings.color = rune_ui.color;
  settings.light_whiteness = rune_ui.light_whiteness;
  settings.auto_start = rune_auto_start_ui != 0;
  settings.wrong_hit_fails = rune_strict_ui != 0;
  return settings;
}

// Position sliders are relative to the gimbal base so the rune can be pulled into the camera
// view: distance = center.x - base.x, lateral = center.y - base.y, height = center.z (world
// height). Moving the base with WASD does not drag the rune; the sliders resync from
// center - base on the next rune edit, Reset or viewer reset. Clamping only affects display.
void SyncRunePositionFromCenter() {
  const std::array<double, 3> base =
      engine ? engine->State().base.position : std::array<double, 3>{-5.0, 0.0, 0.65};
  rune_distance_ui = std::clamp(rune_ui.center[0] - base[0], 1.0, 10.0);
  rune_lateral_ui = std::clamp(rune_ui.center[1] - base[1], -6.0, 6.0);
  rune_height_ui = std::clamp(rune_ui.center[2], 0.3, 4.5);
}

// Mirror the live RuneSettings (possibly normalized by Configure/Reset) back into the
// widgets. Called after every rune edit and after a viewer reset / history rewind.
void SyncRuneUiFromSettings() {
  if (engine && engine->Rune()) rune_ui = engine->Rune()->Settings();
  rune_heading_ui = rune_ui.heading;
  rune_size_ui = rune_ui.big ? 1 : 0;
  rune_direction_ui = rune_ui.direction > 0 ? 1 : 0;
  rune_auto_start_ui = rune_ui.auto_start ? 1 : 0;
  rune_strict_ui = rune_ui.wrong_hit_fails ? 1 : 0;
  SyncRunePositionFromCenter();
}

const char* RuneStateLabel(RuneState state) {
  switch (state) {
    case RuneState::kInactive: return "Inactive";
    case RuneState::kActivating: return "Activating";
    case RuneState::kActivated: return "Activated";
    case RuneState::kFailed: return "Failed";
  }
  return "Unknown";
}

const char* ArmLabel(int arm) {
  switch (arm) {
    case 0: return "0";
    case 1: return "1";
    case 2: return "2";
    case 3: return "3";
    case 4: return "4";
    default: return "-";
  }
}

// Shorten a RuneSnapshot outcome for the readout so every line stays within 20 characters.
// "wrong_blade" is the Rust FUNNY ignored hit while the rune keeps activating, and the
// strict-rule failure reason once the rune actually entered Failed.
const char* ShortOutcome(const std::string& outcome, RuneState state) {
  if (outcome.empty()) return "-";
  if (outcome == "target_timeout") return "timeout";
  if (outcome == "global_timeout") return "global timeout";
  if (outcome == "wrong_blade")
    return state == RuneState::kFailed ? "wrong target" : "ignored hit";
  if (outcome == "outside_detection") return "outside det.";
  if (outcome == "activated_state") return "act. state";
  return outcome.c_str();
}

// Refresh the 10-line POWER RUNE state readout. Labels are ASCII because the UI has no CJK
// font. At the default 1280x720 window the STATIC value column shows about 21 characters, so
// every line is kept within 20 characters (the mjMAXUINAME=40 slot is not the visible limit).
// Rust-style hit feedback has no blackout gap and no hit flash, so the state line carries no
// marker and the detection line carries no flash arm.
void UpdateRuneReadout(mujoco::Simulate* sim, const RuneSnapshot& rune) {
  auto& text = sim->ui1.sect[rune_section].item[kRuneStateItem].multi;
  // 0: state (the Size select above shows small/big)
  std::snprintf(text.name[0], mjMAXUINAME, "State: %s", RuneStateLabel(rune.state));
  // 1: completed groups and accepted hits
  std::snprintf(text.name[1], mjMAXUINAME, "Prog %d/5 hits %d", rune.progress, rune.hits);
  // 2: ring scores, last four; ".." marks older rings that no longer fit the column
  std::string rings = "-";
  if (!rune.rings.empty()) {
    rings.clear();
    const std::size_t first = rune.rings.size() > 4 ? rune.rings.size() - 4 : 0;
    if (first > 0) rings = "..";
    for (std::size_t i = first; i < rune.rings.size(); ++i) {
      if (i != first) rings += ' ';
      rings += std::to_string(rune.rings[i]);
    }
  }
  std::snprintf(text.name[2], mjMAXUINAME, "Rings %s", rings.c_str());
  // 3: average ring score and signed instantaneous angular speed
  if (rune.hits > 0)
    std::snprintf(text.name[3], mjMAXUINAME, "Avg %.2f spd %+.2f", rune.average_ring,
                  rune.angular_speed);
  else
    std::snprintf(text.name[3], mjMAXUINAME, "Avg - spd %+.2f", rune.angular_speed);
  // 4: highlighted targets (slots A/B; "-" when unused)
  std::snprintf(text.name[4], mjMAXUINAME, "Targets A%s B%s", ArmLabel(rune.targets[0]),
                ArmLabel(rune.targets[1]));
  // 5: primary 2.5 s hit window and big secondary 1.0 s window
  if (rune.state == RuneState::kActivating) {
    if (rune.secondary_remaining > 0)
      std::snprintf(text.name[5], mjMAXUINAME, "Win %.2f  Sec %.2f", rune.target_remaining,
                    rune.secondary_remaining);
    else
      std::snprintf(text.name[5], mjMAXUINAME, "Win %.2f  Sec -", rune.target_remaining);
  } else {
    std::snprintf(text.name[5], mjMAXUINAME, "Win -  Sec -");
  }
  // 6: global 20 s activation window
  if (rune.state == RuneState::kActivating)
    std::snprintf(text.name[6], mjMAXUINAME, "Global %.2f", rune.global_remaining);
  else
    std::snprintf(text.name[6], mjMAXUINAME, "Global -");
  // 7: effective detection radius (big shrink 150/105/60 mm); Rust feedback has no flash arm
  std::snprintf(text.name[7], mjMAXUINAME, "Det %.3fm", rune.detection_radius);
  // 8: cumulative big activations (drives the radius shrink) and total activations
  std::snprintf(text.name[8], mjMAXUINAME, "Count %d/2  runs %d", rune.activation_count,
                rune.total_activations);
  // 9: last outcome, using short names for the long rule reasons
  std::snprintf(text.name[9], mjMAXUINAME, "Last: %s", ShortOutcome(rune.last_outcome, rune.state));
}
}  // namespace

void BindViewerEngine(Engine* value) { engine = value; }
void BindViewerSensor(SensorWorker* value) { sensor = value; }
bool HasViewerEngine() { return engine != nullptr; }

void AddViewerMenu(mujoco::Simulate* sim) {
  if (!engine) return;
  mode_ui = static_cast<int>(engine->State().mode);
  view_ui = engine->GetConfig().initial_view == "gimbal" ? 1 : 0;
  plots_ui = engine->GetConfig().show_charts;
  performance_plots_ui = engine->GetConfig().show_perf_plots;
  camera_was_fixed = false;
  saved_free_camera = sim->cam;
  if (saved_free_camera.type != mjCAMERA_FREE)
    mjv_defaultFreeCamera(engine->Model(), &saved_free_camera);
  if (engine->Target()) target_ui = engine->Target()->Settings();
  if (engine->Outpost()) outpost_ui = engine->Outpost()->Settings();
  if (engine->NewArmor()) new_target_ui = engine->NewArmor()->Settings();
  if (engine->Rune()) rune_ui = engine->Rune()->Settings();
  SyncNewTargetUiFromSettings();
  SyncRuneUiFromSettings();
  target_enabled_ui = engine->Target() && engine->Target()->Enabled() ? 1 : 0;
  outpost_enabled_ui = engine->Outpost() && engine->Outpost()->Enabled() ? 1 : 0;
  rune_enabled_ui = engine->Rune() && engine->Rune()->Enabled() ? 1 : 0;
  // The default orbit camera sits ~37 m out (statistic extent 25), where the rune is a tiny
  // speck at launch. When the rune exists and the initial view is Orbit, frame it head-on:
  // the face normal is world -X at heading 0, so azimuth = heading puts the camera in front
  // of the face looking +X. lookat z=1.9 keeps rune (z 2.6) and armor (z ~0.8) in frame.
  // Storing the pose in saved_free_camera makes F/Gimbal -> Orbit restore this framing.
  if (engine->Rune() && view_ui == 0) {
    const auto& center = rune_ui.center;
    saved_free_camera.type = mjCAMERA_FREE;
    saved_free_camera.lookat[0] = center[0];
    saved_free_camera.lookat[1] = center[1];
    saved_free_camera.lookat[2] = center[2] > 2.2 ? 1.9 : center[2] - 0.2;
    saved_free_camera.distance = 6.0;
    saved_free_camera.azimuth = rune_ui.heading * 180.0 / mjPI;
    saved_free_camera.elevation = -10.0;
    sim->cam = saved_free_camera;
  }
  outpost_diameter_ui = 2 * outpost_ui.r1;
  outpost_plane_ui = 90 + outpost_ui.tilt * 180 / mjPI;
  outpost_speed_ui = std::abs(outpost_ui.angular_speed);
  outpost_direction_ui = outpost_ui.angular_speed < 0;
  armor_tilt_ui = target_ui.tilt * 180 / mjPI;
  yaw_continuous_ui = engine->YawContinuous();
  speed_ui = std::abs(target_ui.angular_speed);
  direction_ui = target_ui.angular_speed < 0 ? 1 : 0;
  camera_ui = engine->Intrinsics();
  brightness_ui = engine->Brightness();
  albedo_ui = engine->Environment().Albedo();
  dark_sky_ui = engine->Environment().DarkSky() ? 1 : 0;
  lamp_white_ui = target_ui.light_whiteness;
  const auto& camera_config = engine->GetConfig();
  shader_ui = camera_config.camera_shader;
  shadows_ui = camera_config.camera_shadows;
  exposure_ui = camera_config.camera_exposure;
  bloom_ui = camera_config.camera_bloom;
  lamp_intensity_ui = camera_config.camera_lamp_intensity;
  projectile_opacity_ui = camera_config.camera_projectile_opacity;
  history.clear();
  perf_history.clear();
  last_perf_sample = -1;
  last_sample = -1;
  last_rune_readout = -1;
  epoch = engine->State().statistics_epoch;
  Figure(angles_figure, "Gimbal angles [rad]", "seconds ago");
  std::strcpy(angles_figure.linename[0], "pitch");
  std::strcpy(angles_figure.linename[1], "yaw");
  Figure(rate_figure, "Armor hit rate [%]", "seconds ago");
  std::strcpy(rate_figure.linename[0], "cumulative %");
  Figure(timing_figure, "Camera stages [ms]", "seconds ago");
  std::strcpy(timing_figure.linename[0], "GPU render");
  std::strcpy(timing_figure.linename[1], "GPU transfer");
  std::strcpy(timing_figure.linename[2], "PBO map/copy");
  std::strcpy(timing_figure.linename[3], "ROS publish");
  Color(timing_figure.linergb[2], .6f, .7f, .95f);
  Color(timing_figure.linergb[3], .9f, .45f, .75f);
  Figure(process_figure, "Process load", "seconds ago");
  std::strcpy(process_figure.linename[0], "CPU % (one core)");
  std::strcpy(process_figure.linename[1], "RSS MiB");
  // The laboratory controls replace the native right-hand joint sliders. The
  // native left panel stays available with Tab for debugging/solver settings.
  sim->ui1.nsect = 0;
  control_section = kControlSection;
  target_section = kTargetSection;
  new_target_section = kNewTargetSection;
  outpost_section = kOutpostSection;
  rune_section = kRuneSection;
  camera_section = kCameraSection;
  stats_section = kStatsSection;
  performance_section = kPerformanceSection;
  mjuiDef definition[] = {
      {mjITEM_SECTION, "AUTO AIM LAB", 1},
      {mjITEM_SELECT, "Control mode", 1, &mode_ui, "MANUAL\nAUTO (ROS2)"},
      {mjITEM_SELECT, "Camera view", 1, &view_ui, "Orbit\nGimbal"},
      {mjITEM_STATIC, "Angles [rad]", 1, nullptr, "Pitch 0.000\nYaw 0.000"},
      {mjITEM_STATIC, "Keys", 1, nullptr, "WASD move / QE up\nArrows / RMB aim\nF view / LMB fire"},
      {mjITEM_CHECKINT, "Continuous yaw", 1, &yaw_continuous_ui},
      {mjITEM_SECTION, "POWER RUNE (5 ARMS)", 1},
      {mjITEM_EDITNUM, "Center XYZ [m]", 1, rune_ui.center.data(), "3"},
      {mjITEM_SLIDERNUM, "Distance [m]", 1, &rune_distance_ui, "1.0 10.0"},
      {mjITEM_SLIDERNUM, "Lateral [m]", 1, &rune_lateral_ui, "-6.0 6.0"},
      {mjITEM_SLIDERNUM, "Height [m]", 1, &rune_height_ui, "0.3 4.5"},
      {mjITEM_SLIDERNUM, "Heading [rad]", 1, &rune_heading_ui, "-3.14159 3.14159"},
      {mjITEM_SELECT, "Size", 1, &rune_size_ui, "Small\nBig"},
      {mjITEM_SELECT, "Color", 1, &rune_ui.color, "Red\nBlue"},
      {mjITEM_SELECT, "Direction", 1, &rune_direction_ui, "CW\nCCW"},
      {mjITEM_BUTTON, "Restart run", 1},
      {mjITEM_BUTTON, "Reset rune", 1},
      {mjITEM_BUTTON, "Aim at rune", 1},
      {mjITEM_SLIDERNUM, "LED white mix", 1, &rune_ui.light_whiteness, "0 1"},
      {mjITEM_CHECKINT, "Auto start", 1, &rune_auto_start_ui},
      {mjITEM_CHECKINT, "Strict rules", 1, &rune_strict_ui},
      {mjITEM_STATIC, "State", 1, nullptr,
       "State: -\nProg 0/5 hits 0\nRings -\nAvg - spd +0.00\nTargets A- B-\nWin -  Sec -\n"
       "Global -\nDet 0.150m\nCount 0/2  runs 0\nLast: -"},
      {mjITEM_STATIC, "Geometry", 1, nullptr, "5 arms / 72 deg\nR 0.70 m, target 308\nRMUC 2027 rules"},
      {mjITEM_CHECKINT, "Enabled", 1, &rune_enabled_ui},
      {mjITEM_SECTION, "ARMOR (4 PLATES)", 1},
      {mjITEM_EDITNUM, "Center XYZ [m]", 1, target_ui.center.data(), "3"},
      {mjITEM_SLIDERNUM, "r1 [m]", 1, &target_ui.r1, "0.08 5"},
      {mjITEM_SLIDERNUM, "r2 [m]", 1, &target_ui.r2, "0.08 5"},
      {mjITEM_SLIDERNUM, "h1 [m]", 1, &target_ui.h1, "0.08 5"},
      {mjITEM_SLIDERNUM, "h2 [m]", 1, &target_ui.h2, "0.08 5"},
      {mjITEM_SELECT, "Color", 1, &target_ui.color, "Red\nBlue"},
      {mjITEM_SLIDERNUM, "Speed [rad/s]", 1, &speed_ui, "0 30"},
      {mjITEM_SELECT, "Direction", 1, &direction_ui, "CCW (+Z)\nCW (-Z)"},
      {mjITEM_BUTTON, "Reset heading", 1},
      {mjITEM_STATIC, "Geometry", 1, nullptr, "Pairs: 0,2 / 1,3\nZ + h1/h2 [m]\nNormal up 15 deg"},
      {mjITEM_SLIDERNUM, "Normal up [deg]", 1, &armor_tilt_ui, "-60 60"},
      {mjITEM_SLIDERNUM, "LED white mix", 1, &lamp_white_ui, "0 1"},
      {mjITEM_EDITNUM, "Heading [rad]", 1, &target_ui.angle, "1"},
      {mjITEM_CHECKINT, "Enabled", 1, &target_enabled_ui},
      {mjITEM_SECTION, "NEW ARMOR (4 PLATES)", 1},
      {mjITEM_EDITNUM, "Center XYZ [m]", 1, new_target_ui.center.data(), "3"},
      {mjITEM_SLIDERNUM, "r1 [m]", 1, &new_target_ui.r1, "0.08 5"},
      {mjITEM_SLIDERNUM, "r2 [m]", 1, &new_target_ui.r2, "0.08 5"},
      {mjITEM_SLIDERNUM, "h1 [m]", 1, &new_target_ui.h1, "0.08 5"},
      {mjITEM_SLIDERNUM, "h2 [m]", 1, &new_target_ui.h2, "0.08 5"},
      {mjITEM_SELECT, "Color", 1, &new_target_ui.color, "Red\nBlue"},
      {mjITEM_SELECT, "Number", 1, &new_number_ui, "1\n3\n4\n7"},
      {mjITEM_SLIDERNUM, "Speed [rad/s]", 1, &new_speed_ui, "0 30"},
      {mjITEM_SELECT, "Direction", 1, &new_direction_ui, "CCW (+Z)\nCW (-Z)"},
      {mjITEM_BUTTON, "Reset heading", 1},
      {mjITEM_STATIC, "Geometry", 1, nullptr, "Pairs: 0,2 / 1,3\nZ + h1/h2 [m]\nNormal up 15 deg"},
      {mjITEM_SLIDERNUM, "Normal up [deg]", 1, &new_armor_tilt_ui, "-60 60"},
      {mjITEM_SLIDERNUM, "LED white mix", 1, &new_target_ui.light_whiteness, "0 1"},
      {mjITEM_EDITNUM, "Heading [rad]", 1, &new_target_ui.angle, "1"},
      {mjITEM_CHECKINT, "Enabled", 1, &new_target_enabled_ui},
      {mjITEM_SECTION, "OUTPOST (3 PLATES)", 1},
      {mjITEM_EDITNUM, "Center XYZ [m]", 1, outpost_ui.center.data(), "3"},
      {mjITEM_SLIDERNUM, "Diameter [m]", 1, &outpost_diameter_ui, "0.16 10"},
      {mjITEM_SLIDERNUM, "Height 0 [m]", 1, &outpost_ui.h1, "0.08 5"},
      {mjITEM_SLIDERNUM, "Height 1 [m]", 1, &outpost_ui.h2, "0.08 5"},
      {mjITEM_SLIDERNUM, "Height 2 [m]", 1, &outpost_ui.h3, "0.08 5"},
      {mjITEM_SLIDERNUM, "Plane / floor [deg]", 1, &outpost_plane_ui, "30 90"},
      {mjITEM_SELECT, "Color", 1, &outpost_ui.color, "Red\nBlue"},
      {mjITEM_SLIDERNUM, "Speed [rad/s]", 1, &outpost_speed_ui, "0 30"},
      {mjITEM_SELECT, "Direction", 1, &outpost_direction_ui, "CCW (+Z)\nCW (-Z)"},
      {mjITEM_BUTTON, "Reset heading", 1},
      {mjITEM_SLIDERNUM, "LED white mix", 1, &outpost_ui.light_whiteness, "0 1"},
      {mjITEM_EDITNUM, "Heading [rad]", 1, &outpost_ui.angle, "1"},
      {mjITEM_STATIC, "Geometry", 1, nullptr, "120 deg spacing\nPlate centre heights\nNormal faces out/down"},
      {mjITEM_CHECKINT, "Enabled", 1, &outpost_enabled_ui},
      {mjITEM_SECTION, "CAMERA / LIGHT", 0},
      {mjITEM_EDITNUM, "fx / fy [px]", 1, &camera_ui.fx, "2 1 100000 1 100000"},
      {mjITEM_EDITNUM, "cx / cy [px]", 1, &camera_ui.cx, "2"},
      {mjITEM_BUTTON, "Apply intrinsics", 1},
      {mjITEM_SLIDERNUM, "Scene light", 1, &brightness_ui, "0 3"},
      {mjITEM_CHECKINT, "Black sky", 1, &dark_sky_ui},
      {mjITEM_SLIDERNUM, "Floor / scene color", 1, &albedo_ui, "0 1"},
      {mjITEM_STATIC, "LED controls", 1, nullptr, "See ARMOR / OUTPOST / RUNE"},
      {mjITEM_STATIC, "Camera model", 1, nullptr, "Rectified pinhole RGB\nK alters projection"},
      {mjITEM_STATIC, "Status", 1, nullptr, "Ready"},
      {mjITEM_CHECKINT, "Shader camera", 1, &shader_ui},
      {mjITEM_CHECKINT, "Shadows", 1, &shadows_ui},
      {mjITEM_SLIDERNUM, "Exposure", 1, &exposure_ui, "0.1 8"},
      {mjITEM_SLIDERNUM, "Halo strength", 1, &bloom_ui, "0 2"},
      {mjITEM_SLIDERNUM, "LED HDR brightness", 1, &lamp_intensity_ui, "0 20"},
      {mjITEM_BUTTON, "Restore YAML look", 1},
      {mjITEM_SLIDERNUM, "ROS bullet opacity", 1, &projectile_opacity_ui, "0 1"},
      {mjITEM_SECTION, "HIT STATISTICS", 1},
      {mjITEM_STATIC, "Session", 1, nullptr, "Fired 0\nArmor hits 0\nHit rate 0.00%"},
      {mjITEM_STATIC, "Armor 0/1/2/3", 1, nullptr, "0 / 0 / 0 / 0"},
      {mjITEM_STATIC, "Pool", 1, nullptr, "Active 0\nDropped 0"},
      {mjITEM_BUTTON, "Reset statistics", 1},
      {mjITEM_CHECKINT, "Show charts", 1, &plots_ui},
      {mjITEM_STATIC, "Outpost 0/1/2", 1, nullptr, "0 / 0 / 0"},
      {mjITEM_STATIC, "Rune hits / rate", 1, nullptr, "Hits 0  rate 0.0%\nContacts 0  rej 0"},
      {mjITEM_STATIC, "Rune arms 0-4", 1, nullptr, "0 / 0 / 0 / 0 / 0"},
      {mjITEM_STATIC, "New armor 0/1/2/3", 1, nullptr, "0 / 0 / 0 / 0"},
      {mjITEM_SECTION, "PERFORMANCE", 1},
      {mjITEM_STATIC, "Camera", 1, nullptr, "Publish FPS 0\nCapture FPS 0\nLatency 0 ms\nGPU drops 0\nPublish drops 0"},
      {mjITEM_STATIC, "Stages", 1, nullptr, "Snapshot 0 ms\nScene 0 ms\nGPU render 0 ms\nRender submit 0 ms"},
      {mjITEM_STATIC, "Output", 1, nullptr, "GPU transfer 0 ms\nPBO map/copy 0 ms\nROS publish 0 ms"},
      {mjITEM_STATIC, "Process", 1, nullptr, "CPU 0% (100%=1 core)\nRSS 0 MiB\nRender buffers ~0 MiB"},
      {mjITEM_CHECKINT, "Show perf plots", 1, &performance_plots_ui},
      {mjITEM_END}};
  mjui_add(&sim->ui1, definition);
  // All three target modules are compiled in and toggled live from their panels. Only a
  // scene that does not contain the corresponding bodies has nothing to control, so grey it out.
  for (int section : {target_section, new_target_section, outpost_section, rune_section}) {
    if ((section == target_section && engine->Target()) ||
        (section == new_target_section && engine->NewArmor()) ||
        (section == outpost_section && engine->Outpost()) ||
        (section == rune_section && engine->Rune())) continue;
    auto& group = sim->ui1.sect[section];
    for (int i = 0; i < group.nitem; ++i) group.item[i].state = 0;
  }
  Theme(sim->ui0);
  Theme(sim->ui1);
  sim->ui0_enable = 0;
  sim->ui1_enable = 1;
  sim->info = 0;
  // Hitbox proxies are invisible in the camera and normal viewer, but still collide.
  sim->opt.geomgroup[3] = 0;
  std::snprintf(sim->ui1.sect[target_section].item[kTargetGeometryItem].multi.name[2], mjMAXUINAME,
                "Normal up %.1f deg", target_ui.tilt * 180.0 / mjPI);
  std::snprintf(sim->ui1.sect[new_target_section].item[kNewTargetGeometryItem].multi.name[2],
                mjMAXUINAME, "Normal up %.1f deg", new_target_ui.tilt * 180.0 / mjPI);
  ChangeView(sim, false);
}

bool HandleViewerMenu(mujoco::Simulate* sim, const mjuiItem* item) {
  if (!engine || !item) return false;
  try {
    if (item->sectionid == control_section) {
      if (item->itemid == kControlModeItem) engine->SetMode(static_cast<ControlMode>(mode_ui));
      if (item->itemid == kControlViewItem) ChangeView(sim);
      if (item->itemid == kControlYawContinuousItem)
        engine->SetYawContinuous(yaw_continuous_ui != 0);
    } else if (item->sectionid == target_section && engine->Target()) {
      if (item->itemid == kTargetEnabledItem)
        engine->Target()->SetEnabled(target_enabled_ui != 0, engine->Data());
      if (item->itemid != kTargetHeadingItem)
        target_ui.angle =
            item->itemid == kTargetResetHeadingItem ? 0 : engine->Target()->Settings().angle;
      target_ui.tilt = armor_tilt_ui * mjPI / 180;
      target_ui.light_whiteness = lamp_white_ui;
      target_ui.angular_speed = direction_ui ? -speed_ui : speed_ui;
      engine->Target()->Configure(target_ui, engine->Data());
      std::snprintf(sim->ui1.sect[target_section].item[kTargetGeometryItem].multi.name[2],
                    mjMAXUINAME,
                    "Normal up %.1f deg", armor_tilt_ui);
    } else if (item->sectionid == new_target_section && engine->NewArmor()) {
      if (item->itemid == kNewTargetEnabledItem)
        engine->NewArmor()->SetEnabled(new_target_enabled_ui != 0, engine->Data());
      if (item->itemid != kNewTargetHeadingItem)
        new_target_ui.angle =
            item->itemid == kNewTargetResetHeadingItem
                ? 0
                : engine->NewArmor()->Settings().angle;
      new_target_ui.tilt = new_armor_tilt_ui * mjPI / 180;
      new_target_ui.angular_speed = new_direction_ui ? -new_speed_ui : new_speed_ui;
      new_target_ui.number = NumberValueFromIndex(new_number_ui);
      engine->NewArmor()->Configure(new_target_ui, engine->Data());
      std::snprintf(sim->ui1.sect[new_target_section].item[kNewTargetGeometryItem].multi.name[2],
                    mjMAXUINAME, "Normal up %.1f deg", new_armor_tilt_ui);
    } else if (item->sectionid == outpost_section && engine->Outpost()) {
      if (item->itemid == kOutpostEnabledItem)
        engine->Outpost()->SetEnabled(outpost_enabled_ui != 0, engine->Data());
      if (item->itemid != kOutpostHeadingItem)
        outpost_ui.angle =
            item->itemid == kOutpostResetHeadingItem ? 0 : engine->Outpost()->Settings().angle;
      outpost_ui.r1 = outpost_ui.r2 = outpost_diameter_ui / 2;
      outpost_ui.tilt = (outpost_plane_ui - 90) * mjPI / 180;
      outpost_ui.angular_speed = outpost_direction_ui ? -outpost_speed_ui : outpost_speed_ui;
      engine->Outpost()->Configure(outpost_ui, engine->Data());
    } else if (item->sectionid == rune_section && engine->Rune()) {
      if (item->itemid == kRuneEnabledItem) {
        engine->Rune()->SetEnabled(rune_enabled_ui != 0, engine->Data());
      } else if (item->itemid == kRuneRestartItem) {
        engine->Rune()->Trigger(engine->Data());
      } else if (item->itemid == kRuneResetItem) {
        // Full reset: startup settings, cumulative activation count, state and hit stats.
        engine->Rune()->Reset(engine->Data());
        SyncRuneUiFromSettings();
        rune_enabled_ui = engine->Rune()->Enabled() ? 1 : 0;
      } else if (item->itemid == kRuneAimItem) {
        // Gimbal-only convenience: aim the camera/barrel at the rune centre. Does not change
        // rune state, mode or fire; the next fresh AUTO-mode ROS angle command overrides it.
        engine->AimGimbalAt(engine->Rune()->Settings().center);
      } else {
        // Position sliders are offsets from the current gimbal base; Center XYZ edits the
        // world centre directly. Both feed Configure, then Sync recomputes the sliders from
        // center - base (sliders also refresh if the base was moved with WASD).
        if (item->itemid == kRuneDistanceItem || item->itemid == kRuneLateralItem ||
            item->itemid == kRuneHeightItem) {
          const auto base = engine->State().base.position;
          rune_ui.center = {base[0] + rune_distance_ui, base[1] + rune_lateral_ui,
                            rune_height_ui};
        }
        // Center/position/heading/size/color/direction/LED mix/auto-start/strict-rules edits:
        // Configure validates, applies pose/colour live and restarts on a size change.
        engine->Rune()->Configure(RuneSettingsFromUi(), engine->Data());
        SyncRuneUiFromSettings();
      }
      last_rune_readout = -1;  // refresh the state readout on the next viewer frame
    } else if (item->sectionid == camera_section) {
      if (item->itemid == kCameraApplyIntrinsicsItem) {
        engine->SetIntrinsics(camera_ui);
        Error(sim, "Intrinsics applied");
      }
      if (item->itemid == kCameraSceneLightItem) engine->SetBrightness(brightness_ui);
      if (item->itemid == kCameraBlackSkyItem)
        engine->Environment().SetDarkSky(dark_sky_ui != 0);
      if (item->itemid == kCameraAlbedoItem) engine->Environment().SetAlbedo(albedo_ui);
      if (item->itemid >= kCameraShaderItem && item->itemid <= kCameraLampIntensityItem && sensor)
        sensor->SetRendering(shader_ui != 0, shadows_ui != 0, exposure_ui,
                             bloom_ui, lamp_intensity_ui);
      if (item->itemid == kCameraRestoreItem) RestoreCameraLook(sim);
      if (item->itemid == kCameraOpacityItem && sensor)
        sensor->SetProjectileOpacity(projectile_opacity_ui);
    } else if (item->sectionid == stats_section) {
      if (item->itemid == kStatsResetItem) engine->ResetStatistics();
    } else
      return false;
  } catch (const std::exception&) {
    Error(sim, "Invalid value; edit again");
  }
  mjui_update(-1, -1, &sim->ui1, &sim->uistate, &sim->platform_ui->mjr_context());
  return true;
}

bool HandleViewerEvent(mujoco::Simulate* sim, mjuiState* state) {
  if (!engine) return false;
  // The native left panel has a global Backspace reset shortcut, including
  // while hidden. Give an active right-hand editor exclusive keyboard focus.
  if (state->type == mjEVENT_KEY && sim->ui1.editsect > 0) {
    auto* item = mjui_event(&sim->ui1, state, &sim->platform_ui->mjr_context());
    HandleViewerMenu(sim, item);
    return true;
  }
  if (state->mouserect != 3 && state->dragrect != 3) return false;
  if (state->type == mjEVENT_KEY && (state->key == 'F' || state->key == 'f')) {
    view_ui = FirstPerson(sim) ? 0 : 1;
    ChangeView(sim);
    return true;
  }
  if (state->type == mjEVENT_KEY && engine->State().mode == ControlMode::kManual &&
      (state->key == mjKEY_LEFT || state->key == mjKEY_RIGHT || state->key == mjKEY_UP ||
       state->key == mjKEY_DOWN || state->key == 'W' || state->key == 'A' || state->key == 'S' ||
       state->key == 'D' || state->key == 'Q' || state->key == 'E'))
    return true;
  if (!FirstPerson(sim) || engine->State().mode != ControlMode::kManual) return false;
  if (state->type == mjEVENT_MOVE && state->right) {
    const double sensitivity = engine->GetConfig().mouse_sensitivity;
    engine->AddManualAngles(state->dy * sensitivity, -state->dx * sensitivity);
    return true;
  }
  return (state->type == mjEVENT_PRESS || state->type == mjEVENT_RELEASE) &&
         state->button == mjBUTTON_LEFT;
}

void UpdateViewerInput(mujoco::Simulate* sim) {
  if (!engine) return;
  const auto state = engine->State();
  auto* adapter = dynamic_cast<mujoco::GlfwAdapter*>(sim->platform_ui.get());
  if (!adapter) return;
  auto* window = adapter->ApplicationWindow();
  const bool focused = glfwGetWindowAttrib(window, GLFW_FOCUSED) == GLFW_TRUE;
  auto key = [&](int code) {
    return focused && glfwGetKey(window, code) == GLFW_PRESS ? 1.0 : 0.0;
  };
  ManualInput input;
  if (focused && sim->uistate.mouserect == 3 && state.mode == ControlMode::kManual) {
    input.forward = key(GLFW_KEY_W) - key(GLFW_KEY_S);
    input.left = key(GLFW_KEY_A) - key(GLFW_KEY_D);
    input.up = key(GLFW_KEY_E) - key(GLFW_KEY_Q);
    input.pitch_rate = key(GLFW_KEY_UP) - key(GLFW_KEY_DOWN);
    input.yaw_rate = key(GLFW_KEY_LEFT) - key(GLFW_KEY_RIGHT);
    input.fire =
        FirstPerson(sim) && glfwGetMouseButton(window, GLFW_MOUSE_BUTTON_LEFT) == GLFW_PRESS;
  }
  engine->SetManualInput(input);
  mode_ui = static_cast<int>(state.mode);
  view_ui = FirstPerson(sim) ? 1 : 0;
  if (!view_ui && !camera_was_fixed) saved_free_camera = sim->cam;
  camera_was_fixed = view_ui;
  if (control_section < 0 || control_section >= sim->ui1.nsect) return;
  const double wall = std::chrono::duration<double>(
      std::chrono::steady_clock::now().time_since_epoch()).count();
  auto& angles = sim->ui1.sect[control_section].item[kControlAnglesItem].multi;
  std::snprintf(angles.name[0], mjMAXUINAME, "Pitch %.3f", state.pitch);
  std::snprintf(angles.name[1], mjMAXUINAME, "Yaw %.3f", state.yaw);
  auto& totals = sim->ui1.sect[stats_section].item[kStatsSessionItem].multi;
  std::snprintf(totals.name[0], mjMAXUINAME, "Fired %llu",
                (unsigned long long)state.statistics_shots);
  std::snprintf(totals.name[1], mjMAXUINAME, "Armor hits %llu",
                (unsigned long long)state.armor_hits);
  std::snprintf(totals.name[2], mjMAXUINAME, "Hit rate %.2f%%", state.hit_rate * 100);
  auto& plates = sim->ui1.sect[stats_section].item[kStatsArmorItem].multi;
  std::snprintf(plates.name[0], mjMAXUINAME, "%llu / %llu / %llu / %llu",
                (unsigned long long)state.plate_hits[0], (unsigned long long)state.plate_hits[1],
                (unsigned long long)state.plate_hits[2], (unsigned long long)state.plate_hits[3]);
  auto& pool = sim->ui1.sect[stats_section].item[kStatsPoolItem].multi;
  auto& outpost_counts = sim->ui1.sect[stats_section].item[kStatsOutpostItem].multi;
  std::snprintf(outpost_counts.name[0], mjMAXUINAME, "%llu / %llu / %llu",
                static_cast<unsigned long long>(state.outpost_plate_hits[0]),
                static_cast<unsigned long long>(state.outpost_plate_hits[1]),
                static_cast<unsigned long long>(state.outpost_plate_hits[2]));
  std::snprintf(pool.name[0], mjMAXUINAME, "Active %d", state.active_projectiles);
  std::snprintf(pool.name[1], mjMAXUINAME, "Dropped %llu",
                (unsigned long long)state.pool_exhausted_count);
  // POWER RUNE session statistics rows (appended to HIT STATISTICS after item 5).
  // Keep each line short: the value column shows about 21 characters at 1280x720.
  auto& rune_hits = sim->ui1.sect[stats_section].item[kStatsRuneHitsItem].multi;
  std::snprintf(rune_hits.name[0], mjMAXUINAME, "Hits %llu  rate %.1f%%",
                (unsigned long long)state.rune.accepted_hits, state.rune.hit_rate * 100);
  std::snprintf(rune_hits.name[1], mjMAXUINAME, "Contacts %llu  rej %llu",
                (unsigned long long)state.rune.contacts,
                (unsigned long long)state.rune.rejected_hits);
  auto& rune_arms = sim->ui1.sect[stats_section].item[kStatsRuneArmsItem].multi;
  std::snprintf(rune_arms.name[0], mjMAXUINAME, "%llu / %llu / %llu / %llu / %llu",
                (unsigned long long)state.rune.plate_hits[0],
                (unsigned long long)state.rune.plate_hits[1],
                (unsigned long long)state.rune.plate_hits[2],
                (unsigned long long)state.rune.plate_hits[3],
                (unsigned long long)state.rune.plate_hits[4]);
  auto& new_plates = sim->ui1.sect[stats_section].item[kStatsNewArmorItem].multi;
  std::snprintf(new_plates.name[0], mjMAXUINAME, "%llu / %llu / %llu / %llu",
                (unsigned long long)state.new_armor_plate_hits[0],
                (unsigned long long)state.new_armor_plate_hits[1],
                (unsigned long long)state.new_armor_plate_hits[2],
                (unsigned long long)state.new_armor_plate_hits[3]);
  if (sensor) {
    const auto m = sensor->Metrics();
    auto& camera = sim->ui1.sect[performance_section].item[kPerfCameraItem].multi;
    std::snprintf(camera.name[0], mjMAXUINAME, "Publish FPS %.1f", m.fps);
    std::snprintf(camera.name[1], mjMAXUINAME, "Capture FPS %.1f", m.capture_fps);
    std::snprintf(camera.name[2], mjMAXUINAME, "Latency %.1f ms", m.latency_ms);
    std::snprintf(camera.name[3], mjMAXUINAME, "GPU drops %llu",
                  (unsigned long long)m.dropped_frames);
    std::snprintf(camera.name[4], mjMAXUINAME, "Publish drops %llu",
                  (unsigned long long)m.publish_dropped_frames);
    auto& stages = sim->ui1.sect[performance_section].item[kPerfStagesItem].multi;
    std::snprintf(stages.name[0], mjMAXUINAME, "Snapshot %.2f ms", m.snapshot_ms);
    std::snprintf(stages.name[1], mjMAXUINAME, "Scene %.2f ms", m.scene_ms);
    std::snprintf(stages.name[2], mjMAXUINAME, "GPU render %.2f ms", m.gpu_ms);
    if (!m.gpu_timer_valid) std::snprintf(stages.name[2], mjMAXUINAME, "GPU render n/a");
    std::snprintf(stages.name[3], mjMAXUINAME, "Render submit %.2f ms", m.render_ms);
    auto& output = sim->ui1.sect[performance_section].item[kPerfOutputItem].multi;
    std::snprintf(output.name[0], mjMAXUINAME, "GPU transfer %.2f ms", m.gpu_transfer_ms);
    if (!m.gpu_timer_valid) std::snprintf(output.name[0], mjMAXUINAME, "GPU transfer n/a");
    std::snprintf(output.name[1], mjMAXUINAME, "PBO map/copy %.2f ms", m.readback_ms);
    std::snprintf(output.name[2], mjMAXUINAME, "ROS publish %.2f ms", m.publish_ms);
    auto& process = sim->ui1.sect[performance_section].item[kPerfProcessItem].multi;
    std::snprintf(process.name[0], mjMAXUINAME, "CPU %.1f%% (100%%=1 core)", m.cpu_percent);
    std::snprintf(process.name[1], mjMAXUINAME, "RSS %.1f MiB", m.rss_mib);
    std::snprintf(process.name[2], mjMAXUINAME, "Render buffers ~%.1f MiB", m.gpu_estimate_mib);
    for (int i : {kPerfCameraItem, kPerfStagesItem, kPerfOutputItem, kPerfProcessItem})
      mjui_update(performance_section, i, &sim->ui1, &sim->uistate,
                  &sim->platform_ui->mjr_context());
    if (last_perf_sample < 0 || wall - last_perf_sample >= .2) {
      perf_history.push_back({wall, m.gpu_ms, m.gpu_transfer_ms, m.readback_ms, m.publish_ms,
                              m.cpu_percent, m.rss_mib});
      last_perf_sample = wall;
      if (perf_history.size() > 75) perf_history.pop_front();
    }
  }
  // POWER RUNE live state readout: timers, windows and ring scores refresh at ~10 Hz.
  // Editing widgets keep their staging values because only the STATIC item is updated.
  if (rune_section >= 0 && rune_section < sim->ui1.nsect &&
      (last_rune_readout < 0 || wall - last_rune_readout >= .1)) {
    last_rune_readout = wall;
    UpdateRuneReadout(sim, state.rune);
    mjui_update(rune_section, kRuneStateItem, &sim->ui1, &sim->uistate,
                &sim->platform_ui->mjr_context());
  }
  // UI fields being edited retain their staging values. State text refreshes at display rate.
  mjui_update(control_section, kControlAnglesItem, &sim->ui1, &sim->uistate,
              &sim->platform_ui->mjr_context());
  for (int i : {kStatsSessionItem, kStatsArmorItem, kStatsPoolItem, kStatsRuneHitsItem,
                kStatsRuneArmsItem, kStatsNewArmorItem})
    mjui_update(stats_section, i, &sim->ui1, &sim->uistate, &sim->platform_ui->mjr_context());
  if (state.time < last_sample || state.statistics_epoch != epoch) {
    if (state.time < last_sample && engine->Target()) {
      target_ui = engine->Target()->Settings();
      lamp_white_ui = target_ui.light_whiteness;
      mjui_update(camera_section, kCameraLedControlsItem, &sim->ui1, &sim->uistate,
                  &sim->platform_ui->mjr_context());
      speed_ui = std::abs(target_ui.angular_speed);
      direction_ui = target_ui.angular_speed < 0 ? 1 : 0;
      mjui_update(target_section, -1, &sim->ui1, &sim->uistate, &sim->platform_ui->mjr_context());
    }
    // Viewer reset / history rewind: resync NEW ARMOR widgets with the restored settings.
    if (state.time < last_sample && engine->NewArmor() && new_target_section >= 0 &&
        new_target_section < sim->ui1.nsect) {
      SyncNewTargetUiFromSettings();
      mjui_update(new_target_section, -1, &sim->ui1, &sim->uistate,
                  &sim->platform_ui->mjr_context());
      std::snprintf(sim->ui1.sect[new_target_section].item[kNewTargetGeometryItem].multi.name[2],
                    mjMAXUINAME, "Normal up %.1f deg", new_armor_tilt_ui);
    }
    // Viewer reset / history rewind: resync the POWER RUNE widgets with the restored settings.
    if (state.time < last_sample && engine->Rune()) {
      SyncRuneUiFromSettings();
      rune_enabled_ui = engine->Rune()->Enabled() ? 1 : 0;
      last_rune_readout = -1;
      mjui_update(rune_section, -1, &sim->ui1, &sim->uistate, &sim->platform_ui->mjr_context());
      mjui_update(camera_section, kCameraLedControlsItem, &sim->ui1, &sim->uistate,
                  &sim->platform_ui->mjr_context());
    }
    history.clear();
    last_sample = -1;
    epoch = state.statistics_epoch;
  }
  if (last_sample < 0 || state.time - last_sample >= .05) {
    history.push_back({state.time, state.pitch, state.yaw, state.hit_rate * 100});
    last_sample = state.time;
    if (history.size() > 300) history.pop_front();
  }
}

void ApplyViewerEnvironment(mujoco::Simulate* sim) {
  if (engine) engine->Environment().ConfigureScene(&sim->scn);
}

void DrawViewerPlots(mujoco::Simulate* sim, mjrRect viewport) {
  if (!engine || viewport.width < 420 || viewport.height < 360) return;
  if (plots_ui && !history.empty()) {
  // Figures are populated only by the viewer thread; history is bounded to 15 seconds at 20 Hz.
  const double now = history.back().time;
  double low = -.5, high = .5;
  for (std::size_t i = 0; i < history.size(); ++i) {
    const auto& s = history[i];
    angles_figure.linedata[0][2 * i] = s.time - now;
    angles_figure.linedata[0][2 * i + 1] = s.pitch;
    angles_figure.linedata[1][2 * i] = s.time - now;
    angles_figure.linedata[1][2 * i + 1] = s.yaw;
    rate_figure.linedata[0][2 * i] = s.time - now;
    rate_figure.linedata[0][2 * i + 1] = s.rate;
    low = std::min({low, s.pitch - .1, s.yaw - .1});
    high = std::max({high, s.pitch + .1, s.yaw + .1});
  }
  angles_figure.linepnt[0] = angles_figure.linepnt[1] = history.size();
  rate_figure.linepnt[0] = history.size();
  angles_figure.range[0][0] = rate_figure.range[0][0] = -15;
  angles_figure.range[0][1] = rate_figure.range[0][1] = 0;
  angles_figure.range[1][0] = low;
  angles_figure.range[1][1] = high;
  rate_figure.range[1][0] = 0;
  rate_figure.range[1][1] = 100;
  const int width = std::min(360, viewport.width / 2), height = std::min(175, viewport.height / 4);
  const mjrRect top{viewport.left + 12, viewport.bottom + 12 + height + 8, width, height};
  const mjrRect bottom{viewport.left + 12, viewport.bottom + 12, width, height};
  mjr_figure(top, &angles_figure, &sim->platform_ui->mjr_context());
  mjr_figure(bottom, &rate_figure, &sim->platform_ui->mjr_context());
  }
  if (performance_plots_ui && !perf_history.empty()) {
    const double now = perf_history.back().time;
    double timing_max = 1, process_max = 10;
    for (std::size_t i = 0; i < perf_history.size(); ++i) {
      const auto& s = perf_history[i];
      const double values[4] = {s.render, s.transfer, s.readback, s.publish};
      for (int line = 0; line < 4; ++line) {
        timing_figure.linedata[line][2 * i] = s.time - now;
        timing_figure.linedata[line][2 * i + 1] = values[line];
      }
      for (int line = 0; line < 2; ++line) {
        process_figure.linedata[line][2 * i] = s.time - now;
        process_figure.linedata[line][2 * i + 1] = line == 0 ? s.cpu : s.rss;
      }
      timing_max = std::max({timing_max, s.render, s.transfer, s.readback, s.publish});
      process_max = std::max({process_max, s.cpu, s.rss});
    }
    for (int i = 0; i < 4; ++i) timing_figure.linepnt[i] = perf_history.size();
    for (int i = 0; i < 2; ++i) process_figure.linepnt[i] = perf_history.size();
    for (auto* fig : {&timing_figure, &process_figure}) {
      fig->range[0][0] = -15;
      fig->range[0][1] = 0;
      fig->range[1][0] = 0;
    }
    timing_figure.range[1][1] = timing_max * 1.15;
    process_figure.range[1][1] = process_max * 1.15;
    const int width = std::min(360, viewport.width / 2);
    const int height = std::min(175, viewport.height / 4);
    const int left = viewport.left + viewport.width - width - 12;
    mjr_figure({left, viewport.bottom + 12 + height + 8, width, height},
               &timing_figure, &sim->platform_ui->mjr_context());
    mjr_figure({left, viewport.bottom + 12, width, height},
               &process_figure, &sim->platform_ui->mjr_context());
  }
}
void StepFromViewer() {
  if (engine) engine->Step();
}
void WaitForViewerFrame() {
  if (!engine || engine->GetConfig().viewer_max_fps == 0) return;
  using Clock = std::chrono::steady_clock;
  static auto deadline = Clock::now();
  deadline += std::chrono::duration_cast<Clock::duration>(
      std::chrono::duration<double>(1.0 / engine->GetConfig().viewer_max_fps));
  if (deadline < Clock::now()) deadline = Clock::now();
  std::this_thread::sleep_until(deadline);
}
}  // namespace rm_auto_aim_sim
