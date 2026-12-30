#pragma once

#include <array>
#include <cstdint>
#include <string>
#include <vector>

namespace rm_auto_aim_sim {

enum class ControlMode { kManual = 0, kAuto = 1 };

struct Pose {
  std::array<double, 3> position{};
  std::array<double, 4> quaternion{1, 0, 0, 0};  // MuJoCo order: w,x,y,z.
};

// Power Rune (energy mechanism) state. Rules: RMUC 2027 section 5.6.3.
enum class RuneState { kInactive = 0, kActivating = 1, kActivated = 2, kFailed = 3 };

struct RuneSnapshot {
  bool enabled = false;
  RuneState state = RuneState::kInactive;
  bool big = false;
  int color = 1;              // 0 red, 1 blue
  int direction = -1;         // -1 clockwise, +1 counter-clockwise (seen facing the rune)
  double angle = 0.0;         // current rotor angle [rad], wrapped to (-pi, pi]
  double angular_speed = 0.0; // signed instantaneous rotor speed [rad/s]
  // Big-rune variable rotation while activating: speed = dir*(a*sin(omega*t)+b),
  // b = 2.090-a. Zero/meaningless outside an activating big rune.
  double big_amplitude = 0.0;
  double big_omega = 0.0;
  double activating_time = 0.0;  // t since entering activating [s]
  std::array<double, 3> center{};
  double heading = 0.0;       // face yaw about world Z [rad]; 0 faces -X
  int progress = 0;           // completed groups 0..5
  int display_progress = 0;   // progress shown on arm lights (progress-1 during big secondary window)
  int hits = 0;               // accepted hits in this activation
  std::vector<int> rings;     // ring count of every accepted hit, in order
  double average_ring = 0.0;
  std::array<int, 2> targets{-1, -1};  // highlighted arm indices (-1 = none)
  std::array<int, 5> arm_hits{};       // accepted hits per arm in this activation
  double detection_radius = 0.150;     // effective hit radius [m] (big shrink: 0.105 / 0.060)
  double target_remaining = 0.0;       // primary 2.5 s window remaining [s]
  double secondary_remaining = 0.0;    // big 1.0 s second-target window remaining [s]
  double global_remaining = 0.0;       // 20 s activation window remaining [s]
  bool blackout = false;               // legacy: always false (Rust-style immediate switch, no gap)
  int activation_count = 0;            // cumulative big-rune activations (for detection shrink)
  int total_activations = 0;           // cumulative successful activations (small + big)
  double gain_duration = 0.0;          // rule gain duration [s]
  int attack_percent = 0;              // 0 = not applicable
  int defense_percent = 0;
  int cooling_multiplier = 0;          // 0 = none
  int experience = 0;
  std::string last_outcome;            // activated / target_timeout / global_timeout / wrong_blade / ...
  int flash_arm = -1;                  // legacy: always -1 (Rust hit feedback has no flash)
  // Rune-only hit statistics for the current statistics epoch.
  std::uint64_t contacts = 0;          // front-side contacts with a rune target hitbox
  std::uint64_t accepted_hits = 0;     // contacts accepted by the rune state machine
  std::array<std::uint64_t, 5> plate_hits{};
  std::uint64_t rejected_hits = 0;     // contacts - accepted_hits
  double hit_rate = 0.0;               // accepted_hits / contacts
};

struct HitEvent {
  std::uint64_t shot_id = 0;
  double time = 0;
  bool armor_hit = false;
  int armor_index = -1;
  std::string target_type = "environment";
  std::string geom_name;
  std::array<double, 3> position{};
  std::array<double, 3> velocity{};
  // Power Rune contact details (target_type == "rune"). Filled by ProjectilePool and,
  // for rune_hit / rune_ring / rune_outcome / rune_radial_mm, by RuneTarget::HandleContact.
  int rune_index = -1;
  bool rune_hit = false;
  int rune_ring = 0;
  double rune_radial_mm = 0;
  std::string rune_outcome;
};

struct StateFrame {
  double time = 0;
  double pitch = 0;
  double yaw = 0;
  double pitch_velocity = 0;
  double yaw_velocity = 0;
  std::uint64_t shot_count = 0;
  std::uint64_t pool_exhausted_count = 0;
  int active_projectiles = 0;
  bool dark_sky = false;
  std::uint64_t statistics_shots = 0, armor_hits = 0, statistics_epoch = 0;
  std::array<std::uint64_t, 4> plate_hits{};
  std::array<std::uint64_t, 3> outpost_plate_hits{};
  std::array<std::uint64_t, 4> new_armor_plate_hits{};
  double hit_rate = 0;
  // Live state of the target modules (UI "Enabled" checkboxes). Published so the
  // auto-aim pipeline can follow the scene instead of needing a YAML edit and restart.
  bool armor_enabled = true;
  bool outpost_enabled = false;
  bool rune_enabled = false;
  bool new_armor_enabled = false;
  RuneSnapshot rune;
  ControlMode mode = ControlMode::kManual;
  Pose base, yaw_link, pitch_link, camera_link, optical, muzzle;
};

struct CameraFrame {
  StateFrame state;
  int width = 0;
  int height = 0;
  double focal_length = 0;  // Compatibility alias for fx.
  double fx = 0, fy = 0, cx = 0, cy = 0;
  double wall_fps = 0;
  double capture_wall_time = 0;
  std::vector<std::uint8_t> rgb;
};

struct CameraMetrics {
  bool gpu_timer_valid = false;
  double fps = 0;
  double capture_fps = 0;
  double snapshot_ms = 0, scene_ms = 0, render_ms = 0, gpu_ms = 0;
  double gpu_transfer_ms = 0, readback_ms = 0, publish_ms = 0;
  double latency_ms = 0, cpu_percent = 0, rss_mib = 0;
  double gpu_estimate_mib = 0;
  std::uint64_t dropped_frames = 0;
  std::uint64_t publish_dropped_frames = 0;
};

struct ManualInput {
  double forward = 0;
  double left = 0;
  double up = 0;
  double pitch_rate = 0;
  double yaw_rate = 0;
  bool fire = false;
};

}  // namespace rm_auto_aim_sim
