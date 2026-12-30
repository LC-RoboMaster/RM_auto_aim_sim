#include <GL/gl.h>

#include <chrono>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <stdexcept>
#include <string>
#include <thread>

#include "rm_auto_aim_sim/camera_renderer.hpp"
#include "rm_auto_aim_sim/engine.hpp"

namespace {
void WritePpm(const std::string& path, const rm_auto_aim_sim::CameraFrame& frame) {
  std::ofstream out(path, std::ios::binary);
  out << "P6\n" << frame.width << ' ' << frame.height << "\n255\n";
  out.write(reinterpret_cast<const char*>(frame.rgb.data()), static_cast<std::streamsize>(frame.rgb.size()));
  if (!out) throw std::runtime_error("Cannot write PPM: " + path);
}

rm_auto_aim_sim::CameraFrame RenderHdr(rm_auto_aim_sim::CameraRenderer& renderer,
                                       rm_auto_aim_sim::Engine& engine, double exposure,
                                       double bloom, double lamp_intensity) {
  static double next_tag = 5000.0;
  next_tag += 1.0;
  const double my_tag = next_tag;
  rm_auto_aim_sim::CameraFrame capture, output;
  capture.state = engine.State();
  capture.state.time = my_tag;
  capture.capture_wall_time = my_tag;
  rm_auto_aim_sim::CameraMetrics metrics;
  renderer.RenderAsync(engine.Data(), std::move(capture), output, true, false, exposure, bloom,
                       lamp_intensity, metrics);
  glFinish();
  for (int i = 0; i < 200; ++i) {
    rm_auto_aim_sim::CameraFrame ready;
    if (renderer.CollectReady(ready, metrics)) {
      if (std::abs(ready.state.time - my_tag) < 1e-6) return ready;
    } else {
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
  }
  throw std::runtime_error("HDR frame for new armor did not complete");
}
}  // namespace

extern "C" int RunNewArmorRenderProbe(const char* config_path, const char* output_dir) {
  namespace aim = rm_auto_aim_sim;
  try {
    auto base = aim::Config::Load(config_path);
    base.projectile_pool_size = 4;
    base.armor_enabled = false;
    base.outpost_enabled = false;
    base.rune_enabled = false;
    base.new_armor_enabled = true;
    base.new_armor_color = "blue";
    base.new_armor_number = 3;
    base.camera_width = 960;
    base.camera_height = 720;
    base.camera_use_intrinsics = true;
    base.camera_fx = 1250.0;
    base.camera_fy = 1250.0;
    base.camera_cx = 480.0;
    base.camera_cy = 360.0;

    aim::Engine engine(base);
    auto* target = engine.NewArmor();
    if (!target) throw std::runtime_error("NewArmor module missing");
    // Dark sky scene with active LEDs: mirrors the detector-facing lab look.
    engine.SetBrightness(0.25);
    engine.Environment().SetDarkSky(true);
    engine.Environment().SetAlbedo(0.05);

    const auto base_pos = engine.State().base.position;
    auto settings = target->Settings();
    settings.center = {base_pos[0] + 1.8, base_pos[1], 0.0};
    settings.r1 = settings.r2 = 0.2;
    settings.h1 = settings.h2 = 0.85;
    settings.tilt = 15.0 * mjPI / 180.0;
    settings.angular_speed = 0.0;
    settings.angle = 0.0;
    settings.color = 1;
    settings.light_whiteness = 0.06;
    settings.number = 3;
    target->Configure(settings, engine.Data());

    // Aim the real gimbal at the facing plate (plate 0 lies along +X at angle 0 -> closest
    // to -X? Plate normal points outward; face camera sees plate whose outward normal points -X).
    // Use the plate whose outward normal points back toward the gimbal base (dot with base-plate > 0).
    int best_plate = 0;
    double best_dot = -1e9;
    for (int i = 0; i < 4; ++i) {
      const int b = mj_name2id(engine.Model(), mjOBJ_BODY, ("new_armor_" + std::to_string(i)).c_str());
      const double px = engine.Data()->xpos[3 * b], py = engine.Data()->xpos[3 * b + 1];
      const double nx = engine.Data()->xmat[9 * b], ny = engine.Data()->xmat[9 * b + 1];
      const double facing = nx * (base_pos[0] - px) + ny * (base_pos[1] - py);
      if (facing > best_dot) { best_dot = facing; best_plate = i; }
    }
    const int front_body = mj_name2id(engine.Model(), mjOBJ_BODY, ("new_armor_" + std::to_string(best_plate)).c_str());
    std::array<double, 3> target_point = {engine.Data()->xpos[3 * front_body],
                                          engine.Data()->xpos[3 * front_body + 1],
                                          engine.Data()->xpos[3 * front_body + 2]};
    // Aim slightly above plate centre (digit region).
    target_point[2] += 0.01;
    engine.AimGimbalAt(target_point);
    for (int i = 0; i < 800; ++i) engine.Step();
    engine.AimGimbalAt(target_point);
    for (int i = 0; i < 800; ++i) engine.Step();

    aim::CameraRenderer renderer(engine.Model(), engine.CameraId(), base.camera_width, base.camera_height);
    const std::string dir(output_dir);
    std::filesystem::create_directories(dir);

    auto render_native = [&](const std::string& name) {
      aim::CameraFrame frame;
      frame.state = engine.State();
      renderer.Render(engine.Data(), frame);
      WritePpm(dir + "/" + name + "_native.ppm", frame);
      return frame;
    };
    auto count_blue = [](const aim::CameraFrame& f) {
      std::size_t n = 0;
      for (std::size_t i = 0; i < f.rgb.size(); i += 3)
        if (f.rgb[i + 2] > 140 && f.rgb[i + 2] > f.rgb[i] + 60) ++n;
      return n;
    };
    auto count_red = [](const aim::CameraFrame& f) {
      std::size_t n = 0;
      for (std::size_t i = 0; i < f.rgb.size(); i += 3)
        if (f.rgb[i] > 140 && f.rgb[i] > f.rgb[i + 2] + 60) ++n;
      return n;
    };
    auto diff_bytes = [](const aim::CameraFrame& a, const aim::CameraFrame& b) {
      std::size_t n = 0;
      for (std::size_t i = 0; i < a.rgb.size(); ++i) n += std::abs(int(a.rgb[i]) - int(b.rgb[i])) > 15 ? 1 : 0;
      return n;
    };

    aim::CameraFrame blue_digits[4];
    int idx = 0;
    for (int digit : {1, 3, 4, 7}) {
      settings = target->Settings();
      settings.number = digit;
      settings.color = 1;
      target->Configure(settings, engine.Data());
      blue_digits[idx] = render_native("blue_" + std::to_string(digit));
      std::cout << "blue digit " << digit << " native blue px=" << count_blue(blue_digits[idx]) << "\n";
      if (count_blue(blue_digits[idx]) < 150)
        throw std::runtime_error("Blue LED pixels missing on digit " + std::to_string(digit));
      if (digit == 1 || digit == 3) {
        auto hdr = RenderHdr(renderer, engine, 1.1, 0.35, 3.5);
        WritePpm(dir + "/blue_" + std::to_string(digit) + "_hdr.ppm", hdr);
        if (count_blue(hdr) < 100) throw std::runtime_error("HDR blue LEDs missing");
      }
      ++idx;
    }
    std::cout << "digit diff bytes: 1v3=" << diff_bytes(blue_digits[0], blue_digits[1])
              << " 3v4=" << diff_bytes(blue_digits[1], blue_digits[2])
              << " 4v7=" << diff_bytes(blue_digits[2], blue_digits[3]) << "\n";
    if (diff_bytes(blue_digits[0], blue_digits[1]) < 400 ||
        diff_bytes(blue_digits[1], blue_digits[2]) < 400 ||
        diff_bytes(blue_digits[2], blue_digits[3]) < 400)
      throw std::runtime_error("Digit switch did not change rendered LED pattern");

    for (int digit : {1, 3, 4, 7}) {
      settings = target->Settings();
      settings.number = digit;
      settings.color = 0;
      target->Configure(settings, engine.Data());
      auto red = render_native("red_" + std::to_string(digit));
      std::cout << "red digit " << digit << " native red px=" << count_red(red) << " blue px=" << count_blue(red) << "\n";
      if (count_red(red) < 150 || count_blue(red) > 30)
        throw std::runtime_error("Red digit colour switch failed on digit " + std::to_string(digit));
      if (digit == 4) {
        auto hdr = RenderHdr(renderer, engine, 1.1, 0.35, 3.5);
        WritePpm(dir + "/red_4_hdr.ppm", hdr);
        if (count_red(hdr) < 100) throw std::runtime_error("HDR red LEDs missing");
      }
    }

    // Runtime enable/disable through the module switch.
    settings = target->Settings();
    settings.number = 3;
    settings.color = 1;
    target->Configure(settings, engine.Data());
    target->SetEnabled(false, engine.Data());
    auto off_native = render_native("disabled");
    auto off_hdr = RenderHdr(renderer, engine, 1.1, 0.35, 3.5);
    WritePpm(dir + "/disabled_hdr.ppm", off_hdr);
    if (count_blue(off_native) > 10 || count_blue(off_hdr) > 10)
      throw std::runtime_error("Disabled new armor still visible in camera");
    target->SetEnabled(true, engine.Data());
    auto on_native = render_native("re_enabled");
    if (count_blue(on_native) < 150) throw std::runtime_error("Re-enabled new armor did not return");

    // Wider four-plate assembly view with brighter environment (housing geometry readable).
    engine.SetBrightness(1.2);
    engine.Environment().SetDarkSky(false);
    engine.Environment().SetAlbedo(0.8);
    settings = target->Settings();
    settings.number = 4;
    settings.color = 1;
    settings.r1 = settings.r2 = 0.35;
    settings.center = {base_pos[0] + 2.5, base_pos[1], 0.0};
    settings.angle = 0.25;
    target->Configure(settings, engine.Data());
    engine.AimGimbalAt({settings.center[0], settings.center[1], settings.center[2] + settings.h1});
    for (int i = 0; i < 1200; ++i) engine.Step();
    auto asm_native = render_native("assembly_lit");
    auto asm_hdr = RenderHdr(renderer, engine, 1.1, 0.3, 3.0);
    WritePpm(dir + "/assembly_lit_hdr.ppm", asm_hdr);
    if (count_blue(asm_hdr) < 50 && count_red(asm_hdr) < 50)
      throw std::runtime_error("Wide HDR view missing target LEDs");

    if (glGetError() != GL_NO_ERROR) throw std::runtime_error("New armor render probe left GL error");
    std::cout << "PASS: new four-plate CameraRenderer digits 1/3/4/7, red/blue, HDR bloom, enable/disable, re-enable.\n";
    return 0;
  } catch (const std::exception& e) {
    std::cerr << "NEW ARMOR RENDER FAIL: " << e.what() << '\n';
    return 1;
  }
}
