#pragma once
#include <yaml-cpp/yaml.h>
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <stdexcept>
#include <string>

struct DeployConfig {
  int lowcmd_hz = 500;
  int policy_hz = 50;
  int single_obs_dim = 55;
  int history_length = 5;
  int actor_input_dim = 275;
  bool gait_clock_enabled = true;
  float gait_freq_hz = 2.0f;
  float gait_zero_cmd_threshold = 0.03f;

  std::array<float, 12> default_leg_q{};
  std::array<float, 12> prone_leg_q{};
  std::array<float, 12> safe_leg_q_min{};
  std::array<float, 12> safe_leg_q_max{};
  std::array<float, 6> stowed_arm_q{};

  float obs_ang_vel_scale = 0.25f;
  float obs_dof_pos_scale = 1.0f;
  float obs_dof_vel_scale = 0.05f;
  float obs_arm_pos_scale = 1.0f;
  float obs_clip = 100.0f;
  std::array<float, 5> cmd_offset{};
  std::array<float, 5> cmd_scale{};

  std::array<float, 12> action_scale{};
  float raw_action_clip = 6.0f;
  float max_q_step_rad = 0.35f;
  std::array<float, 12> kp{};
  std::array<float, 12> kd{};
  float passive_damp_kd = 3.5f;

  bool lock_pitch_and_height = true;
  bool enable_can_arm_reader = false;
  float default_body_pitch_rad = 0.0f;
  float default_base_height_m = 0.30f;

  int max_motor_temp_c = 65;
  int min_battery_soc_pct = 15;
  float min_bus_voltage_v = 24.5f;
  int cmd_watchdog_timeout_ms = 300;
  float estop_tilt_deg = 45.0f;
  float fix_stand_duration_s = 2.5f;
  float rl_blend_duration_s = 0.5f;
  float sit_down_duration_s = 2.0f;
};

template <size_t N>
inline std::array<float, N> read_arr(const YAML::Node& n, const char* key) {
  if (!n[key] || n[key].size() != N) {
    throw std::runtime_error(std::string("Missing or bad array size for YAML key: ") + key);
  }
  std::array<float, N> out{};
  for (size_t i = 0; i < N; ++i) out[i] = n[key][i].as<float>();
  return out;
}

inline DeployConfig load_deploy_config(const std::string& yaml_path) {
  YAML::Node root = YAML::LoadFile(yaml_path);
  DeployConfig c;
  auto dim = root["dimensions"];
  c.single_obs_dim = dim["single_obs_dim"].as<int>();
  c.history_length = dim["history_length"].as<int>();
  c.actor_input_dim = dim["actor_input_dim"].as<int>();
  if (c.single_obs_dim != 55 || c.history_length != 5 || c.actor_input_dim != 275) {
    throw std::runtime_error("Unsupported obs dimensions in deploy.yaml (expected 55x5=275)");
  }
  if (root["gait_clock"]) {
    auto gc = root["gait_clock"];
    c.gait_clock_enabled = gc["enabled"].as<bool>(true);
    c.gait_freq_hz = gc["freq_hz"].as<float>(2.0f);
    c.gait_zero_cmd_threshold = gc["zero_cmd_threshold"].as<float>(0.03f);
  }
  auto jm = root["joint_mapping"];
  c.default_leg_q = read_arr<12>(jm, "default_leg_q_rad");
  c.prone_leg_q = read_arr<12>(jm, "prone_leg_q_rad");
  c.safe_leg_q_min = read_arr<12>(jm, "safe_leg_q_min_rad");
  c.safe_leg_q_max = read_arr<12>(jm, "safe_leg_q_max_rad");
  c.stowed_arm_q = read_arr<6>(jm, "stowed_arm_q_rad");

  auto os = root["observation_scales"];
  c.obs_ang_vel_scale = os["base_ang_vel"].as<float>();
  c.obs_dof_pos_scale = os["dof_pos"].as<float>();
  c.obs_dof_vel_scale = os["dof_vel"].as<float>();
  c.obs_arm_pos_scale = os["arm_pos"].as<float>();
  c.obs_clip = os["obs_clip"].as<float>();
  c.cmd_offset = read_arr<5>(os, "command_offset_5d");
  c.cmd_scale = read_arr<5>(os, "command_scale_5d");

  auto ac = root["actuation"];
  c.action_scale = read_arr<12>(ac, "action_scale_12");
  c.raw_action_clip = ac["raw_action_clip"].as<float>();
  c.max_q_step_rad = ac["max_q_step_per_tick_rad"].as<float>();
  c.kp = read_arr<12>(ac, "kp_12");
  c.kd = read_arr<12>(ac, "kd_12");
  c.passive_damp_kd = ac["passive_damp_kd"].as<float>();

  auto ps = root["phase_switches"];
  c.lock_pitch_and_height = ps["lock_pitch_and_height"].as<bool>();
  c.enable_can_arm_reader = ps["enable_can_arm_reader"].as<bool>();
  c.default_body_pitch_rad = ps["default_body_pitch_rad"].as<float>();
  c.default_base_height_m = ps["default_base_height_m"].as<float>();

  auto sl = root["safety_limits"];
  c.max_motor_temp_c = sl["max_motor_temp_c"].as<int>();
  c.min_battery_soc_pct = sl["min_battery_soc_pct"].as<int>();
  c.min_bus_voltage_v = sl["min_bus_voltage_v"].as<float>();
  c.cmd_watchdog_timeout_ms = sl["cmd_watchdog_timeout_ms"].as<int>();
  c.estop_tilt_deg = sl["estop_tilt_deg"].as<float>();
  c.fix_stand_duration_s = sl["fix_stand_duration_s"].as<float>();
  c.rl_blend_duration_s = sl["rl_blend_duration_s"].as<float>();
  c.sit_down_duration_s = sl["sit_down_duration_s"].as<float>();
  return c;
}

inline bool projected_gravity_wxyz(const std::array<float, 4>& q, std::array<float, 3>& g_out) {
  double w = q[0], x = q[1], y = q[2], z = q[3];
  double n = std::sqrt(w * w + x * x + y * y + z * z);
  if (!(n > 1e-6) || !std::isfinite(n)) return false;
  w /= n; x /= n; y /= n; z /= n;
  g_out[0] = static_cast<float>(-2.0 * (x * z - w * y));
  g_out[1] = static_cast<float>(-2.0 * (y * z + w * x));
  g_out[2] = static_cast<float>(-(1.0 - 2.0 * (x * x + y * y)));
  return std::isfinite(g_out[0]) && std::isfinite(g_out[1]) && std::isfinite(g_out[2]);
}

inline float yaw_from_quat_wxyz(const std::array<float, 4>& q) {
  double w = q[0], x = q[1], y = q[2], z = q[3];
  return static_cast<float>(std::atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z)));
}

inline float clampf(float v, float lo, float hi) { return std::max(lo, std::min(hi, v)); }

class LegContactOdom {
public:
  float x = 0.0f, y = 0.0f, yaw = 0.0f;
  float vx_body = 0.0f, vy_body = 0.0f;

  void reset(float init_yaw) {
    x = 0.0f; y = 0.0f; yaw = init_yaw;
    vx_body = 0.0f; vy_body = 0.0f;
  }

  void update(const std::array<float, 4>& quat, const std::array<float, 3>& gyro,
              const std::array<float, 12>& q, const std::array<float, 12>& dq,
              const std::array<int16_t, 4>& foot_force, float dt) {
    yaw = yaw_from_quat_wxyz(quat);
    constexpr float kHipX[4]   = { 0.1934f,  0.1934f, -0.1934f, -0.1934f};
    constexpr float kHipY[4]   = {-0.0465f,  0.0465f, -0.0465f,  0.0465f};
    constexpr float kThighY[4] = {-0.0955f,  0.0955f, -0.0955f,  0.0955f};
    constexpr float kL1 = 0.213f, kL2 = 0.213f;

    float sum_vx = 0.0f, sum_vy = 0.0f;
    int n_contact = 0;
    for (int leg = 0; leg < 4; ++leg) {
      if (foot_force[leg] < 20) continue;
      float q0 = q[leg * 3 + 0], q1 = q[leg * 3 + 1], q2 = q[leg * 3 + 2];
      float dq0 = dq[leg * 3 + 0], dq1 = dq[leg * 3 + 1], dq2 = dq[leg * 3 + 2];
      float s0 = std::sin(q0), c0 = std::cos(q0);
      float s1 = std::sin(q1), c1 = std::cos(q1);
      float s12 = std::sin(q1 + q2), c12 = std::cos(q1 + q2);
      float d = kThighY[leg];
      float px = kHipX[leg] - kL1 * s1 - kL2 * s12;
      float z_leg = -kL1 * c1 - kL2 * c12;
      float py = kHipY[leg] + d * c0 - z_leg * s0;
      float pz = d * s0 + z_leg * c0;

      float dz_dq1 = kL1 * s1 + kL2 * s12;
      float dz_dq2 = kL2 * s12;
      float vfx = (-kL1 * c1 - kL2 * c12) * dq1 + (-kL2 * c12) * dq2;
      float vfy = (-d * s0 - z_leg * c0) * dq0 + (-s0 * dz_dq1) * dq1 + (-s0 * dz_dq2) * dq2;
      float wx_p_x = gyro[1] * pz - gyro[2] * py;
      float wx_p_y = gyro[2] * px - gyro[0] * pz;
      sum_vx += -(vfx + wx_p_x);
      sum_vy += -(vfy + wx_p_y);
      n_contact++;
    }
    if (n_contact > 0) {
      vx_body = 0.85f * vx_body + 0.15f * (sum_vx / n_contact);
      vy_body = 0.85f * vy_body + 0.15f * (sum_vy / n_contact);
    } else {
      vx_body *= 0.98f;
      vy_body *= 0.98f;
    }
    float cy = std::cos(yaw), sy = std::sin(yaw);
    x += (cy * vx_body - sy * vy_body) * dt;
    y += (sy * vx_body + cy * vy_body) * dt;
  }
};
