#pragma once

#include <cstdint>

namespace teleop_core
{

struct Vec3
{
  double x{0.0};
  double y{0.0};
  double z{0.0};
};

struct Twist6
{
  Vec3 linear{};
  Vec3 angular{};
};

struct CommandSample
{
  uint64_t seq{0};
  Twist6 twist{};
  bool clutch_engaged{false};
  float gripper_cmd{0.0F};
};

struct SafetyConfig
{
  double max_linear_vel{0.30};       // m/s
  double max_angular_vel{1.00};      // rad/s
  double max_linear_accel{1.50};     // m/s^2
  double max_angular_accel{4.00};    // rad/s^2
  Vec3 workspace_min{0.15, -0.45, 0.05};
  Vec3 workspace_max{0.75, 0.45, 0.85};
  Vec3 initial_ee_pos{0.45, 0.00, 0.45};
  int64_t watchdog_timeout_ns{250'000'000};  // 250 ms
  double cautious_scale{0.50};
};

enum class WatchdogState : uint8_t
{
  OK = 0,
  SAFE_STOP = 1,
  ESTOP = 2
};

/// Pure C++17 teleop safety filter (no rclcpp dependency for deterministic unit testing).
/// Enforces monotonic packet sequencing, link-loss watchdog safe-stop with re-clutch latch,
/// workspace bounding box, velocity clamping, and acceleration ramping.
class SafetyFilter
{
public:
  explicit SafetyFilter(const SafetyConfig & config = SafetyConfig{});

  /// Validate and ingest an incoming teleop command.
  /// Returns false if the packet is stale/out-of-order (seq <= last_accepted_seq_).
  bool ingest_command(const CommandSample & cmd, int64_t now_ns);

  /// Advance the safety filter by `dt_sec` and return the safe output twist.
  Twist6 step(int64_t now_ns, double dt_sec);

  /// Explicitly engage or release the operator clutch.
  /// Re-engaging clears a latched SAFE_STOP re-clutch requirement (unless E-STOP is active).
  void set_clutch(bool enabled);

  /// Trigger an immediate emergency stop (output zeros instantly, ignoring accel limits).
  void trigger_estop();

  /// Clear E-STOP and any latched SAFE_STOP state.
  void reset_estop();

  /// Disarm watchdog timer (e.g. on lifecycle reactivation) without clearing sequence history.
  void disarm_watchdog() noexcept { watchdog_armed_ = false; }

  /// Set safety mode (1 = NORMAL, 2 = CAUTIOUS).
  void set_safety_mode(uint8_t mode);

  /// Update tunable limits/bounds live (e.g. from ros2 param set).
  void update_config(const SafetyConfig & config);

  /// Reset runtime state (e.g. on lifecycle cleanup/reactivation).
  void reset_state();

  [[nodiscard]] WatchdogState watchdog_state() const noexcept { return watchdog_state_; }
  [[nodiscard]] uint64_t dropped_packet_count() const noexcept { return dropped_packet_count_; }
  [[nodiscard]] uint64_t last_accepted_seq() const noexcept { return last_accepted_seq_; }
  [[nodiscard]] bool clutch_active() const noexcept { return clutch_active_; }
  [[nodiscard]] bool estop_active() const noexcept { return estop_active_; }
  [[nodiscard]] bool requires_reclutch() const noexcept { return requires_reclutch_; }
  [[nodiscard]] uint8_t safety_mode() const noexcept { return safety_mode_; }
  [[nodiscard]] Vec3 virtual_ee_pos() const noexcept { return virtual_ee_pos_; }
  [[nodiscard]] const SafetyConfig & config() const noexcept { return config_; }

private:
  SafetyConfig config_{};
  WatchdogState watchdog_state_{WatchdogState::OK};

  bool has_seq_state_{false};
  bool watchdog_armed_{false};
  uint64_t last_accepted_seq_{0};
  uint64_t dropped_packet_count_{0};
  int64_t last_valid_cmd_ns_{0};

  bool clutch_active_{true};
  bool estop_active_{false};
  bool requires_reclutch_{false};
  bool clutch_released_since_fault_{false};
  bool cmd_clutch_{false};
  uint8_t safety_mode_{1};  // 1 = NORMAL, 2 = CAUTIOUS

  Twist6 desired_twist_{};
  Twist6 current_twist_{};
  Vec3 virtual_ee_pos_{0.45, 0.0, 0.45};
};

}  // namespace teleop_core
