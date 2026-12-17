#pragma once

#include <algorithm>
#include <array>
#include <cmath>

namespace arm_hardware
{

/// Simulated vendor servo/SDK driver decoupled from ROS 2.
/// Models first-order position tracking with velocity limits and joint-limit clamping.
class MockVendorSdk
{
public:
  static constexpr std::size_t kNumJoints = 6;

  void initialize(const std::array<double, kNumJoints> & initial_pos) noexcept
  {
    positions_ = initial_pos;
    targets_ = initial_pos;
    velocities_.fill(0.0);
    enabled_ = false;
  }

  void set_enabled(bool enabled) noexcept
  {
    enabled_ = enabled;
    if (!enabled_) {
      velocities_.fill(0.0);
      targets_ = positions_;
    }
  }

  void set_target_positions(const std::array<double, kNumJoints> & targets) noexcept
  {
    for (std::size_t i = 0; i < kNumJoints; ++i) {
      if (std::isfinite(targets[i])) {
        targets_[i] = std::clamp(targets[i], lower_limits_[i], upper_limits_[i]);
      }
    }
  }

  void step(double dt_sec) noexcept
  {
    if (!enabled_ || dt_sec <= 0.0) {
      velocities_.fill(0.0);
      return;
    }

    constexpr double kGain = 15.0;  // rad/s per rad error
    for (std::size_t i = 0; i < kNumJoints; ++i) {
      const double err = targets_[i] - positions_[i];
      const double v = std::clamp(kGain * err, -vel_limits_[i], vel_limits_[i]);
      const double next_p = positions_[i] + v * dt_sec;
      // Avoid overshoot on large dt
      if ((err > 0.0 && next_p > targets_[i]) || (err < 0.0 && next_p < targets_[i])) {
        positions_[i] = targets_[i];
        velocities_[i] = 0.0;
      } else {
        positions_[i] = std::clamp(next_p, lower_limits_[i], upper_limits_[i]);
        velocities_[i] = v;
      }
    }
  }

  [[nodiscard]] const std::array<double, kNumJoints> & positions() const noexcept { return positions_; }
  [[nodiscard]] const std::array<double, kNumJoints> & velocities() const noexcept { return velocities_; }

private:
  bool enabled_{false};
  std::array<double, kNumJoints> positions_{0.0, 0.25, -0.35, 0.0, 0.55, 0.0};
  std::array<double, kNumJoints> targets_{0.0, 0.25, -0.35, 0.0, 0.55, 0.0};
  std::array<double, kNumJoints> velocities_{};

  std::array<double, kNumJoints> lower_limits_{-2.8, -1.57, -2.2, -2.8, -2.0, -3.14};
  std::array<double, kNumJoints> upper_limits_{2.8, 1.57, 2.2, 2.8, 2.0, 3.14};
  std::array<double, kNumJoints> vel_limits_{2.0, 2.0, 2.5, 3.0, 3.0, 3.5};
};

}  // namespace arm_hardware
