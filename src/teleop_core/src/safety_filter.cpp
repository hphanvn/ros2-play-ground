#include "teleop_core/safety_filter.hpp"

#include <algorithm>
#include <cmath>

namespace teleop_core
{
namespace
{

double clamp_axis_against_box(double vel, double pos, double min_b, double max_b)
{
  if (pos <= min_b && vel < 0.0) {
    return 0.0;
  }
  if (pos >= max_b && vel > 0.0) {
    return 0.0;
  }
  return vel;
}

Vec3 clamp_vec_magnitude(const Vec3 & v, double max_mag)
{
  const double mag = std::sqrt(v.x * v.x + v.y * v.y + v.z * v.z);
  if (mag <= max_mag || mag <= 1e-12) {
    return v;
  }
  const double scale = max_mag / mag;
  return {v.x * scale, v.y * scale, v.z * scale};
}

double ramp_scalar(double current, double target, double max_delta)
{
  const double diff = target - current;
  if (std::abs(diff) <= max_delta) {
    return target;
  }
  return current + std::copysign(max_delta, diff);
}

Vec3 ramp_vec(const Vec3 & current, const Vec3 & target, double max_accel, double dt_sec)
{
  const double max_delta = std::max(0.0, max_accel * dt_sec);
  return {
    ramp_scalar(current.x, target.x, max_delta),
    ramp_scalar(current.y, target.y, max_delta),
    ramp_scalar(current.z, target.z, max_delta)
  };
}

}  // namespace

SafetyFilter::SafetyFilter(const SafetyConfig & config)
: config_(config),
  virtual_ee_pos_(config.initial_ee_pos)
{
}

bool SafetyFilter::ingest_command(const CommandSample & cmd, int64_t now_ns)
{
  // Reject stale or reordered packets to prevent time-warped motion spikes over WAN links.
  if (has_seq_state_ && cmd.seq <= last_accepted_seq_) {
    ++dropped_packet_count_;
    return false;
  }

  if (has_seq_state_ && cmd.seq > last_accepted_seq_ + 1) {
    dropped_packet_count_ += (cmd.seq - last_accepted_seq_ - 1);
  }

  has_seq_state_ = true;
  watchdog_armed_ = true;
  last_accepted_seq_ = cmd.seq;
  last_valid_cmd_ns_ = now_ns;
  cmd_clutch_ = cmd.clutch_engaged;

  // Allow operator dead-man clutch release -> re-engage to clear a SAFE_STOP latch.
  if (requires_reclutch_ && !estop_active_) {
    if (!cmd.clutch_engaged) {
      clutch_released_since_fault_ = true;
    } else if (clutch_released_since_fault_) {
      requires_reclutch_ = false;
      clutch_released_since_fault_ = false;
      watchdog_state_ = WatchdogState::OK;
    }
  }

  if (estop_active_ || requires_reclutch_ || !clutch_active_ || !cmd_clutch_) {
    desired_twist_ = {};
  } else {
    desired_twist_ = cmd.twist;
  }

  return true;
}

Twist6 SafetyFilter::step(int64_t now_ns, double dt_sec)
{
  if (estop_active_) {
    watchdog_state_ = WatchdogState::ESTOP;
    current_twist_ = {};
    return current_twist_;
  }

  if (watchdog_armed_ && (now_ns - last_valid_cmd_ns_) > config_.watchdog_timeout_ns) {
    watchdog_state_ = WatchdogState::SAFE_STOP;
    requires_reclutch_ = true;
    clutch_released_since_fault_ = false;
  }

  Twist6 target{};
  if (watchdog_state_ == WatchdogState::OK && clutch_active_ && cmd_clutch_ && !requires_reclutch_) {
    const double mode_scale = (safety_mode_ == 2) ? config_.cautious_scale : 1.0;

    target.linear = clamp_vec_magnitude(
      {
        desired_twist_.linear.x * mode_scale,
        desired_twist_.linear.y * mode_scale,
        desired_twist_.linear.z * mode_scale
      },
      config_.max_linear_vel * mode_scale);

    target.angular = clamp_vec_magnitude(
      {
        desired_twist_.angular.x * mode_scale,
        desired_twist_.angular.y * mode_scale,
        desired_twist_.angular.z * mode_scale
      },
      config_.max_angular_vel * mode_scale);

    target.linear.x = clamp_axis_against_box(
      target.linear.x, virtual_ee_pos_.x, config_.workspace_min.x, config_.workspace_max.x);
    target.linear.y = clamp_axis_against_box(
      target.linear.y, virtual_ee_pos_.y, config_.workspace_min.y, config_.workspace_max.y);
    target.linear.z = clamp_axis_against_box(
      target.linear.z, virtual_ee_pos_.z, config_.workspace_min.z, config_.workspace_max.z);
  }

  const double safe_dt = std::max(0.0, dt_sec);
  current_twist_.linear = ramp_vec(current_twist_.linear, target.linear, config_.max_linear_accel, safe_dt);
  current_twist_.angular = ramp_vec(current_twist_.angular, target.angular, config_.max_angular_accel, safe_dt);

  virtual_ee_pos_.x = std::clamp(
    virtual_ee_pos_.x + current_twist_.linear.x * safe_dt,
    config_.workspace_min.x, config_.workspace_max.x);
  virtual_ee_pos_.y = std::clamp(
    virtual_ee_pos_.y + current_twist_.linear.y * safe_dt,
    config_.workspace_min.y, config_.workspace_max.y);
  virtual_ee_pos_.z = std::clamp(
    virtual_ee_pos_.z + current_twist_.linear.z * safe_dt,
    config_.workspace_min.z, config_.workspace_max.z);

  return current_twist_;
}

void SafetyFilter::set_clutch(bool enabled)
{
  clutch_active_ = enabled;
  if (!enabled) {
    desired_twist_ = {};
    return;
  }
  if (!estop_active_) {
    requires_reclutch_ = false;
    clutch_released_since_fault_ = false;
    watchdog_state_ = WatchdogState::OK;
    // Give the operator a fresh watchdog window starting from re-clutch without forgetting seq.
    watchdog_armed_ = false;
  }
}

void SafetyFilter::trigger_estop()
{
  estop_active_ = true;
  requires_reclutch_ = true;
  clutch_released_since_fault_ = false;
  watchdog_state_ = WatchdogState::ESTOP;
  desired_twist_ = {};
  current_twist_ = {};
}

void SafetyFilter::reset_estop()
{
  estop_active_ = false;
  requires_reclutch_ = false;
  clutch_released_since_fault_ = false;
  watchdog_state_ = WatchdogState::OK;
  watchdog_armed_ = false;
}

void SafetyFilter::set_safety_mode(uint8_t mode)
{
  if (mode == 1 || mode == 2) {
    safety_mode_ = mode;
  }
}

void SafetyFilter::update_config(const SafetyConfig & config)
{
  config_ = config;
}

void SafetyFilter::reset_state()
{
  watchdog_state_ = WatchdogState::OK;
  has_seq_state_ = false;
  watchdog_armed_ = false;
  last_accepted_seq_ = 0;
  dropped_packet_count_ = 0;
  last_valid_cmd_ns_ = 0;
  clutch_active_ = true;
  estop_active_ = false;
  requires_reclutch_ = false;
  clutch_released_since_fault_ = false;
  cmd_clutch_ = false;
  desired_twist_ = {};
  current_twist_ = {};
  virtual_ee_pos_ = config_.initial_ee_pos;
}

}  // namespace teleop_core
