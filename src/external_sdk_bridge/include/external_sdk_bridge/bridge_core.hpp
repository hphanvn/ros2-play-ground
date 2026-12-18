#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>

#include "playground_sdk_protocol.hpp"

namespace external_sdk_bridge
{

/// Pure C++17 state machine and hardware-level safety guard for external UDP commands.
class BridgeCore
{
public:
  static constexpr double kLimitTolerance = 1e-6;

  explicit BridgeCore(uint64_t watchdog_timeout_ns = 500000000ULL) noexcept
  : watchdog_timeout_ns_(watchdog_timeout_ns)
  {
    q_.fill(0.0);
    dq_.fill(0.0);
    tau_.fill(0.0);
    hold_q_ = playground_sdk::kInitialJointPositions;
  }

  /// Update latest measured joint state from /joint_states.
  void update_joint_state(
    const std::array<double, playground_sdk::kNumJoints> & q,
    const std::array<double, playground_sdk::kNumJoints> & dq,
    const std::array<double, playground_sdk::kNumJoints> & tau) noexcept
  {
    q_ = q;
    dq_ = dq;
    tau_ = tau;
    if (!has_joint_state_) {
      if (robot_mode_ == playground_sdk::RobotMode::IDLE) {
        for (std::size_t i = 0; i < playground_sdk::kNumJoints; ++i) {
          hold_q_[i] = clamp_joint(i, q[i]);
        }
      }
      has_joint_state_ = true;
    }
  }

  /// Process an incoming command packet. Returns true if the packet was valid and accepted.
  bool on_command(
    const playground_sdk::RobotCommandPacket & cmd,
    uint64_t now_ns,
    double dt_sec) noexcept
  {
    if (cmd.magic != playground_sdk::kProtocolMagic ||
      cmd.version != playground_sdk::kProtocolVersion)
    {
      return false;
    }

    if (has_seq_ && static_cast<int32_t>(cmd.seq_num - last_seq_) <= 0) {
      return false;
    }

    const auto mode = static_cast<playground_sdk::CommandMode>(cmd.cmd_mode);
    switch (mode) {
      case playground_sdk::CommandMode::HOLD: {
        for (std::size_t i = 0; i < playground_sdk::kNumJoints; ++i) {
          hold_q_[i] = clamp_joint(i, has_joint_state_ ? q_[i] : hold_q_[i]);
        }
        robot_mode_ = playground_sdk::RobotMode::IDLE;
        has_seq_ = false;
        last_cmd_ns_ = now_ns;
        return true;
      }

      case playground_sdk::CommandMode::POSITION: {
        last_seq_ = cmd.seq_num;
        has_seq_ = true;
        last_cmd_ns_ = now_ns;

        for (std::size_t i = 0; i < playground_sdk::kNumJoints; ++i) {
          const double v = cmd.q_target[i];
          if (!std::isfinite(v) ||
            v < playground_sdk::kJointLowerLimits[i] - kLimitTolerance ||
            v > playground_sdk::kJointUpperLimits[i] + kLimitTolerance)
          {
            robot_mode_ = playground_sdk::RobotMode::LIMIT_VIOLATION;
            return true;
          }
        }
        for (std::size_t i = 0; i < playground_sdk::kNumJoints; ++i) {
          hold_q_[i] = clamp_joint(i, cmd.q_target[i]);
        }
        robot_mode_ = playground_sdk::RobotMode::EXTERNAL_CONTROL_ACTIVE;
        return true;
      }

      case playground_sdk::CommandMode::VELOCITY: {
        const bool starting_from_idle =
          (robot_mode_ == playground_sdk::RobotMode::IDLE && has_joint_state_);
        last_seq_ = cmd.seq_num;
        has_seq_ = true;
        last_cmd_ns_ = now_ns;

        for (std::size_t i = 0; i < playground_sdk::kNumJoints; ++i) {
          const double dq = cmd.dq_target[i];
          if (!std::isfinite(dq) ||
            std::abs(dq) > playground_sdk::kJointVelLimits[i] + kLimitTolerance)
          {
            robot_mode_ = playground_sdk::RobotMode::LIMIT_VIOLATION;
            return true;
          }
        }
        if (starting_from_idle) {
          for (std::size_t i = 0; i < playground_sdk::kNumJoints; ++i) {
            hold_q_[i] = clamp_joint(i, q_[i]);
          }
        }
        const double clamped_dt = std::max(0.0, dt_sec);
        for (std::size_t i = 0; i < playground_sdk::kNumJoints; ++i) {
          hold_q_[i] = clamp_joint(i, hold_q_[i] + cmd.dq_target[i] * clamped_dt);
        }
        robot_mode_ = playground_sdk::RobotMode::EXTERNAL_CONTROL_ACTIVE;
        return true;
      }
    }

    return false;
  }

  /// Check whether the external command stream has timed out. Returns true on transition to IDLE.
  bool check_watchdog(uint64_t now_ns) noexcept
  {
    if (robot_mode_ == playground_sdk::RobotMode::IDLE) {
      return false;
    }
    if (now_ns >= last_cmd_ns_ && (now_ns - last_cmd_ns_) > watchdog_timeout_ns_) {
      robot_mode_ = playground_sdk::RobotMode::IDLE;
      has_seq_ = false;
      return true;
    }
    return false;
  }

  /// Build a wire-format state packet from the latest state.
  [[nodiscard]] playground_sdk::RobotStatePacket build_state_packet(
    uint64_t now_ns,
    uint32_t seq_num) const noexcept
  {
    playground_sdk::RobotStatePacket pkt{};
    pkt.magic = playground_sdk::kProtocolMagic;
    pkt.version = playground_sdk::kProtocolVersion;
    pkt.robot_mode = static_cast<uint8_t>(robot_mode_);
    pkt.reserved = 0U;
    pkt.timestamp_ns = now_ns;
    pkt.seq_num = seq_num;
    pkt.reserved2 = 0U;
    for (std::size_t i = 0; i < playground_sdk::kNumJoints; ++i) {
      pkt.q[i] = q_[i];
      pkt.dq[i] = dq_[i];
      pkt.tau[i] = tau_[i];
    }
    return pkt;
  }

  [[nodiscard]] bool has_joint_state() const noexcept { return has_joint_state_; }
  [[nodiscard]] playground_sdk::RobotMode robot_mode() const noexcept { return robot_mode_; }
  [[nodiscard]] const std::array<double, playground_sdk::kNumJoints> & hold_q() const noexcept
  {
    return hold_q_;
  }

private:
  static double clamp_joint(std::size_t i, double val) noexcept
  {
    return std::clamp(
      val,
      playground_sdk::kJointLowerLimits[i],
      playground_sdk::kJointUpperLimits[i]);
  }

  uint64_t watchdog_timeout_ns_;
  bool has_joint_state_{false};
  bool has_seq_{false};
  uint32_t last_seq_{0U};
  uint64_t last_cmd_ns_{0U};
  playground_sdk::RobotMode robot_mode_{playground_sdk::RobotMode::IDLE};

  std::array<double, playground_sdk::kNumJoints> q_{};
  std::array<double, playground_sdk::kNumJoints> dq_{};
  std::array<double, playground_sdk::kNumJoints> tau_{};
  std::array<double, playground_sdk::kNumJoints> hold_q_{};
};

}  // namespace external_sdk_bridge
