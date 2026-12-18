#pragma once

#include <algorithm>
#include <cmath>

#include <Eigen/Dense>
#include <Eigen/Geometry>

#include "teleop_core/arm_kinematics.hpp"

namespace teleop_core
{

/// Bounded 6-DoF Cartesian pose-tracking and joint-preset interpolation helper
/// built on `ArmKinematics` for smooth RViz2 interactive marker control.
class PoseTrackingIk
{
public:
  explicit PoseTrackingIk(const ArmKinematics & kin = ArmKinematics())
  : kin_(kin)
  {
  }

  [[nodiscard]] const ArmKinematics & kinematics() const noexcept { return kin_; }

  /// Take one bounded DLS-IK step from `q_cur` toward `target_pose` over `dt` seconds.
  [[nodiscard]] JointVec step_toward_pose(
    const JointVec & q_cur,
    const Eigen::Isometry3d & target_pose,
    double dt,
    double kp_pos = 6.0,
    double kp_rot = 5.0,
    double max_lin_vel = 0.6,
    double max_ang_vel = 1.8,
    double damping_lambda = 0.08,
    double max_joint_vel = 1.8) const
  {
    if (dt <= 0.0) {
      return kin_.clamp_joints(q_cur);
    }

    const Eigen::Isometry3d t_cur = kin_.forward_kinematics(q_cur);
    const Eigen::Vector3d e_pos = target_pose.translation() - t_cur.translation();

    const Eigen::Matrix3d r_err = target_pose.linear() * t_cur.linear().transpose();
    const Eigen::AngleAxisd aa(r_err);
    double angle = aa.angle();
    constexpr double kPi = 3.14159265358979323846;
    if (angle > kPi) {
      angle -= 2.0 * kPi;
    } else if (angle < -kPi) {
      angle += 2.0 * kPi;
    }
    Eigen::Vector3d e_rot = Eigen::Vector3d::Zero();
    if (std::abs(angle) > 1e-9 && aa.axis().allFinite()) {
      e_rot = aa.axis() * angle;
    }

    Eigen::Vector3d v_des = kp_pos * e_pos;
    const double v_norm = v_des.norm();
    if (v_norm > max_lin_vel && v_norm > 1e-12) {
      v_des *= (max_lin_vel / v_norm);
    }

    Eigen::Vector3d w_des = kp_rot * e_rot;
    const double w_norm = w_des.norm();
    if (w_norm > max_ang_vel && w_norm > 1e-12) {
      w_des *= (max_ang_vel / w_norm);
    }

    TwistVec twist;
    twist.head<3>() = v_des;
    twist.tail<3>() = w_des;

    const IkResult ik = kin_.solve_dls_ik(q_cur, twist, damping_lambda, max_joint_vel);
    return kin_.clamp_joints(q_cur + ik.dq_clamped * dt);
  }

  /// Take one velocity-bounded joint-space step from `q_cur` toward `q_target`.
  [[nodiscard]] JointVec step_toward_joints(
    const JointVec & q_cur,
    const JointVec & q_target,
    double dt,
    double max_joint_vel = 1.5) const
  {
    const JointVec clamped_target = kin_.clamp_joints(q_target);
    if (dt <= 0.0) {
      return kin_.clamp_joints(q_cur);
    }
    const double max_step = std::max(0.001, max_joint_vel) * dt;
    JointVec out = q_cur;
    for (int i = 0; i < 6; ++i) {
      const double diff = clamped_target(i) - q_cur(i);
      out(i) = q_cur(i) + std::clamp(diff, -max_step, max_step);
    }
    return kin_.clamp_joints(out);
  }

  static JointVec ready_pose()
  {
    return ArmKinematics::ready_pose();
  }

  /// End-effector pose angled downward over the tabletop props (cubes, canister, pad).
  static JointVec workbench_inspect_pose()
  {
    JointVec q;
    q << 0.0, 0.30, 0.10, 0.0, 0.95, 0.0;
    return q;
  }

private:
  ArmKinematics kin_;
};

}  // namespace teleop_core
