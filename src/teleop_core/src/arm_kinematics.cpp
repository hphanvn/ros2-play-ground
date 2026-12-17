#include "teleop_core/arm_kinematics.hpp"

#include <algorithm>
#include <cmath>

namespace teleop_core
{
namespace
{

struct JointLinkSpec
{
  Eigen::Vector3d offset;
  Eigen::Vector3d axis;
};

std::array<JointLinkSpec, 6> make_chain_specs()
{
  return {{
    {Eigen::Vector3d(0.0, 0.0, 0.12), Eigen::Vector3d(0.0, 0.0, 1.0)},   // joint1: Z
    {Eigen::Vector3d(0.0, 0.0, 0.10), Eigen::Vector3d(0.0, 1.0, 0.0)},   // joint2: Y
    {Eigen::Vector3d(0.0, 0.0, 0.35), Eigen::Vector3d(0.0, 1.0, 0.0)},   // joint3: Y
    {Eigen::Vector3d(0.20, 0.0, 0.0), Eigen::Vector3d(1.0, 0.0, 0.0)},   // joint4: X
    {Eigen::Vector3d(0.15, 0.0, 0.0), Eigen::Vector3d(0.0, 1.0, 0.0)},   // joint5: Y
    {Eigen::Vector3d(0.10, 0.0, 0.0), Eigen::Vector3d(1.0, 0.0, 0.0)}    // joint6: X
  }};
}

const Eigen::Vector3d kEeOffsetFromLink6(0.08, 0.0, 0.0);

}  // namespace

Eigen::Isometry3d ArmKinematics::forward_kinematics(const JointVec & q) const
{
  const auto chain = make_chain_specs();
  Eigen::Isometry3d tf = Eigen::Isometry3d::Identity();

  for (int i = 0; i < 6; ++i) {
    tf.translate(chain[static_cast<std::size_t>(i)].offset);
    tf.rotate(Eigen::AngleAxisd(q(i), chain[static_cast<std::size_t>(i)].axis));
  }
  tf.translate(kEeOffsetFromLink6);
  return tf;
}

JacobianMat ArmKinematics::geometric_jacobian(const JointVec & q) const
{
  const auto chain = make_chain_specs();
  std::array<Eigen::Vector3d, 6> joint_origins;
  std::array<Eigen::Vector3d, 6> joint_axes_world;

  Eigen::Isometry3d tf = Eigen::Isometry3d::Identity();
  for (int i = 0; i < 6; ++i) {
    const auto idx = static_cast<std::size_t>(i);
    tf.translate(chain[idx].offset);
    joint_origins[idx] = tf.translation();
    joint_axes_world[idx] = tf.linear() * chain[idx].axis;
    tf.rotate(Eigen::AngleAxisd(q(i), chain[idx].axis));
  }
  tf.translate(kEeOffsetFromLink6);
  const Eigen::Vector3d p_ee = tf.translation();

  JacobianMat J = JacobianMat::Zero();
  for (int i = 0; i < 6; ++i) {
    const auto idx = static_cast<std::size_t>(i);
    const Eigen::Vector3d & z = joint_axes_world[idx];
    const Eigen::Vector3d & p = joint_origins[idx];
    J.block<3, 1>(0, i) = z.cross(p_ee - p);
    J.block<3, 1>(3, i) = z;
  }
  return J;
}

IkResult ArmKinematics::solve_dls_ik(
  const JointVec & q,
  const TwistVec & v_des,
  double damping_lambda,
  double max_joint_vel) const
{
  IkResult res;
  const JacobianMat J = geometric_jacobian(q);

  Eigen::JacobiSVD<JacobianMat> svd(J, Eigen::ComputeFullU | Eigen::ComputeFullV);
  const auto & s = svd.singularValues();
  res.sigma_min = s(5);
  double manip = 1.0;
  for (int i = 0; i < 6; ++i) {
    manip *= s(i);
  }
  res.manipulability = manip;

  if (damping_lambda > 0.0) {
    // Damped Least Squares avoids unbounded joint velocities near kinematic singularities.
    const double lam2 = damping_lambda * damping_lambda;
    const JacobianMat A = J * J.transpose() + lam2 * JacobianMat::Identity();
    res.dq_unclamped = J.transpose() * A.ldlt().solve(v_des);
  } else {
    // Raw pseudo-inverse (tiny cutoff) lets Lab 4 learners observe velocity blow-up firsthand.
    JointVec inv_s = JointVec::Zero();
    for (int i = 0; i < 6; ++i) {
      inv_s(i) = (s(i) > 1e-6) ? (1.0 / s(i)) : 0.0;
    }
    res.dq_unclamped = svd.matrixV() * inv_s.asDiagonal() * svd.matrixU().transpose() * v_des;
  }

  res.dq_clamped = res.dq_unclamped;
  const double v_lim = std::max(0.01, max_joint_vel);
  for (int i = 0; i < 6; ++i) {
    const auto idx = static_cast<std::size_t>(i);
    res.dq_clamped(i) = std::clamp(res.dq_clamped(i), -v_lim, v_lim);
    if (q(i) <= lower_limits_[idx] && res.dq_clamped(i) < 0.0) {
      res.dq_clamped(i) = 0.0;
    }
    if (q(i) >= upper_limits_[idx] && res.dq_clamped(i) > 0.0) {
      res.dq_clamped(i) = 0.0;
    }
  }
  return res;
}

JointVec ArmKinematics::clamp_joints(const JointVec & q) const
{
  JointVec out = q;
  for (int i = 0; i < 6; ++i) {
    const auto idx = static_cast<std::size_t>(i);
    out(i) = std::clamp(out(i), lower_limits_[idx], upper_limits_[idx]);
  }
  return out;
}

}  // namespace teleop_core
