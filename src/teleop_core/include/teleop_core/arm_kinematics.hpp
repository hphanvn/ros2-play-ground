#pragma once

#include <array>

#include <Eigen/Dense>
#include <Eigen/Geometry>

namespace teleop_core
{

using JointVec = Eigen::Matrix<double, 6, 1>;
using TwistVec = Eigen::Matrix<double, 6, 1>;  // [vx, vy, vz, wx, wy, wz]
using JacobianMat = Eigen::Matrix<double, 6, 6>;

struct IkResult
{
  JointVec dq_clamped{JointVec::Zero()};
  JointVec dq_unclamped{JointVec::Zero()};
  double sigma_min{0.0};
  double manipulability{0.0};
};

/// Analytical forward kinematics, geometric Jacobian, and Damped Least Squares (DLS)
/// inverse velocity kinematics matching `arm_description/urdf/six_dof_arm.urdf.xacro`.
class ArmKinematics
{
public:
  ArmKinematics() = default;

  [[nodiscard]] Eigen::Isometry3d forward_kinematics(const JointVec & q) const;
  [[nodiscard]] JacobianMat geometric_jacobian(const JointVec & q) const;

  /// Solve dq = J^T (J J^T + lambda^2 I)^-1 v_des when lambda > 0, or raw SVD
  /// pseudo-inverse when lambda <= 0 (useful for observing singularity blow-up).
  [[nodiscard]] IkResult solve_dls_ik(
    const JointVec & q,
    const TwistVec & v_des,
    double damping_lambda,
    double max_joint_vel = 2.0) const;

  [[nodiscard]] JointVec clamp_joints(const JointVec & q) const;

  [[nodiscard]] const std::array<double, 6> & lower_limits() const noexcept { return lower_limits_; }
  [[nodiscard]] const std::array<double, 6> & upper_limits() const noexcept { return upper_limits_; }

  static JointVec ready_pose()
  {
    JointVec q;
    q << 0.0, 0.25, -0.35, 0.0, 0.55, 0.0;
    return q;
  }

  static JointVec singular_pose()
  {
    JointVec q;
    q << 0.0, 0.0, -1.55, 0.0, 0.01, 0.0;
    return q;
  }

private:
  std::array<double, 6> lower_limits_{-2.8, -1.57, -2.2, -2.8, -2.0, -3.14};
  std::array<double, 6> upper_limits_{2.8, 1.57, 2.2, 2.8, 2.0, 3.14};
};

}  // namespace teleop_core
