#include <cmath>

#include <gtest/gtest.h>

#include "teleop_core/arm_kinematics.hpp"

using teleop_core::ArmKinematics;
using teleop_core::JacobianMat;
using teleop_core::JointVec;
using teleop_core::TwistVec;

TEST(ArmKinematicsTest, ZeroPoseForwardKinematicsMatchesUrdf)
{
  ArmKinematics kin;
  const Eigen::Isometry3d ee = kin.forward_kinematics(JointVec::Zero());
  const Eigen::Vector3d p = ee.translation();
  EXPECT_NEAR(p.x(), 0.53, 1e-9);
  EXPECT_NEAR(p.y(), 0.00, 1e-9);
  EXPECT_NEAR(p.z(), 0.57, 1e-9);
}

TEST(ArmKinematicsTest, GeometricJacobianMatchesFiniteDifference)
{
  ArmKinematics kin;
  const JointVec q = ArmKinematics::ready_pose();
  const JacobianMat J = kin.geometric_jacobian(q);

  constexpr double eps = 1e-6;
  const Eigen::Isometry3d T0 = kin.forward_kinematics(q);

  for (int col = 0; col < 6; ++col) {
    JointVec qp = q;
    JointVec qm = q;
    qp(col) += eps;
    qm(col) -= eps;

    const Eigen::Isometry3d Tp = kin.forward_kinematics(qp);
    const Eigen::Isometry3d Tm = kin.forward_kinematics(qm);

    const Eigen::Vector3d dp = (Tp.translation() - Tm.translation()) / (2.0 * eps);
    EXPECT_NEAR(J(0, col), dp.x(), 1e-5);
    EXPECT_NEAR(J(1, col), dp.y(), 1e-5);
    EXPECT_NEAR(J(2, col), dp.z(), 1e-5);

    // Rotational Jacobian check via dR/dq * R^T skew-symmetric extraction
    const Eigen::Matrix3d dR = (Tp.linear() - Tm.linear()) / (2.0 * eps);
    const Eigen::Matrix3d skew = dR * T0.linear().transpose();
    EXPECT_NEAR(J(3, col), skew(2, 1), 1e-5);
    EXPECT_NEAR(J(4, col), skew(0, 2), 1e-5);
    EXPECT_NEAR(J(5, col), skew(1, 0), 1e-5);
  }
}

TEST(ArmKinematicsTest, DlsDampsVelocityAtSingularityComparedToRawPseudoInverse)
{
  ArmKinematics kin;
  const JointVec q_sing = ArmKinematics::singular_pose();
  TwistVec v_des;
  v_des << 0.0, 0.0, 0.10, 0.0, 0.10, 0.0;

  const auto raw = kin.solve_dls_ik(q_sing, v_des, 0.0, 2.0);
  const auto damped = kin.solve_dls_ik(q_sing, v_des, 0.10, 2.0);

  EXPECT_LT(raw.sigma_min, 0.05);
  EXPECT_LT(damped.dq_unclamped.norm(), raw.dq_unclamped.norm());
  for (int i = 0; i < 6; ++i) {
    EXPECT_LE(std::abs(damped.dq_clamped(i)), 2.0 + 1e-9);
  }
}

TEST(ArmKinematicsTest, ClampsJointLimits)
{
  ArmKinematics kin;
  JointVec q_over;
  q_over << 10.0, -10.0, 5.0, -5.0, 3.0, -10.0;
  const JointVec clamped = kin.clamp_joints(q_over);
  for (int i = 0; i < 6; ++i) {
    EXPECT_GE(clamped(i), kin.lower_limits()[static_cast<std::size_t>(i)]);
    EXPECT_LE(clamped(i), kin.upper_limits()[static_cast<std::size_t>(i)]);
  }
}
