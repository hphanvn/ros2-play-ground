#include <gtest/gtest.h>

#include <cmath>

#include <Eigen/Geometry>

#include "teleop_core/pose_tracking_ik.hpp"

TEST(PoseTrackingIkTest, ConvergesToReachablePoseWithinLimits)
{
  teleop_core::PoseTrackingIk tracker;
  teleop_core::JointVec q = teleop_core::PoseTrackingIk::ready_pose();

  teleop_core::JointVec q_goal = q;
  q_goal(0) += 0.25;
  q_goal(2) += 0.20;
  q_goal(4) += 0.20;
  const Eigen::Isometry3d target = tracker.kinematics().forward_kinematics(q_goal);

  for (int step = 0; step < 150; ++step) {
    q = tracker.step_toward_pose(q, target, 0.02);
  }

  const Eigen::Isometry3d reached = tracker.kinematics().forward_kinematics(q);
  EXPECT_LT((target.translation() - reached.translation()).norm(), 5e-3);
  const Eigen::AngleAxisd rot_err(target.linear() * reached.linear().transpose());
  EXPECT_LT(std::abs(rot_err.angle()), 0.05);

  const auto & lo = tracker.kinematics().lower_limits();
  const auto & hi = tracker.kinematics().upper_limits();
  for (int i = 0; i < 6; ++i) {
    EXPECT_TRUE(std::isfinite(q(i)));
    EXPECT_GE(q(i), lo[static_cast<std::size_t>(i)]);
    EXPECT_LE(q(i), hi[static_cast<std::size_t>(i)]);
  }
}

TEST(PoseTrackingIkTest, OutOfReachTargetStaysFiniteAndBounded)
{
  teleop_core::PoseTrackingIk tracker;
  teleop_core::JointVec q = teleop_core::PoseTrackingIk::ready_pose();

  Eigen::Isometry3d unreachable = Eigen::Isometry3d::Identity();
  unreachable.translation() = Eigen::Vector3d(3.0, 2.0, 2.0);

  for (int step = 0; step < 50; ++step) {
    const teleop_core::JointVec next = tracker.step_toward_pose(q, unreachable, 0.02);
    for (int i = 0; i < 6; ++i) {
      EXPECT_TRUE(std::isfinite(next(i)));
      EXPECT_LE(std::abs(next(i) - q(i)), 1.8 * 0.02 + 1e-6);
    }
    q = next;
  }
}

TEST(PoseTrackingIkTest, JointPresetRampsSmoothly)
{
  teleop_core::PoseTrackingIk tracker;
  teleop_core::JointVec q = teleop_core::PoseTrackingIk::ready_pose();
  const teleop_core::JointVec goal = teleop_core::PoseTrackingIk::workbench_inspect_pose();

  for (int step = 0; step < 100; ++step) {
    const teleop_core::JointVec next = tracker.step_toward_joints(q, goal, 0.02, 1.5);
    for (int i = 0; i < 6; ++i) {
      EXPECT_LE(std::abs(next(i) - q(i)), 1.5 * 0.02 + 1e-9);
    }
    q = next;
  }
  EXPECT_LT((goal - q).norm(), 1e-4);
}
