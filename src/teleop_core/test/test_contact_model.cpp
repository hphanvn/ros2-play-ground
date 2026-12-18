#include <gtest/gtest.h>

#include <Eigen/Geometry>

#include "teleop_core/arm_kinematics.hpp"
#include "teleop_core/contact_model.hpp"

TEST(WorkcellContactModelTest, FreeSpaceProducesZeroForce)
{
  teleop_core::WorkcellContactModel model;
  teleop_core::ArmKinematics kin;
  const Eigen::Isometry3d t_ready = kin.forward_kinematics(teleop_core::ArmKinematics::ready_pose());

  const auto res = model.evaluate(t_ready);
  EXPECT_FALSE(res.in_contact);
  EXPECT_EQ(res.object_name, "FREE");
  EXPECT_DOUBLE_EQ(res.force_norm, 0.0);
}

TEST(WorkcellContactModelTest, DetectsRedCubeGreenCanisterBlueCubeAndWorkbench)
{
  teleop_core::WorkcellContactModel model;

  auto make_downward_ee = [](double x, double y, double z_ee) {
    Eigen::Isometry3d tf = Eigen::Isometry3d::Identity();
    tf.translation() = Eigen::Vector3d(x, y, z_ee);
    tf.linear() = Eigen::AngleAxisd(1.57079632679, Eigen::Vector3d::UnitY()).toRotationMatrix();
    return tf;
  };

  // Probe is 0.045m ahead of ee_link (+X_ee = -Z_base), radius = 0.026m.
  // Red cube top is z = 0.070; z_ee = 0.125 -> p_tip.z = 0.080 -> pen = 0.016m (~10.4 N).
  const auto red_res = model.evaluate(make_downward_ee(0.52, 0.16, 0.125));
  EXPECT_TRUE(red_res.in_contact);
  EXPECT_EQ(red_res.object_name, "RED CUBE");
  EXPECT_NEAR(red_res.force_norm, 10.4, 0.5);
  EXPECT_GT(red_res.normal_world.z(), 0.9);

  // Green canister top is z = 0.090 -> z_ee = 0.145 -> p_tip.z = 0.100 -> pen = 0.016m.
  const auto grn_res = model.evaluate(make_downward_ee(0.58, -0.15, 0.145));
  EXPECT_TRUE(grn_res.in_contact);
  EXPECT_EQ(grn_res.object_name, "GREEN CANISTER");
  EXPECT_GT(grn_res.force_norm, 8.0);

  // Blue cube top is z = 0.065 -> z_ee = 0.120 -> p_tip.z = 0.075 -> pen = 0.016m.
  const auto blu_res = model.evaluate(make_downward_ee(0.70, 0.02, 0.120));
  EXPECT_TRUE(blu_res.in_contact);
  EXPECT_EQ(blu_res.object_name, "BLUE CUBE");
  EXPECT_GT(blu_res.force_norm, 8.0);

  // Open workbench top at (0.40, 0.28, z=0.0) -> z_ee = 0.055 -> p_tip.z = 0.010 -> pen = 0.016m.
  const auto wb_res = model.evaluate(make_downward_ee(0.40, 0.28, 0.055));
  EXPECT_TRUE(wb_res.in_contact);
  EXPECT_EQ(wb_res.object_name, "WORKBENCH");
  EXPECT_GT(wb_res.force_norm, 8.0);
}

TEST(WorkcellContactModelTest, CompliantStopPreventsDeepClipping)
{
  teleop_core::WorkcellContactModel model;

  Eigen::Isometry3d deep_into_table = Eigen::Isometry3d::Identity();
  deep_into_table.translation() = Eigen::Vector3d(0.40, 0.28, 0.030);
  deep_into_table.linear() =
    Eigen::AngleAxisd(1.57079632679, Eigen::Vector3d::UnitY()).toRotationMatrix();

  const Eigen::Vector3d stopped_pos = model.apply_compliant_stop(deep_into_table, 0.022);
  Eigen::Isometry3d stopped_tf = deep_into_table;
  stopped_tf.translation() = stopped_pos;

  const auto res = model.evaluate(stopped_tf);
  EXPECT_TRUE(res.in_contact);
  EXPECT_LE(res.penetration_m, 0.0225);
  EXPECT_GT(stopped_pos.z(), deep_into_table.translation().z());
}
