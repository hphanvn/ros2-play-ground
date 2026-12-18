#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <vector>

#include "external_sdk_bridge/bridge_core.hpp"
#include "external_sdk_bridge/sim_camera_renderer.hpp"
#include "playground_sdk_protocol.hpp"

namespace
{

playground_sdk::RobotCommandPacket make_cmd(
  playground_sdk::CommandMode mode,
  uint32_t seq_num)
{
  playground_sdk::RobotCommandPacket pkt{};
  pkt.magic = playground_sdk::kProtocolMagic;
  pkt.version = playground_sdk::kProtocolVersion;
  pkt.cmd_mode = static_cast<uint8_t>(mode);
  pkt.seq_num = seq_num;
  for (std::size_t i = 0; i < playground_sdk::kNumJoints; ++i) {
    pkt.q_target[i] = playground_sdk::kInitialJointPositions[i];
    pkt.dq_target[i] = 0.0;
  }
  return pkt;
}

}  // namespace

TEST(ExternalSdkBridgeTest, PacketWireLayout)
{
  EXPECT_EQ(sizeof(playground_sdk::RobotStatePacket), 168U);
  EXPECT_EQ(sizeof(playground_sdk::RobotCommandPacket), 112U);
  EXPECT_EQ(offsetof(playground_sdk::RobotStatePacket, timestamp_ns), 8U);
  EXPECT_EQ(offsetof(playground_sdk::RobotStatePacket, seq_num), 16U);
  EXPECT_EQ(offsetof(playground_sdk::RobotStatePacket, q), 24U);
  EXPECT_EQ(offsetof(playground_sdk::RobotStatePacket, dq), 72U);
  EXPECT_EQ(offsetof(playground_sdk::RobotStatePacket, tau), 120U);
  EXPECT_EQ(offsetof(playground_sdk::RobotCommandPacket, q_target), 16U);
  EXPECT_EQ(offsetof(playground_sdk::RobotCommandPacket, dq_target), 64U);
}

TEST(ExternalSdkBridgeTest, PositionCommandAndWatchdogHold)
{
  external_sdk_bridge::BridgeCore core(500000000ULL);
  core.update_joint_state(
    playground_sdk::kInitialJointPositions,
    {0.0, 0.0, 0.0, 0.0, 0.0, 0.0},
    {0.0, 0.0, 0.0, 0.0, 0.0, 0.0});

  auto cmd = make_cmd(playground_sdk::CommandMode::POSITION, 1U);
  cmd.q_target[0] = 0.35;
  EXPECT_TRUE(core.on_command(cmd, 1000000000ULL, 0.01));
  EXPECT_EQ(core.robot_mode(), playground_sdk::RobotMode::EXTERNAL_CONTROL_ACTIVE);
  EXPECT_DOUBLE_EQ(core.hold_q()[0], 0.35);

  // Stale sequence number is rejected while active.
  auto stale = make_cmd(playground_sdk::CommandMode::POSITION, 1U);
  stale.q_target[0] = 0.10;
  EXPECT_FALSE(core.on_command(stale, 1100000000ULL, 0.01));
  EXPECT_DOUBLE_EQ(core.hold_q()[0], 0.35);

  // Watchdog expires after >500ms, returns to IDLE and holds 0.35.
  EXPECT_FALSE(core.check_watchdog(1400000000ULL));
  EXPECT_TRUE(core.check_watchdog(1600000000ULL));
  EXPECT_EQ(core.robot_mode(), playground_sdk::RobotMode::IDLE);
  EXPECT_DOUBLE_EQ(core.hold_q()[0], 0.35);

  // New client session starting at seq_num = 1 is accepted after IDLE reset.
  auto reconnect = make_cmd(playground_sdk::CommandMode::POSITION, 1U);
  reconnect.q_target[0] = 0.20;
  EXPECT_TRUE(core.on_command(reconnect, 2000000000ULL, 0.01));
  EXPECT_EQ(core.robot_mode(), playground_sdk::RobotMode::EXTERNAL_CONTROL_ACTIVE);
  EXPECT_DOUBLE_EQ(core.hold_q()[0], 0.20);
}

TEST(ExternalSdkBridgeTest, VelocityIntegrationAndLimitGuard)
{
  external_sdk_bridge::BridgeCore core(500000000ULL);
  core.update_joint_state(
    playground_sdk::kInitialJointPositions,
    {0.0, 0.0, 0.0, 0.0, 0.0, 0.0},
    {0.0, 0.0, 0.0, 0.0, 0.0, 0.0});

  auto vel_cmd = make_cmd(playground_sdk::CommandMode::VELOCITY, 1U);
  vel_cmd.dq_target[0] = 1.0;
  EXPECT_TRUE(core.on_command(vel_cmd, 1000000000ULL, 0.1));
  EXPECT_EQ(core.robot_mode(), playground_sdk::RobotMode::EXTERNAL_CONTROL_ACTIVE);
  EXPECT_NEAR(core.hold_q()[0], 0.1, 1e-9);

  // Out-of-bounds position target triggers LIMIT_VIOLATION and preserves hold_q.
  auto bad_pos = make_cmd(playground_sdk::CommandMode::POSITION, 2U);
  bad_pos.q_target[0] = 5.0;
  EXPECT_TRUE(core.on_command(bad_pos, 1050000000ULL, 0.01));
  EXPECT_EQ(core.robot_mode(), playground_sdk::RobotMode::LIMIT_VIOLATION);
  EXPECT_NEAR(core.hold_q()[0], 0.1, 1e-9);

  // Out-of-bounds velocity target also triggers LIMIT_VIOLATION.
  auto bad_vel = make_cmd(playground_sdk::CommandMode::VELOCITY, 3U);
  bad_vel.dq_target[0] = 10.0;
  EXPECT_TRUE(core.on_command(bad_vel, 1100000000ULL, 0.01));
  EXPECT_EQ(core.robot_mode(), playground_sdk::RobotMode::LIMIT_VIOLATION);
  EXPECT_NEAR(core.hold_q()[0], 0.1, 1e-9);
}

TEST(ExternalSdkBridgeTest, CommandBeforeFirstJointStateNotOverwritten)
{
  external_sdk_bridge::BridgeCore core(500000000ULL);
  auto cmd = make_cmd(playground_sdk::CommandMode::POSITION, 1U);
  cmd.q_target[0] = 0.42;
  EXPECT_TRUE(core.on_command(cmd, 1000000000ULL, 0.01));
  EXPECT_EQ(core.robot_mode(), playground_sdk::RobotMode::EXTERNAL_CONTROL_ACTIVE);

  core.update_joint_state(
    {0.0, 0.0, 0.0, 0.0, 0.0, 0.0},
    {0.0, 0.0, 0.0, 0.0, 0.0, 0.0},
    {0.0, 0.0, 0.0, 0.0, 0.0, 0.0});
  EXPECT_TRUE(core.has_joint_state());
  EXPECT_DOUBLE_EQ(core.hold_q()[0], 0.42);
}

TEST(ExternalSdkBridgeTest, VelocityAfterIdleIntegratesFromMeasuredState)
{
  external_sdk_bridge::BridgeCore core(500000000ULL);
  core.update_joint_state(
    {0.0, 0.25, -0.35, 0.0, 0.55, 0.0},
    {0.0, 0.0, 0.0, 0.0, 0.0, 0.0},
    {0.0, 0.0, 0.0, 0.0, 0.0, 0.0});

  // Simulate local mouse control moving joint1 while bridge is IDLE.
  core.update_joint_state(
    {0.60, 0.25, -0.35, 0.0, 0.55, 0.0},
    {0.0, 0.0, 0.0, 0.0, 0.0, 0.0},
    {0.0, 0.0, 0.0, 0.0, 0.0, 0.0});

  auto vel_cmd = make_cmd(playground_sdk::CommandMode::VELOCITY, 1U);
  vel_cmd.dq_target[0] = 0.5;
  EXPECT_TRUE(core.on_command(vel_cmd, 1000000000ULL, 0.1));
  EXPECT_EQ(core.robot_mode(), playground_sdk::RobotMode::EXTERNAL_CONTROL_ACTIVE);
  EXPECT_NEAR(core.hold_q()[0], 0.65, 1e-9);
}

TEST(SimCameraRendererTest, RendersWorkcellAndRespondsToJointMotion)
{
  external_sdk_bridge::SimCameraRenderer renderer(160U, 120U);
  std::vector<uint8_t> frame_a;
  std::vector<uint8_t> frame_b;

  const std::array<double, 6> q_ready = playground_sdk::kInitialJointPositions;
  const std::array<double, 6> q_inspect{0.0, 0.30, 0.10, 0.0, 0.95, 0.0};

  renderer.render(q_ready, 0U, frame_a);
  renderer.render(q_inspect, 1U, frame_b);

  ASSERT_EQ(frame_a.size(), 160U * 120U * 3U);
  ASSERT_EQ(frame_b.size(), 160U * 120U * 3U);

  // Image must contain varied scene colors rather than a solid fill.
  const auto [min_it, max_it] = std::minmax_element(frame_a.begin(), frame_a.end());
  EXPECT_GT(*max_it - *min_it, 40U);

  // Moving the wrist camera must produce a meaningfully different rendered view.
  std::size_t diff_bytes = 0U;
  for (std::size_t i = 0; i < frame_a.size(); ++i) {
    if (std::abs(static_cast<int>(frame_a[i]) - static_cast<int>(frame_b[i])) > 8) {
      ++diff_bytes;
    }
  }
  EXPECT_GT(diff_bytes, 1000U);

  // Extreme / singular joint configuration must remain safe and bounded.
  std::vector<uint8_t> frame_extreme;
  renderer.render({-2.8, -1.57, 2.2, 2.8, -2.0, 3.14}, 2U, frame_extreme);
  EXPECT_EQ(frame_extreme.size(), 160U * 120U * 3U);

  // Active contact force illuminates the left-margin HUD force gauge and alert strip.
  std::vector<uint8_t> frame_free;
  std::vector<uint8_t> frame_force;
  renderer.render(q_ready, 0U, frame_free, 0.0);
  renderer.render(q_ready, 0U, frame_force, 20.0);
  std::size_t hud_diff = 0U;
  for (std::size_t i = 0; i < frame_free.size(); ++i) {
    if (std::abs(static_cast<int>(frame_free[i]) - static_cast<int>(frame_force[i])) > 20) {
      ++hud_diff;
    }
  }
  EXPECT_GT(hud_diff, 400U);
}
