#include <gtest/gtest.h>

#include <array>
#include <cstddef>
#include <cstdint>

#include "external_sdk_bridge/bridge_core.hpp"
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
