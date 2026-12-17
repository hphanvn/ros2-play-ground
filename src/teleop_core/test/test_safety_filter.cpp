#include <gtest/gtest.h>

#include "teleop_core/jitter_stats.hpp"
#include "teleop_core/safety_filter.hpp"

using teleop_core::CommandSample;
using teleop_core::JitterStats;
using teleop_core::SafetyConfig;
using teleop_core::SafetyFilter;
using teleop_core::Twist6;
using teleop_core::WatchdogState;

TEST(SafetyFilterTest, RejectsStaleAndCountsDroppedPackets)
{
  SafetyFilter filter;
  CommandSample cmd;
  cmd.clutch_engaged = true;
  cmd.twist.linear = {0.1, 0.0, 0.0};

  cmd.seq = 1;
  EXPECT_TRUE(filter.ingest_command(cmd, 1'000'000'000));
  EXPECT_EQ(filter.dropped_packet_count(), 0U);

  // Gap: seq 2 was lost
  cmd.seq = 3;
  EXPECT_TRUE(filter.ingest_command(cmd, 1'020'000'000));
  EXPECT_EQ(filter.dropped_packet_count(), 1U);

  // Reordered/stale packet seq 2 arrives late -> rejected
  cmd.seq = 2;
  EXPECT_FALSE(filter.ingest_command(cmd, 1'030'000'000));
  EXPECT_EQ(filter.dropped_packet_count(), 2U);
  EXPECT_EQ(filter.last_accepted_seq(), 3U);
}

TEST(SafetyFilterTest, WatchdogTriggersSafeStopAndRequiresReclutch)
{
  SafetyConfig cfg;
  cfg.watchdog_timeout_ns = 100'000'000;  // 100 ms
  SafetyFilter filter(cfg);

  CommandSample cmd;
  cmd.seq = 1;
  cmd.clutch_engaged = true;
  cmd.twist.linear = {0.20, 0.0, 0.0};
  EXPECT_TRUE(filter.ingest_command(cmd, 1'000'000'000));

  // Healthy step at 10 ms
  Twist6 out = filter.step(1'010'000'000, 0.01);
  EXPECT_GT(out.linear.x, 0.0);
  EXPECT_EQ(filter.watchdog_state(), WatchdogState::OK);

  // Blackout > 100 ms -> SAFE_STOP & re-clutch latch
  for (int i = 0; i < 30; ++i) {
    out = filter.step(1'150'000'000 + static_cast<int64_t>(i) * 10'000'000, 0.01);
  }
  EXPECT_EQ(filter.watchdog_state(), WatchdogState::SAFE_STOP);
  EXPECT_TRUE(filter.requires_reclutch());
  EXPECT_NEAR(out.linear.x, 0.0, 1e-6);

  // New packet arrives without explicit re-clutch -> motion remains blocked
  cmd.seq = 2;
  EXPECT_TRUE(filter.ingest_command(cmd, 1'500'000'000));
  out = filter.step(1'510'000'000, 0.01);
  EXPECT_NEAR(out.linear.x, 0.0, 1e-6);

  // Explicit re-clutch restores motion, while still rejecting stale seq <= last_accepted_seq
  filter.set_clutch(true);
  EXPECT_FALSE(filter.requires_reclutch());
  EXPECT_EQ(filter.watchdog_state(), WatchdogState::OK);
  cmd.seq = 2;  // stale (last_accepted_seq == 2)
  EXPECT_FALSE(filter.ingest_command(cmd, 1'515'000'000));
  cmd.seq = 3;
  EXPECT_TRUE(filter.ingest_command(cmd, 1'520'000'000));
  out = filter.step(1'530'000'000, 0.01);
  EXPECT_GT(out.linear.x, 0.0);
}

TEST(SafetyFilterTest, OperatorClutchReleaseAndReengageClearsSafeStop)
{
  SafetyConfig cfg;
  cfg.watchdog_timeout_ns = 100'000'000;  // 100 ms
  SafetyFilter filter(cfg);

  CommandSample cmd;
  cmd.seq = 1;
  cmd.clutch_engaged = true;
  cmd.twist.linear = {0.20, 0.0, 0.0};
  EXPECT_TRUE(filter.ingest_command(cmd, 1'000'000'000));
  filter.step(1'150'000'000, 0.01);
  EXPECT_EQ(filter.watchdog_state(), WatchdogState::SAFE_STOP);
  EXPECT_TRUE(filter.requires_reclutch());

  // Release dead-man clutch then re-engage
  cmd.seq = 2;
  cmd.clutch_engaged = false;
  EXPECT_TRUE(filter.ingest_command(cmd, 1'200'000'000));
  EXPECT_TRUE(filter.requires_reclutch());

  cmd.seq = 3;
  cmd.clutch_engaged = true;
  EXPECT_TRUE(filter.ingest_command(cmd, 1'220'000'000));
  EXPECT_FALSE(filter.requires_reclutch());
  EXPECT_EQ(filter.watchdog_state(), WatchdogState::OK);
  const Twist6 out = filter.step(1'230'000'000, 0.01);
  EXPECT_GT(out.linear.x, 0.0);
}

TEST(SafetyFilterTest, EstopZerosImmediatelyAndResets)
{
  SafetyFilter filter;
  CommandSample cmd;
  cmd.seq = 1;
  cmd.clutch_engaged = true;
  cmd.twist.linear = {0.25, 0.0, 0.0};
  filter.ingest_command(cmd, 1'000'000'000);
  Twist6 out = filter.step(1'050'000'000, 0.05);
  EXPECT_GT(out.linear.x, 0.05);

  filter.trigger_estop();
  out = filter.step(1'060'000'000, 0.01);
  EXPECT_EQ(filter.watchdog_state(), WatchdogState::ESTOP);
  EXPECT_DOUBLE_EQ(out.linear.x, 0.0);

  filter.reset_estop();
  EXPECT_FALSE(filter.estop_active());
  EXPECT_EQ(filter.watchdog_state(), WatchdogState::OK);
}

TEST(SafetyFilterTest, WorkspaceBoxAndCautiousModeClampVelocity)
{
  SafetyConfig cfg;
  cfg.workspace_max.x = 0.50;
  cfg.initial_ee_pos = {0.50, 0.0, 0.45};
  cfg.cautious_scale = 0.5;
  SafetyFilter filter(cfg);

  CommandSample cmd;
  cmd.seq = 1;
  cmd.clutch_engaged = true;
  cmd.twist.linear = {0.20, 0.20, 0.0};
  filter.set_safety_mode(2);  // CAUTIOUS
  filter.ingest_command(cmd, 1'000'000'000);

  Twist6 out{};
  for (int i = 0; i < 20; ++i) {
    const int64_t t_ns = 1'000'000'000 + static_cast<int64_t>(i) * 10'000'000;
    cmd.seq = static_cast<uint64_t>(i + 1);
    filter.ingest_command(cmd, t_ns);
    out = filter.step(t_ns, 0.01);
  }
  // +X velocity is blocked at workspace_max.x, while +Y ramps up under cautious scale (<= 0.10 m/s)
  EXPECT_DOUBLE_EQ(out.linear.x, 0.0);
  EXPECT_GT(out.linear.y, 0.0);
  EXPECT_LE(out.linear.y, 0.10 + 1e-9);
}

TEST(JitterStatsTest, ComputesPercentiles)
{
  JitterStats<16> stats;
  for (int i = 1; i <= 10; ++i) {
    stats.record(static_cast<double>(i) * 10.0);
  }
  const auto pct = stats.compute();
  EXPECT_EQ(pct.count, 10U);
  EXPECT_GE(pct.p50_us, 40.0);
  EXPECT_LE(pct.p50_us, 60.0);
  EXPECT_GE(pct.p95_us, 90.0);
  EXPECT_GE(pct.p99_us, 90.0);
}
