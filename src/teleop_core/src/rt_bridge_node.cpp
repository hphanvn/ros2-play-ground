#include <atomic>
#include <cerrno>
#include <chrono>
#include <cstdint>
#include <cstring>
#include <memory>
#include <mutex>
#include <thread>
#include <vector>

#include <pthread.h>
#include <sched.h>
#include <time.h>

#include "geometry_msgs/msg/twist_stamped.hpp"
#include "rcl_interfaces/msg/set_parameters_result.hpp"
#include "rclcpp/rclcpp.hpp"
#include "teleop_core/jitter_stats.hpp"
#include "teleop_core/spsc_ring_buffer.hpp"
#include "teleop_msgs/msg/loop_metrics.hpp"

namespace teleop_core
{
namespace
{

struct RtCommand
{
  double vx{0.0};
  double vy{0.0};
  double vz{0.0};
  uint64_t seq{0};
};

struct RtTelemetry
{
  double p50_us{0.0};
  double p95_us{0.0};
  double p99_us{0.0};
  uint32_t window_samples{0};
  uint64_t dropped_cmds{0};
};

int64_t to_ns(const struct timespec & ts) noexcept
{
  return static_cast<int64_t>(ts.tv_sec) * 1'000'000'000LL + static_cast<int64_t>(ts.tv_nsec);
}

void add_ns(struct timespec & ts, int64_t delta_ns) noexcept
{
  ts.tv_nsec += delta_ns;
  while (ts.tv_nsec >= 1'000'000'000L) {
    ts.tv_nsec -= 1'000'000'000L;
    ++ts.tv_sec;
  }
}

}  // namespace

/// Separates a deterministic 1 kHz RT control thread (zero heap allocations, optional SCHED_FIFO)
/// from ROS 2 DDS middleware via lock-free SPSC ring buffers.
class RtBridgeNode : public rclcpp::Node
{
public:
  RtBridgeNode()
  : Node("rt_bridge_node")
  {
    enable_rt_priority_ = this->declare_parameter<bool>("enable_rt_priority", true);
    rt_priority_ = this->declare_parameter<int>("rt_priority", 50);
    inject_rt_fault_.store(this->declare_parameter<bool>("inject_rt_fault", false));

    cmd_sub_ = this->create_subscription<geometry_msgs::msg::TwistStamped>(
      "/teleop/safe_cmd", rclcpp::QoS(10),
      [this](const geometry_msgs::msg::TwistStamped::SharedPtr msg) {
        RtCommand cmd;
        cmd.vx = msg->twist.linear.x;
        cmd.vy = msg->twist.linear.y;
        cmd.vz = msg->twist.linear.z;
        cmd.seq = ++cmd_seq_;
        if (!cmd_ring_.try_push(cmd)) {
          dropped_cmds_.fetch_add(1, std::memory_order_relaxed);
        }
      });

    metrics_pub_ = this->create_publisher<teleop_msgs::msg::LoopMetrics>(
      "/rt_bridge/loop_metrics", rclcpp::QoS(10));

    param_cb_handle_ = this->add_on_set_parameters_callback(
      [this](const std::vector<rclcpp::Parameter> & params) {
        rcl_interfaces::msg::SetParametersResult res;
        res.successful = true;
        for (const auto & p : params) {
          if (p.get_name() == "inject_rt_fault") {
            inject_rt_fault_.store(p.as_bool(), std::memory_order_relaxed);
            RCLCPP_WARN(
              this->get_logger(), "RT fault injection %s",
              p.as_bool() ? "ENABLED (expect p99 jitter spike)" : "DISABLED");
          }
        }
        return res;
      });

    metrics_timer_ = this->create_wall_timer(
      std::chrono::milliseconds(500),
      std::bind(&RtBridgeNode::on_metrics_timer, this));

    running_.store(true);
    rt_thread_ = std::thread(&RtBridgeNode::rt_loop, this);
  }

  ~RtBridgeNode() override
  {
    running_.store(false);
    if (rt_thread_.joinable()) {
      rt_thread_.join();
    }
  }

private:
  void rt_loop()
  {
    if (enable_rt_priority_) {
      struct sched_param sp{};
      sp.sched_priority = std::clamp(rt_priority_, 1, 90);
      const int rc = pthread_setschedparam(pthread_self(), SCHED_FIFO, &sp);
      if (rc != 0) {
        RCLCPP_INFO(
          this->get_logger(),
          "SCHED_FIFO unavailable (rc=%d: %s); running 1 kHz loop with SCHED_OTHER",
          rc, std::strerror(rc));
      } else {
        RCLCPP_INFO(this->get_logger(), "1 kHz RT thread running with SCHED_FIFO priority=%d",
          sp.sched_priority);
      }
    }

    constexpr int64_t kPeriodNs = 1'000'000LL;  // 1 kHz
    struct timespec next_wakeup{};
    clock_gettime(CLOCK_MONOTONIC, &next_wakeup);

    int64_t prev_tick_ns = to_ns(next_wakeup);
    uint64_t tick = 0;
    RtCommand latest_cmd{};

    while (running_.load(std::memory_order_relaxed)) {
      add_ns(next_wakeup, kPeriodNs);
      while (running_.load(std::memory_order_relaxed)) {
        const int sleep_rc = clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &next_wakeup, nullptr);
        if (sleep_rc == 0 || sleep_rc != EINTR) {
          break;
        }
      }

      struct timespec now_ts{};
      clock_gettime(CLOCK_MONOTONIC, &now_ts);
      const int64_t now_ns = to_ns(now_ts);

      const double period_us = static_cast<double>(now_ns - prev_tick_ns) * 1e-3;
      prev_tick_ns = now_ns;
      rt_jitter_.record(period_us - 1000.0);

      // If a fault/stall overran the next period, re-anchor to avoid catch-up burst ticks.
      if (now_ns > to_ns(next_wakeup) + kPeriodNs) {
        next_wakeup = now_ts;
      }

      // Drain SPSC command ring without blocking or allocating.
      while (cmd_ring_.try_pop(latest_cmd)) {
      }

      // Lab 5 "Break It & Fix It": simulate a blocking mutex + heap alloc inside the 1 kHz loop.
      if (inject_rt_fault_.load(std::memory_order_relaxed) && (tick % 20 == 0)) {
        std::lock_guard<std::mutex> lock(fault_mutex_);
        std::vector<double> bad_alloc(1024, latest_cmd.vx);
        (void)bad_alloc;
        struct timespec stall{0, 1'500'000L};  // 1.5 ms stall
        nanosleep(&stall, nullptr);
      }

      ++tick;
      if ((tick % 250) == 0) {
        const auto pct = rt_jitter_.compute();
        RtTelemetry telem;
        telem.p50_us = pct.p50_us;
        telem.p95_us = pct.p95_us;
        telem.p99_us = pct.p99_us;
        telem.window_samples = pct.count;
        telem.dropped_cmds = dropped_cmds_.load(std::memory_order_relaxed);
        (void)telem_ring_.try_push(telem);
      }
    }
  }

  void on_metrics_timer()
  {
    RtTelemetry latest{};
    bool got = false;
    while (telem_ring_.try_pop(latest)) {
      got = true;
    }
    if (!got) {
      return;
    }

    teleop_msgs::msg::LoopMetrics msg;
    msg.stamp = this->get_clock()->now();
    msg.jitter_p50_us = latest.p50_us;
    msg.jitter_p95_us = latest.p95_us;
    msg.jitter_p99_us = latest.p99_us;
    msg.dropped_packet_count = latest.dropped_cmds;
    msg.watchdog_state = teleop_msgs::msg::LoopMetrics::WATCHDOG_OK;
    msg.window_samples = latest.window_samples;
    metrics_pub_->publish(msg);
  }

  bool enable_rt_priority_{true};
  int rt_priority_{50};
  uint64_t cmd_seq_{0};
  std::atomic<bool> running_{false};
  std::atomic<bool> inject_rt_fault_{false};
  std::atomic<uint64_t> dropped_cmds_{0};

  SpscRingBuffer<RtCommand, 256> cmd_ring_{};
  SpscRingBuffer<RtTelemetry, 64> telem_ring_{};
  JitterStats<512> rt_jitter_{};
  std::mutex fault_mutex_{};
  std::thread rt_thread_{};

  rclcpp::Subscription<geometry_msgs::msg::TwistStamped>::SharedPtr cmd_sub_;
  rclcpp::Publisher<teleop_msgs::msg::LoopMetrics>::SharedPtr metrics_pub_;
  rclcpp::TimerBase::SharedPtr metrics_timer_;
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr param_cb_handle_;
};

}  // namespace teleop_core

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<teleop_core::RtBridgeNode>());
  rclcpp::shutdown();
  return 0;
}
