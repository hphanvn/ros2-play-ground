#include <chrono>
#include <cstdint>
#include <memory>
#include <string>

#include "rclcpp/rclcpp.hpp"
#include "teleop_core/jitter_stats.hpp"
#include "teleop_msgs/msg/loop_metrics.hpp"
#include "teleop_msgs/msg/teleop_command.hpp"

namespace teleop_core
{

/// Lab 1 receiver node demonstrating DDS QoS compatibility, inter-arrival jitter,
/// and monotonic sequence drop detection on /teleop/cmd.
class QosReceiverNode : public rclcpp::Node
{
public:
  QosReceiverNode()
  : Node("qos_receiver")
  {
    const auto reliability = this->declare_parameter<std::string>("qos_reliability", "best_effort");
    const auto durability = this->declare_parameter<std::string>("qos_durability", "volatile");
    const int depth = this->declare_parameter<int>("qos_depth", 1);

    rclcpp::QoS qos(rclcpp::KeepLast(static_cast<size_t>(std::max(1, depth))));
    if (reliability == "reliable") {
      qos.reliable();
    } else {
      qos.best_effort();
    }
    if (durability == "transient_local") {
      qos.transient_local();
    } else {
      qos.durability_volatile();
    }

    rclcpp::SubscriptionOptions sub_opts;
    // Surface DDS RxO mismatches explicitly instead of silently failing to receive data.
    sub_opts.event_callbacks.incompatible_qos_callback =
      [this](rclcpp::QOSRequestedIncompatibleQoSInfo & info) {
        RCLCPP_WARN_THROTTLE(
          this->get_logger(), *this->get_clock(), 2000,
          "Incompatible QoS on /teleop/cmd (total_count=%d, last_policy_kind=%u). "
          "Hint: A Reliable subscriber cannot match a BestEffort publisher.",
          info.total_count, static_cast<unsigned>(info.last_policy_kind));
      };

    sub_ = this->create_subscription<teleop_msgs::msg::TeleopCommand>(
      "/teleop/cmd", qos,
      std::bind(&QosReceiverNode::on_command, this, std::placeholders::_1),
      sub_opts);

    metrics_pub_ = this->create_publisher<teleop_msgs::msg::LoopMetrics>(
      "/teleop/loop_metrics", rclcpp::QoS(10));

    metrics_timer_ = this->create_wall_timer(
      std::chrono::milliseconds(500),
      std::bind(&QosReceiverNode::on_metrics_timer, this));

    RCLCPP_INFO(
      this->get_logger(),
      "QoS Receiver listening on /teleop/cmd (reliability=%s, durability=%s, depth=%d)",
      reliability.c_str(), durability.c_str(), depth);
  }

private:
  void on_command(const teleop_msgs::msg::TeleopCommand::SharedPtr msg)
  {
    const int64_t now_ns = this->get_clock()->now().nanoseconds();
    const int64_t stamp_ns =
      static_cast<int64_t>(msg->stamp.sec) * 1'000'000'000LL +
      static_cast<int64_t>(msg->stamp.nanosec);
    const double latency_ms = static_cast<double>(now_ns - stamp_ns) * 1e-6;

    if (has_last_rx_) {
      const double interval_us = static_cast<double>(now_ns - last_rx_ns_) * 1e-3;
      // Measure deviation around nominal 50 Hz (20,000 us) arrival period.
      jitter_stats_.record(interval_us - 20'000.0);
    }
    has_last_rx_ = true;
    last_rx_ns_ = now_ns;

    if (has_seq_) {
      if (msg->seq <= last_seq_) {
        ++dropped_or_reordered_;
      } else if (msg->seq > last_seq_ + 1) {
        dropped_or_reordered_ += (msg->seq - last_seq_ - 1);
      }
    }
    if (!has_seq_ || msg->seq > last_seq_) {
      last_seq_ = msg->seq;
      has_seq_ = true;
    }

    ++rx_count_;
    RCLCPP_INFO_THROTTLE(
      this->get_logger(), *this->get_clock(), 2000,
      "Rx seq=%llu latency=%.2f ms rx=%llu dropped/reordered=%llu",
      static_cast<unsigned long long>(msg->seq), latency_ms,
      static_cast<unsigned long long>(rx_count_),
      static_cast<unsigned long long>(dropped_or_reordered_));
  }

  void on_metrics_timer()
  {
    const auto pct = jitter_stats_.compute();
    teleop_msgs::msg::LoopMetrics m;
    m.stamp = this->get_clock()->now();
    m.jitter_p50_us = pct.p50_us;
    m.jitter_p95_us = pct.p95_us;
    m.jitter_p99_us = pct.p99_us;
    m.dropped_packet_count = dropped_or_reordered_;
    m.watchdog_state = teleop_msgs::msg::LoopMetrics::WATCHDOG_OK;
    m.window_samples = pct.count;
    metrics_pub_->publish(m);
  }

  rclcpp::Subscription<teleop_msgs::msg::TeleopCommand>::SharedPtr sub_;
  rclcpp::Publisher<teleop_msgs::msg::LoopMetrics>::SharedPtr metrics_pub_;
  rclcpp::TimerBase::SharedPtr metrics_timer_;

  JitterStats<2048> jitter_stats_{};
  bool has_last_rx_{false};
  int64_t last_rx_ns_{0};
  bool has_seq_{false};
  uint64_t last_seq_{0};
  uint64_t rx_count_{0};
  uint64_t dropped_or_reordered_{0};
};

}  // namespace teleop_core

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<teleop_core::QosReceiverNode>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
