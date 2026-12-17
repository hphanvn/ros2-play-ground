#pragma once

#include <cstdint>
#include <memory>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/image.hpp"
#include "std_msgs/msg/string.hpp"

namespace teleop_core
{

/// Composable producer emitting synthetic wrist-camera frames via std::unique_ptr
/// so intra-process comms can transfer ownership with zero copies.
class SensorProducerComponent : public rclcpp::Node
{
public:
  explicit SensorProducerComponent(const rclcpp::NodeOptions & options);

private:
  void on_timer();

  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr tx_ptr_pub_;
  rclcpp::TimerBase::SharedPtr timer_;
  uint64_t frame_seq_{0};
};

/// Composable consumer receiving std::unique_ptr<Image> and publishing its pointer address
/// on /zero_copy/last_ptr so learners can verify intra-process zero-copy pointer equality.
class ZeroCopyConsumerComponent : public rclcpp::Node
{
public:
  explicit ZeroCopyConsumerComponent(const rclcpp::NodeOptions & options);

private:
  void on_image(std::unique_ptr<sensor_msgs::msg::Image> msg);

  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr sub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr ptr_pub_;
  uint64_t rx_count_{0};
};

}  // namespace teleop_core
