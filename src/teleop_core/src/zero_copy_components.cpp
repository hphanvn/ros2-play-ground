#include "teleop_core/zero_copy_components.hpp"

#include <chrono>
#include <cinttypes>
#include <cstdio>
#include <utility>

#include "rclcpp_components/register_node_macro.hpp"

namespace teleop_core
{

SensorProducerComponent::SensorProducerComponent(const rclcpp::NodeOptions & options)
: Node("sensor_producer", options)
{
  pub_ = this->create_publisher<sensor_msgs::msg::Image>("/wrist_cam/image_raw", rclcpp::QoS(10));
  tx_ptr_pub_ = this->create_publisher<std_msgs::msg::String>("/zero_copy/tx_ptr", rclcpp::QoS(10));
  timer_ = this->create_wall_timer(
    std::chrono::milliseconds(50),  // 20 Hz synthetic wrist camera
    std::bind(&SensorProducerComponent::on_timer, this));

  RCLCPP_INFO(
    this->get_logger(), "SensorProducerComponent started (intra_process=%s)",
    options.use_intra_process_comms() ? "true" : "false");
}

void SensorProducerComponent::on_timer()
{
  auto msg = std::make_unique<sensor_msgs::msg::Image>();
  msg->header.stamp = this->get_clock()->now();
  msg->header.frame_id = "wrist_cam_link";
  msg->height = 48;
  msg->width = 64;
  msg->encoding = "rgb8";
  msg->is_bigendian = 0;
  msg->step = msg->width * 3U;
  msg->data.assign(static_cast<std::size_t>(msg->step) * msg->height, static_cast<uint8_t>(frame_seq_ & 0xFFU));

  const auto addr = reinterpret_cast<std::uintptr_t>(msg.get());
  ++frame_seq_;

  char buf[64];
  std::snprintf(buf, sizeof(buf), "addr=0x%" PRIxPTR " seq=%llu",
    addr, static_cast<unsigned long long>(frame_seq_));
  std_msgs::msg::String ptr_msg;
  ptr_msg.data = buf;
  tx_ptr_pub_->publish(ptr_msg);

  RCLCPP_INFO_THROTTLE(
    this->get_logger(), *this->get_clock(), 2000,
    "TX frame=%llu ptr=0x%" PRIxPTR,
    static_cast<unsigned long long>(frame_seq_), addr);

  // Moving unique_ptr hands ownership to rclcpp intra-process manager without serializing/copying.
  pub_->publish(std::move(msg));
}

ZeroCopyConsumerComponent::ZeroCopyConsumerComponent(const rclcpp::NodeOptions & options)
: Node("zero_copy_consumer", options)
{
  ptr_pub_ = this->create_publisher<std_msgs::msg::String>("/zero_copy/last_ptr", rclcpp::QoS(10));
  sub_ = this->create_subscription<sensor_msgs::msg::Image>(
    "/wrist_cam/image_raw", rclcpp::QoS(10),
    std::bind(&ZeroCopyConsumerComponent::on_image, this, std::placeholders::_1));

  RCLCPP_INFO(
    this->get_logger(), "ZeroCopyConsumerComponent started (intra_process=%s)",
    options.use_intra_process_comms() ? "true" : "false");
}

void ZeroCopyConsumerComponent::on_image(std::unique_ptr<sensor_msgs::msg::Image> msg)
{
  const auto addr = reinterpret_cast<std::uintptr_t>(msg.get());
  ++rx_count_;

  RCLCPP_INFO_THROTTLE(
    this->get_logger(), *this->get_clock(), 2000,
    "RX count=%llu ptr=0x%" PRIxPTR " (%ux%u)",
    static_cast<unsigned long long>(rx_count_), addr, msg->width, msg->height);

  char buf[64];
  std::snprintf(buf, sizeof(buf), "addr=0x%" PRIxPTR " seq=%llu",
    addr, static_cast<unsigned long long>(rx_count_));
  std_msgs::msg::String out;
  out.data = buf;
  ptr_pub_->publish(out);
}

}  // namespace teleop_core

RCLCPP_COMPONENTS_REGISTER_NODE(teleop_core::SensorProducerComponent)
RCLCPP_COMPONENTS_REGISTER_NODE(teleop_core::ZeroCopyConsumerComponent)
