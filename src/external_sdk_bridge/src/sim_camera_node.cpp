#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <memory>
#include <string>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/camera_info.hpp"
#include "sensor_msgs/msg/image.hpp"

namespace external_sdk_bridge
{

/// Lightweight 30 Hz synthetic wrist camera publisher for non-Gazebo external SDK mode.
class SimCameraNode : public rclcpp::Node
{
public:
  SimCameraNode()
  : Node("sim_camera_node")
  {
    const double rate_hz = std::clamp(this->declare_parameter<double>("rate_hz", 30.0), 1.0, 120.0);
    width_ = static_cast<uint32_t>(std::max<int64_t>(16, this->declare_parameter<int64_t>("width", 640)));
    height_ = static_cast<uint32_t>(std::max<int64_t>(16, this->declare_parameter<int64_t>("height", 480)));
    frame_id_ = this->declare_parameter<std::string>("frame_id", "wrist_cam_link");
    const auto image_topic = this->declare_parameter<std::string>("image_topic", "/wrist_cam/image_raw");
    const auto info_topic = this->declare_parameter<std::string>("camera_info_topic", "/wrist_cam/camera_info");

    image_pub_ = this->create_publisher<sensor_msgs::msg::Image>(image_topic, rclcpp::QoS(10));
    info_pub_ = this->create_publisher<sensor_msgs::msg::CameraInfo>(info_topic, rclcpp::QoS(10));

    // Precompute a static RGB background row so per-frame generation is a fast memcpy.
    row_template_.resize(static_cast<std::size_t>(width_) * 3U);
    for (uint32_t x = 0; x < width_; ++x) {
      row_template_[x * 3U + 0U] = static_cast<uint8_t>((x * 255U) / width_);
      row_template_[x * 3U + 1U] = 64U;
      row_template_[x * 3U + 2U] = static_cast<uint8_t>(255U - (x * 255U) / width_);
    }

    const double fx = static_cast<double>(width_) / (2.0 * std::tan(1.047 * 0.5));
    const double cx = static_cast<double>(width_) * 0.5;
    const double cy = static_cast<double>(height_) * 0.5;
    camera_info_template_.width = width_;
    camera_info_template_.height = height_;
    camera_info_template_.distortion_model = "plumb_bob";
    camera_info_template_.d = {0.0, 0.0, 0.0, 0.0, 0.0};
    camera_info_template_.k = {fx, 0.0, cx, 0.0, fx, cy, 0.0, 0.0, 1.0};
    camera_info_template_.r = {1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0};
    camera_info_template_.p = {fx, 0.0, cx, 0.0, 0.0, fx, cy, 0.0, 0.0, 0.0, 1.0, 0.0};

    const auto period_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
      std::chrono::duration<double>(1.0 / rate_hz));
    timer_ = this->create_wall_timer(period_ns, std::bind(&SimCameraNode::on_timer, this));

    RCLCPP_INFO(
      this->get_logger(), "Simulated camera started (%ux%u @ %.1f Hz on %s)",
      width_, height_, rate_hz, image_topic.c_str());
  }

private:
  void on_timer()
  {
    const auto stamp = this->get_clock()->now();

    auto img = std::make_unique<sensor_msgs::msg::Image>();
    img->header.stamp = stamp;
    img->header.frame_id = frame_id_;
    img->height = height_;
    img->width = width_;
    img->encoding = "rgb8";
    img->is_bigendian = 0U;
    img->step = width_ * 3U;
    img->data.resize(static_cast<std::size_t>(img->step) * height_);

    const uint32_t bar_x = (frame_seq_ * 8U) % width_;
    for (uint32_t y = 0; y < height_; ++y) {
      uint8_t * dst = img->data.data() + static_cast<std::size_t>(y) * img->step;
      std::memcpy(dst, row_template_.data(), img->step);
      // Draw a moving bright vertical scanline so frame progression is visible in RViz/MCAP.
      for (uint32_t dx = 0; dx < 4U && (bar_x + dx) < width_; ++dx) {
        const std::size_t idx = static_cast<std::size_t>(bar_x + dx) * 3U;
        dst[idx + 0U] = 240U;
        dst[idx + 1U] = 240U;
        dst[idx + 2U] = 240U;
      }
    }

    auto info = std::make_unique<sensor_msgs::msg::CameraInfo>(camera_info_template_);
    info->header = img->header;

    ++frame_seq_;
    image_pub_->publish(std::move(img));
    info_pub_->publish(std::move(info));
  }

  uint32_t width_{640U};
  uint32_t height_{480U};
  uint32_t frame_seq_{0U};
  std::string frame_id_{"wrist_cam_link"};
  std::vector<uint8_t> row_template_;
  sensor_msgs::msg::CameraInfo camera_info_template_;

  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr image_pub_;
  rclcpp::Publisher<sensor_msgs::msg::CameraInfo>::SharedPtr info_pub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace external_sdk_bridge

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<external_sdk_bridge::SimCameraNode>());
  rclcpp::shutdown();
  return 0;
}
