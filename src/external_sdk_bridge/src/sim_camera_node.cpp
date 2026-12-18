#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include "external_sdk_bridge/sim_camera_renderer.hpp"
#include "geometry_msgs/msg/wrench_stamped.hpp"
#include "playground_sdk_protocol.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/camera_info.hpp"
#include "sensor_msgs/msg/image.hpp"
#include "sensor_msgs/msg/joint_state.hpp"

namespace external_sdk_bridge
{

/// Lightweight 30 Hz 3D perspective wrist camera publisher for non-Gazebo external SDK mode.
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
    const auto joint_states_topic = this->declare_parameter<std::string>("joint_states_topic", "/joint_states");
    const auto wrench_topic = this->declare_parameter<std::string>("wrench_topic", "/ee_wrench");

    q_ = playground_sdk::kInitialJointPositions;
    renderer_ = std::make_unique<SimCameraRenderer>(width_, height_);

    image_pub_ = this->create_publisher<sensor_msgs::msg::Image>(image_topic, rclcpp::QoS(10));
    info_pub_ = this->create_publisher<sensor_msgs::msg::CameraInfo>(info_topic, rclcpp::QoS(10));
    joint_sub_ = this->create_subscription<sensor_msgs::msg::JointState>(
      joint_states_topic, rclcpp::QoS(10),
      std::bind(&SimCameraNode::on_joint_state, this, std::placeholders::_1));
    wrench_sub_ = this->create_subscription<geometry_msgs::msg::WrenchStamped>(
      wrench_topic, rclcpp::QoS(10),
      std::bind(&SimCameraNode::on_wrench, this, std::placeholders::_1));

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
      this->get_logger(), "Simulated 3D wrist camera started (%ux%u @ %.1f Hz on %s)",
      width_, height_, rate_hz, image_topic.c_str());
  }

private:
  void on_joint_state(const sensor_msgs::msg::JointState::SharedPtr msg)
  {
    for (std::size_t i = 0; i < msg->name.size(); ++i) {
      for (std::size_t j = 0; j < playground_sdk::kNumJoints; ++j) {
        if (msg->name[i] == ("joint" + std::to_string(j + 1))) {
          if (i < msg->position.size() && std::isfinite(msg->position[i])) {
            q_[j] = msg->position[i];
          }
          break;
        }
      }
    }
  }

  void on_wrench(const geometry_msgs::msg::WrenchStamped::SharedPtr msg)
  {
    const double fx = msg->wrench.force.x;
    const double fy = msg->wrench.force.y;
    const double fz = msg->wrench.force.z;
    if (std::isfinite(fx) && std::isfinite(fy) && std::isfinite(fz)) {
      force_n_ = std::sqrt(fx * fx + fy * fy + fz * fz);
    }
  }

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

    renderer_->render(q_, frame_seq_, img->data, force_n_);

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
  std::array<double, playground_sdk::kNumJoints> q_{};
  double force_n_{0.0};
  std::unique_ptr<SimCameraRenderer> renderer_;
  sensor_msgs::msg::CameraInfo camera_info_template_;

  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_sub_;
  rclcpp::Subscription<geometry_msgs::msg::WrenchStamped>::SharedPtr wrench_sub_;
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
