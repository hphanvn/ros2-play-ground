#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <iomanip>
#include <memory>
#include <sstream>
#include <string>

#include <Eigen/Dense>
#include <Eigen/Geometry>

#include "geometry_msgs/msg/wrench_stamped.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "std_msgs/msg/float64_multi_array.hpp"
#include "visualization_msgs/msg/marker.hpp"
#include "visualization_msgs/msg/marker_array.hpp"

#include "teleop_core/arm_kinematics.hpp"
#include "teleop_core/contact_model.hpp"

namespace teleop_core
{

namespace
{

struct Rgba
{
  float r;
  float g;
  float b;
  float a;
};

Rgba force_to_color(double force_n, float alpha = 0.95f) noexcept
{
  if (force_n < 5.0) {
    return {0.15f, 0.90f, 0.55f, alpha};  // Emerald: light/free
  }
  if (force_n < 18.0) {
    return {0.98f, 0.65f, 0.12f, alpha};  // Amber: moderate contact
  }
  return {0.96f, 0.22f, 0.22f, alpha};    // Crimson: high force
}

geometry_msgs::msg::Quaternion quat_from_z_axis(const Eigen::Vector3d & axis_world)
{
  Eigen::Vector3d n = Eigen::Vector3d::UnitZ();
  if (axis_world.norm() > 1e-6) {
    n = axis_world.normalized();
  }
  const Eigen::Quaterniond q = Eigen::Quaterniond::FromTwoVectors(Eigen::Vector3d::UnitZ(), n);
  geometry_msgs::msg::Quaternion out;
  out.w = q.w();
  out.x = q.x();
  out.y = q.y();
  out.z = q.z();
  return out;
}

}  // namespace

/// Publishes simulated or Gazebo-bridged contact wrenches (/ee_wrench), joint torques
/// (/ee_contact/tau), and RViz2 visual force indicators (/ee_contact/markers).
class ForceFeedbackNode : public rclcpp::Node
{
public:
  ForceFeedbackNode()
  : Node("force_feedback_node"),
    q_(ArmKinematics::ready_pose()),
    dq_(JointVec::Zero())
  {
    source_mode_ = this->declare_parameter<std::string>("source_mode", "simulated");
    const auto joint_states_topic =
      this->declare_parameter<std::string>("joint_states_topic", "/joint_states");
    const auto wrench_topic =
      this->declare_parameter<std::string>("wrench_topic", "/ee_wrench");
    const auto markers_topic =
      this->declare_parameter<std::string>("markers_topic", "/ee_contact/markers");
    const auto tau_topic =
      this->declare_parameter<std::string>("tau_topic", "/ee_contact/tau");
    const double rate_hz = std::clamp(this->declare_parameter<double>("rate_hz", 50.0), 5.0, 200.0);

    joint_sub_ = this->create_subscription<sensor_msgs::msg::JointState>(
      joint_states_topic, rclcpp::QoS(10),
      std::bind(&ForceFeedbackNode::on_joint_state, this, std::placeholders::_1));

    markers_pub_ = this->create_publisher<visualization_msgs::msg::MarkerArray>(
      markers_topic, rclcpp::QoS(10));
    tau_pub_ = this->create_publisher<std_msgs::msg::Float64MultiArray>(
      tau_topic, rclcpp::QoS(10));

    if (source_mode_ == "gazebo") {
      wrench_sub_ = this->create_subscription<geometry_msgs::msg::WrenchStamped>(
        wrench_topic, rclcpp::QoS(10),
        std::bind(&ForceFeedbackNode::on_gazebo_wrench, this, std::placeholders::_1));
    } else {
      wrench_pub_ = this->create_publisher<geometry_msgs::msg::WrenchStamped>(
        wrench_topic, rclcpp::QoS(10));
    }

    const auto period_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
      std::chrono::duration<double>(1.0 / rate_hz));
    timer_ = this->create_wall_timer(
      period_ns, std::bind(&ForceFeedbackNode::on_timer, this));

    RCLCPP_INFO(
      this->get_logger(),
      "Force feedback node started (source_mode=%s, wrench=%s, markers=%s)",
      source_mode_.c_str(), wrench_topic.c_str(), markers_topic.c_str());
  }

private:
  void on_joint_state(const sensor_msgs::msg::JointState::SharedPtr msg)
  {
    JointVec q_next = q_;
    JointVec dq_next = dq_;
    std::array<bool, 6> seen{};
    for (std::size_t i = 0; i < msg->name.size(); ++i) {
      for (std::size_t j = 0; j < 6; ++j) {
        if (msg->name[i] == ("joint" + std::to_string(j + 1))) {
          if (i < msg->position.size() && std::isfinite(msg->position[i])) {
            q_next(static_cast<Eigen::Index>(j)) = msg->position[i];
          }
          if (i < msg->velocity.size() && std::isfinite(msg->velocity[i])) {
            dq_next(static_cast<Eigen::Index>(j)) = msg->velocity[i];
          }
          seen[j] = true;
          break;
        }
      }
    }
    if (std::all_of(seen.begin(), seen.end(), [](bool v) { return v; })) {
      q_ = q_next;
      dq_ = dq_next;
      has_joint_state_ = true;
    }
  }

  void on_gazebo_wrench(const geometry_msgs::msg::WrenchStamped::SharedPtr msg)
  {
    const Eigen::Vector3d raw_f(
      msg->wrench.force.x, msg->wrench.force.y, msg->wrench.force.z);
    if (!raw_f.allFinite() || !has_joint_state_) {
      return;
    }
    const Eigen::Isometry3d t_ee = kin_.forward_kinematics(q_);
    const Eigen::Vector3d raw_f_world = t_ee.linear() * raw_f;

    // Auto-tare static gripper gravity bias in base_link world frame over the first 15 samples
    // so pitching the wrist in free space does not drift the baseline.
    if (tare_count_ < 15) {
      tare_world_accum_ += raw_f_world;
      ++tare_count_;
      tare_force_world_ = tare_world_accum_ / static_cast<double>(tare_count_);
      gz_force_world_ = Eigen::Vector3d::Zero();
      return;
    }
    gz_force_world_ = raw_f_world - tare_force_world_;
    has_gz_wrench_ = true;
  }

  void on_timer()
  {
    if (!has_joint_state_) {
      return;
    }

    const rclcpp::Time stamp = this->get_clock()->now();
    const Eigen::Isometry3d t_ee = kin_.forward_kinematics(q_);
    const JacobianMat J = kin_.geometric_jacobian(q_);

    ContactResult contact;
    if (source_mode_ == "gazebo") {
      const Eigen::Vector3d f_world = has_gz_wrench_ ? gz_force_world_ : Eigen::Vector3d::Zero();
      const Eigen::Vector3d f_ee = t_ee.linear().transpose() * f_world;
      const double f_norm = f_world.norm();
      contact.in_contact = (f_norm >= 0.35);
      contact.object_name = contact.in_contact ? "PHYSICS CONTACT" : "FREE";
      contact.contact_point_world = t_ee * Eigen::Vector3d(WorkcellContactModel::kProbeOffsetX, 0.0, 0.0);
      contact.normal_world = Eigen::Vector3d::UnitZ();
      if (contact.in_contact) {
        contact.normal_world = f_world / f_norm;
      }
      contact.force_world = f_world;
      contact.force_ee = f_ee;
      contact.force_norm = f_norm;
    } else {
      const Eigen::Vector3d v_tip = J.topRows<3>() * dq_;
      contact = contact_model_.evaluate(t_ee, v_tip);

      geometry_msgs::msg::WrenchStamped wrench_msg;
      wrench_msg.header.stamp = stamp;
      wrench_msg.header.frame_id = "ee_link";
      wrench_msg.wrench.force.x = contact.force_ee.x();
      wrench_msg.wrench.force.y = contact.force_ee.y();
      wrench_msg.wrench.force.z = contact.force_ee.z();
      const Eigen::Vector3d r_tip(WorkcellContactModel::kProbeOffsetX, 0.0, 0.0);
      const Eigen::Vector3d torque_ee = r_tip.cross(contact.force_ee);
      wrench_msg.wrench.torque.x = torque_ee.x();
      wrench_msg.wrench.torque.y = torque_ee.y();
      wrench_msg.wrench.torque.z = torque_ee.z();
      wrench_pub_->publish(wrench_msg);
    }

    // Joint torques: tau = J^T * [F_world; 0]
    TwistVec wrench_world = TwistVec::Zero();
    wrench_world.head<3>() = contact.force_world;
    const JointVec tau = J.transpose() * wrench_world;
    std_msgs::msg::Float64MultiArray tau_msg;
    tau_msg.data.resize(6);
    for (int i = 0; i < 6; ++i) {
      tau_msg.data[static_cast<std::size_t>(i)] = tau(i);
    }
    tau_pub_->publish(tau_msg);

    publish_markers(stamp, t_ee, contact);
  }

  void publish_markers(
    const rclcpp::Time & stamp,
    const Eigen::Isometry3d & t_ee,
    const ContactResult & contact)
  {
    visualization_msgs::msg::MarkerArray arr;
    const bool show_contact = contact.in_contact && contact.force_norm >= 0.25;
    const Rgba col = force_to_color(contact.force_norm);

    // 1. 3D Force Vector Arrow
    visualization_msgs::msg::Marker arrow;
    arrow.header.stamp = stamp;
    arrow.header.frame_id = "base_link";
    arrow.ns = "ee_force";
    arrow.id = 0;
    arrow.type = visualization_msgs::msg::Marker::ARROW;
    if (show_contact) {
      arrow.action = visualization_msgs::msg::Marker::ADD;
      const double len = std::clamp(0.06 + 0.010 * contact.force_norm, 0.06, 0.32);
      const Eigen::Vector3d dir = contact.force_world.normalized();
      geometry_msgs::msg::Point p0;
      p0.x = contact.contact_point_world.x();
      p0.y = contact.contact_point_world.y();
      p0.z = contact.contact_point_world.z();
      geometry_msgs::msg::Point p1;
      p1.x = p0.x + dir.x() * len;
      p1.y = p0.y + dir.y() * len;
      p1.z = p0.z + dir.z() * len;
      arrow.points = {p0, p1};
      arrow.scale.x = 0.016;  // shaft diameter
      arrow.scale.y = 0.036;  // head diameter
      arrow.scale.z = 0.045;  // head length
      arrow.color.r = col.r;
      arrow.color.g = col.g;
      arrow.color.b = col.b;
      arrow.color.a = 0.96f;
    } else {
      arrow.action = visualization_msgs::msg::Marker::DELETE;
    }
    arr.markers.push_back(arrow);

    // 2. Contact Halo Ring on touched surface
    visualization_msgs::msg::Marker halo;
    halo.header.stamp = stamp;
    halo.header.frame_id = "base_link";
    halo.ns = "ee_force";
    halo.id = 1;
    halo.type = visualization_msgs::msg::Marker::CYLINDER;
    if (show_contact) {
      halo.action = visualization_msgs::msg::Marker::ADD;
      halo.pose.position.x = contact.contact_point_world.x() + contact.normal_world.x() * 0.003;
      halo.pose.position.y = contact.contact_point_world.y() + contact.normal_world.y() * 0.003;
      halo.pose.position.z = contact.contact_point_world.z() + contact.normal_world.z() * 0.003;
      halo.pose.orientation = quat_from_z_axis(contact.normal_world);
      halo.scale.x = 0.075;
      halo.scale.y = 0.075;
      halo.scale.z = 0.006;
      halo.color.r = col.r;
      halo.color.g = col.g;
      halo.color.b = col.b;
      halo.color.a = 0.72f;
    } else {
      halo.action = visualization_msgs::msg::Marker::DELETE;
    }
    arr.markers.push_back(halo);

    // 3. Floating Newtons + Object Readout above ee_link
    visualization_msgs::msg::Marker text;
    text.header.stamp = stamp;
    text.header.frame_id = "base_link";
    text.ns = "ee_force";
    text.id = 2;
    text.type = visualization_msgs::msg::Marker::TEXT_VIEW_FACING;
    text.action = visualization_msgs::msg::Marker::ADD;
    text.pose.position.x = t_ee.translation().x();
    text.pose.position.y = t_ee.translation().y();
    text.pose.position.z = t_ee.translation().z() + 0.15;
    text.pose.orientation.w = 1.0;
    text.scale.z = show_contact ? 0.045 : 0.032;

    std::ostringstream oss;
    oss << std::fixed << std::setprecision(1) << (show_contact ? contact.force_norm : 0.0)
        << " N | " << (show_contact ? contact.object_name : "FREE");
    text.text = oss.str();
    text.color.r = col.r;
    text.color.g = col.g;
    text.color.b = col.b;
    text.color.a = show_contact ? 1.0f : 0.55f;
    arr.markers.push_back(text);

    markers_pub_->publish(arr);
  }

  std::string source_mode_{"simulated"};
  ArmKinematics kin_;
  WorkcellContactModel contact_model_;

  JointVec q_;
  JointVec dq_;
  bool has_joint_state_{false};

  Eigen::Vector3d tare_world_accum_{Eigen::Vector3d::Zero()};
  Eigen::Vector3d tare_force_world_{Eigen::Vector3d::Zero()};
  Eigen::Vector3d gz_force_world_{Eigen::Vector3d::Zero()};
  int tare_count_{0};
  bool has_gz_wrench_{false};

  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_sub_;
  rclcpp::Subscription<geometry_msgs::msg::WrenchStamped>::SharedPtr wrench_sub_;
  rclcpp::Publisher<geometry_msgs::msg::WrenchStamped>::SharedPtr wrench_pub_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr markers_pub_;
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr tau_pub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace teleop_core

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<teleop_core::ForceFeedbackNode>());
  rclcpp::shutdown();
  return 0;
}
