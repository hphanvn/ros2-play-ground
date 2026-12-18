#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <functional>
#include <memory>
#include <string>

#include <Eigen/Geometry>

#include "geometry_msgs/msg/pose.hpp"
#include "interactive_markers/interactive_marker_server.hpp"
#include "interactive_markers/menu_handler.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "std_msgs/msg/float64_multi_array.hpp"
#include "std_msgs/msg/u_int8.hpp"
#include "teleop_core/contact_model.hpp"
#include "teleop_core/pose_tracking_ik.hpp"
#include "visualization_msgs/msg/interactive_marker.hpp"
#include "visualization_msgs/msg/interactive_marker_control.hpp"
#include "visualization_msgs/msg/interactive_marker_feedback.hpp"
#include "visualization_msgs/msg/marker.hpp"

namespace teleop_core
{

namespace
{

constexpr char kMarkerName[] = "ee_target";

geometry_msgs::msg::Pose isometry_to_pose(const Eigen::Isometry3d & tf)
{
  geometry_msgs::msg::Pose pose;
  const Eigen::Vector3d p = tf.translation();
  const Eigen::Quaterniond q(tf.linear());
  pose.position.x = p.x();
  pose.position.y = p.y();
  pose.position.z = p.z();
  pose.orientation.w = q.w();
  pose.orientation.x = q.x();
  pose.orientation.y = q.y();
  pose.orientation.z = q.z();
  return pose;
}

Eigen::Isometry3d pose_to_isometry(const geometry_msgs::msg::Pose & pose)
{
  Eigen::Quaterniond q(pose.orientation.w, pose.orientation.x, pose.orientation.y, pose.orientation.z);
  if (q.norm() < 1e-9) {
    q = Eigen::Quaterniond::Identity();
  } else {
    q.normalize();
  }
  Eigen::Isometry3d tf = Eigen::Isometry3d::Identity();
  tf.translation() = Eigen::Vector3d(pose.position.x, pose.position.y, pose.position.z);
  tf.linear() = q.toRotationMatrix();
  return tf;
}

void add_axis_controls(
  visualization_msgs::msg::InteractiveMarker & int_marker,
  const std::string & name_prefix,
  double qw, double qx, double qy, double qz)
{
  const double norm = std::sqrt(qw * qw + qx * qx + qy * qy + qz * qz);

  visualization_msgs::msg::InteractiveMarkerControl rot_ctrl;
  rot_ctrl.orientation.w = qw / norm;
  rot_ctrl.orientation.x = qx / norm;
  rot_ctrl.orientation.y = qy / norm;
  rot_ctrl.orientation.z = qz / norm;
  rot_ctrl.name = "rotate_" + name_prefix;
  rot_ctrl.interaction_mode = visualization_msgs::msg::InteractiveMarkerControl::ROTATE_AXIS;
  int_marker.controls.push_back(rot_ctrl);

  visualization_msgs::msg::InteractiveMarkerControl move_ctrl;
  move_ctrl.orientation = rot_ctrl.orientation;
  move_ctrl.name = "move_" + name_prefix;
  move_ctrl.interaction_mode = visualization_msgs::msg::InteractiveMarkerControl::MOVE_AXIS;
  int_marker.controls.push_back(move_ctrl);
}

}  // namespace

/// Exposes an RViz2 6-DoF Interactive Marker gizmo on `ee_link` so users can drag
/// the robot arm with the mouse while cleanly yielding to external UDP SDK control.
class InteractiveEeMarkerNode : public rclcpp::Node
{
public:
  InteractiveEeMarkerNode()
  : Node("interactive_ee_marker_node"),
    q_measured_(PoseTrackingIk::ready_pose()),
    q_cmd_(PoseTrackingIk::ready_pose()),
    preset_target_(PoseTrackingIk::ready_pose()),
    target_pose_(tracker_.kinematics().forward_kinematics(q_measured_))
  {
    const auto joint_states_topic =
      this->declare_parameter<std::string>("joint_states_topic", "/joint_states");
    const auto command_topic =
      this->declare_parameter<std::string>("command_topic", "/forward_position_controller/commands");
    const auto external_mode_topic =
      this->declare_parameter<std::string>("external_mode_topic", "/external_sdk/mode");
    const auto marker_ns =
      this->declare_parameter<std::string>("marker_namespace", "/ee_interactive_marker");
    enable_soft_stop_ = this->declare_parameter<bool>("enable_soft_stop", true);

    cmd_pub_ = this->create_publisher<std_msgs::msg::Float64MultiArray>(
      command_topic, rclcpp::QoS(10));

    joint_sub_ = this->create_subscription<sensor_msgs::msg::JointState>(
      joint_states_topic, rclcpp::QoS(10),
      std::bind(&InteractiveEeMarkerNode::on_joint_state, this, std::placeholders::_1));

    mode_sub_ = this->create_subscription<std_msgs::msg::UInt8>(
      external_mode_topic, rclcpp::QoS(1).transient_local(),
      std::bind(&InteractiveEeMarkerNode::on_external_mode, this, std::placeholders::_1));

    server_ = std::make_unique<interactive_markers::InteractiveMarkerServer>(marker_ns, this);
    setup_marker_and_menu();

    timer_ = this->create_wall_timer(
      std::chrono::milliseconds(20),
      std::bind(&InteractiveEeMarkerNode::on_timer, this));

    RCLCPP_INFO(
      this->get_logger(),
      "RViz2 6-DoF interactive marker ready on %s (publishing to %s)",
      marker_ns.c_str(), command_topic.c_str());
  }

private:
  void setup_marker_and_menu()
  {
    visualization_msgs::msg::InteractiveMarker int_marker;
    int_marker.header.frame_id = "base_link";
    int_marker.name = kMarkerName;
    int_marker.description = "Drag EE (Mouse)";
    int_marker.scale = 0.22f;
    int_marker.pose = isometry_to_pose(target_pose_);

    // Translucent cyan handle sphere on the gripper for direct 3D screen-plane dragging
    visualization_msgs::msg::Marker sphere;
    sphere.type = visualization_msgs::msg::Marker::SPHERE;
    sphere.scale.x = 0.09;
    sphere.scale.y = 0.09;
    sphere.scale.z = 0.09;
    sphere.color.r = 0.10f;
    sphere.color.g = 0.85f;
    sphere.color.b = 0.95f;
    sphere.color.a = 0.42f;

    visualization_msgs::msg::InteractiveMarkerControl drag_ctrl;
    drag_ctrl.always_visible = true;
    drag_ctrl.name = "move_3d";
    drag_ctrl.interaction_mode = visualization_msgs::msg::InteractiveMarkerControl::MOVE_3D;
    drag_ctrl.markers.push_back(sphere);
    int_marker.controls.push_back(drag_ctrl);

    // 3 translation arrows + 3 rotation rings with normalized unit quaternions
    add_axis_controls(int_marker, "x", 1.0, 1.0, 0.0, 0.0);
    add_axis_controls(int_marker, "y", 1.0, 0.0, 0.0, 1.0);
    add_axis_controls(int_marker, "z", 1.0, 0.0, 1.0, 0.0);

    server_->insert(
      int_marker,
      std::bind(&InteractiveEeMarkerNode::on_feedback, this, std::placeholders::_1));

    menu_handler_.insert(
      "Reset to Ready Pose",
      std::bind(&InteractiveEeMarkerNode::on_menu_ready_pose, this, std::placeholders::_1));
    menu_handler_.insert(
      "Look Down at Workbench",
      std::bind(&InteractiveEeMarkerNode::on_menu_workbench_pose, this, std::placeholders::_1));
    menu_handler_.insert(
      "Snap Gizmo to Gripper",
      std::bind(&InteractiveEeMarkerNode::on_menu_snap_to_ee, this, std::placeholders::_1));
    menu_handler_.insert(
      "Touch Red Cube (Force Test)",
      std::bind(&InteractiveEeMarkerNode::on_menu_touch_red_cube, this, std::placeholders::_1));
    menu_handler_.apply(*server_, kMarkerName);
    server_->applyChanges();
  }

  void on_joint_state(const sensor_msgs::msg::JointState::SharedPtr msg)
  {
    JointVec q = q_measured_;
    std::array<bool, 6> seen{};
    for (std::size_t i = 0; i < msg->name.size(); ++i) {
      for (std::size_t j = 0; j < 6; ++j) {
        if (msg->name[i] == ("joint" + std::to_string(j + 1))) {
          if (i < msg->position.size() && std::isfinite(msg->position[i])) {
            q(static_cast<Eigen::Index>(j)) = msg->position[i];
          }
          seen[j] = true;
          break;
        }
      }
    }
    if (std::all_of(seen.begin(), seen.end(), [](bool v) { return v; })) {
      q_measured_ = q;
      if (!has_joint_state_) {
        q_cmd_ = q_measured_;
        has_joint_state_ = true;
        if (!tracking_active_ && !preset_active_) {
          sync_marker_to_measured(true);
        }
      }
    }
  }

  void on_external_mode(const std_msgs::msg::UInt8::SharedPtr msg)
  {
    external_sdk_mode_ = msg->data;
    if (external_sdk_mode_ != 0U) {
      tracking_active_ = false;
      preset_active_ = false;
      mouse_pressed_ = false;
      settle_ticks_ = 0;
    }
  }

  void on_feedback(const visualization_msgs::msg::InteractiveMarkerFeedback::ConstSharedPtr & fb)
  {
    if (external_sdk_mode_ != 0U) {
      return;
    }
    const auto & p = fb->pose.position;
    const auto & o = fb->pose.orientation;
    if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z) ||
      !std::isfinite(o.w) || !std::isfinite(o.x) || !std::isfinite(o.y) || !std::isfinite(o.z))
    {
      return;
    }
    using Feedback = visualization_msgs::msg::InteractiveMarkerFeedback;
    if (fb->event_type == Feedback::MOUSE_DOWN) {
      if (!tracking_active_) {
        q_cmd_ = q_measured_;
      }
      preset_active_ = false;
      tracking_active_ = true;
      mouse_pressed_ = true;
      settle_ticks_ = 0;
      target_pose_ = pose_to_isometry(fb->pose);
    } else if (fb->event_type == Feedback::POSE_UPDATE) {
      if (!tracking_active_) {
        q_cmd_ = q_measured_;
      }
      preset_active_ = false;
      tracking_active_ = true;
      settle_ticks_ = mouse_pressed_ ? 0 : 25;
      target_pose_ = pose_to_isometry(fb->pose);
    } else if (fb->event_type == Feedback::MOUSE_UP) {
      mouse_pressed_ = false;
      target_pose_ = pose_to_isometry(fb->pose);
      if (tracking_active_) {
        settle_ticks_ = 25;
      }
    }
  }

  void on_menu_ready_pose(
    const visualization_msgs::msg::InteractiveMarkerFeedback::ConstSharedPtr &)
  {
    if (external_sdk_mode_ != 0U) {
      return;
    }
    q_cmd_ = q_measured_;
    preset_target_ = PoseTrackingIk::ready_pose();
    preset_active_ = true;
    tracking_active_ = false;
    mouse_pressed_ = false;
  }

  void on_menu_workbench_pose(
    const visualization_msgs::msg::InteractiveMarkerFeedback::ConstSharedPtr &)
  {
    if (external_sdk_mode_ != 0U) {
      return;
    }
    q_cmd_ = q_measured_;
    preset_target_ = PoseTrackingIk::workbench_inspect_pose();
    preset_active_ = true;
    tracking_active_ = false;
    mouse_pressed_ = false;
  }

  void on_menu_snap_to_ee(
    const visualization_msgs::msg::InteractiveMarkerFeedback::ConstSharedPtr &)
  {
    tracking_active_ = false;
    preset_active_ = false;
    mouse_pressed_ = false;
    q_cmd_ = q_measured_;
    sync_marker_to_measured(true);
  }

  void on_menu_touch_red_cube(
    const visualization_msgs::msg::InteractiveMarkerFeedback::ConstSharedPtr &)
  {
    if (external_sdk_mode_ != 0U) {
      return;
    }
    q_cmd_ = q_measured_;
    preset_active_ = false;
    tracking_active_ = true;
    mouse_pressed_ = false;
    settle_ticks_ = 110;  // ~2.2 s smooth descent onto the red cube top

    // Point gripper straight down (-Z_base = Ry(+pi/2) * +X_ee) over red cube (0.52, 0.16, 0.070).
    Eigen::Isometry3d touch_tf = Eigen::Isometry3d::Identity();
    touch_tf.translation() = Eigen::Vector3d(0.52, 0.16, 0.125);
    touch_tf.linear() = Eigen::AngleAxisd(1.57079632679, Eigen::Vector3d::UnitY()).toRotationMatrix();
    sync_marker_to_pose(touch_tf);
  }

  void publish_joints(const JointVec & q)
  {
    std_msgs::msg::Float64MultiArray msg;
    msg.data.resize(6);
    for (int i = 0; i < 6; ++i) {
      msg.data[static_cast<std::size_t>(i)] = q(i);
    }
    cmd_pub_->publish(msg);
  }

  void sync_marker_to_pose(const Eigen::Isometry3d & tf)
  {
    target_pose_ = tf;
    server_->setPose(kMarkerName, isometry_to_pose(tf));
    server_->applyChanges();
  }

  void sync_marker_to_measured(bool force)
  {
    const Eigen::Isometry3d ee_tf = tracker_.kinematics().forward_kinematics(q_measured_);
    if (!force) {
      const double pos_diff = (ee_tf.translation() - target_pose_.translation()).norm();
      const Eigen::AngleAxisd aa(ee_tf.linear() * target_pose_.linear().transpose());
      const double rot_diff = std::abs(aa.angle());
      if (pos_diff < 0.005 && rot_diff < 0.035) {
        return;
      }
    }
    sync_marker_to_pose(ee_tf);
  }

  void on_timer()
  {
    constexpr double kDt = 0.02;
    if (!has_joint_state_) {
      return;
    }

    if (external_sdk_mode_ != 0U) {
      if ((++marker_sync_div_ % 3U) == 0U) {
        sync_marker_to_measured(false);
      }
      return;
    }

    if (preset_active_) {
      q_cmd_ = tracker_.step_toward_joints(q_cmd_, preset_target_, kDt);
      publish_joints(q_cmd_);
      if ((++marker_sync_div_ % 2U) == 0U) {
        sync_marker_to_pose(tracker_.kinematics().forward_kinematics(q_cmd_));
      }
      if ((preset_target_ - q_cmd_).norm() < 1e-3 && (preset_target_ - q_measured_).norm() < 1e-2) {
        preset_active_ = false;
        sync_marker_to_measured(true);
      }
      return;
    }

    if (tracking_active_) {
      Eigen::Isometry3d clamped_target = target_pose_;
      if (enable_soft_stop_) {
        clamped_target.translation() = contact_model_.apply_compliant_stop(target_pose_);
      }
      q_cmd_ = tracker_.step_toward_pose(q_cmd_, clamped_target, kDt);
      publish_joints(q_cmd_);
      if (!mouse_pressed_) {
        if (settle_ticks_ > 0) {
          --settle_ticks_;
        } else {
          tracking_active_ = false;
          sync_marker_to_measured(true);
        }
      }
      return;
    }

    if ((++marker_sync_div_ % 5U) == 0U) {
      sync_marker_to_measured(false);
    }
  }

  PoseTrackingIk tracker_;
  WorkcellContactModel contact_model_;
  JointVec q_measured_;
  JointVec q_cmd_;
  JointVec preset_target_;
  Eigen::Isometry3d target_pose_;

  bool has_joint_state_{false};
  bool enable_soft_stop_{true};
  bool tracking_active_{false};
  bool preset_active_{false};
  bool mouse_pressed_{false};
  int settle_ticks_{0};
  uint32_t marker_sync_div_{0U};
  uint8_t external_sdk_mode_{0U};

  std::unique_ptr<interactive_markers::InteractiveMarkerServer> server_;
  interactive_markers::MenuHandler menu_handler_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_sub_;
  rclcpp::Subscription<std_msgs::msg::UInt8>::SharedPtr mode_sub_;
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr cmd_pub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace teleop_core

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<teleop_core::InteractiveEeMarkerNode>());
  rclcpp::shutdown();
  return 0;
}
