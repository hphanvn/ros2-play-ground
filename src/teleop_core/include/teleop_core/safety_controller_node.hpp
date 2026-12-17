#pragma once

#include <array>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include "geometry_msgs/msg/twist_stamped.hpp"
#include "rcl_interfaces/msg/set_parameters_result.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "teleop_core/jitter_stats.hpp"
#include "teleop_core/safety_filter.hpp"
#include "teleop_msgs/action/move_to_home.hpp"
#include "teleop_msgs/msg/loop_metrics.hpp"
#include "teleop_msgs/msg/teleop_command.hpp"
#include "teleop_msgs/srv/set_teleop_mode.hpp"

namespace teleop_core
{

/// Lifecycle-managed teleop safety controller for Labs 2 & 3.
/// Owns /teleop/cmd subscription, /teleop/safe_cmd output, /teleop/set_mode service,
/// /teleop/move_to_home action server, and watchdog / workspace safety enforcement.
class SafetyControllerNode : public rclcpp_lifecycle::LifecycleNode
{
public:
  using MoveToHome = teleop_msgs::action::MoveToHome;
  using GoalHandleHome = rclcpp_action::ServerGoalHandle<MoveToHome>;
  using CallbackReturn = rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn;

  explicit SafetyControllerNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

  CallbackReturn on_configure(const rclcpp_lifecycle::State & state) override;
  CallbackReturn on_activate(const rclcpp_lifecycle::State & state) override;
  CallbackReturn on_deactivate(const rclcpp_lifecycle::State & state) override;
  CallbackReturn on_cleanup(const rclcpp_lifecycle::State & state) override;
  CallbackReturn on_shutdown(const rclcpp_lifecycle::State & state) override;

private:
  void create_command_subscription();
  SafetyConfig read_config_from_params() const;
  rcl_interfaces::msg::SetParametersResult on_parameters_changed(
    const std::vector<rclcpp::Parameter> & params);

  void on_teleop_command(const teleop_msgs::msg::TeleopCommand::SharedPtr msg);
  void on_control_timer();
  void on_metrics_timer();

  void on_set_mode(
    const std::shared_ptr<teleop_msgs::srv::SetTeleopMode::Request> req,
    std::shared_ptr<teleop_msgs::srv::SetTeleopMode::Response> res);

  rclcpp_action::GoalResponse handle_home_goal(
    const rclcpp_action::GoalUUID & uuid,
    std::shared_ptr<const MoveToHome::Goal> goal);
  rclcpp_action::CancelResponse handle_home_cancel(
    const std::shared_ptr<GoalHandleHome> goal_handle);
  void handle_home_accepted(const std::shared_ptr<GoalHandleHome> goal_handle);
  void step_homing_motion(const rclcpp::Time & now);
  void publish_joint_states(const rclcpp::Time & now);

  SafetyFilter filter_{};
  JitterStats<2048> loop_jitter_{};
  bool is_active_{false};
  bool publish_joint_states_{true};
  std::string qos_reliability_{"best_effort"};
  uint8_t active_qos_mode_{teleop_msgs::srv::SetTeleopMode::Request::QOS_BEST_EFFORT};

  int64_t last_control_ns_{0};
  int64_t last_joint_pub_ns_{0};
  std::array<double, 6> joint_positions_{0.25, -0.30, 0.20, -0.15, 0.35, -0.10};

  // Active homing action state (driven by the 100 Hz control timer to avoid blocking threads).
  std::shared_ptr<GoalHandleHome> active_home_goal_{};
  std::array<double, 6> home_start_joints_{};
  int64_t home_start_ns_{0};
  int64_t home_last_feedback_ns_{0};
  double home_duration_sec_{3.0};

  rclcpp_lifecycle::LifecyclePublisher<geometry_msgs::msg::TwistStamped>::SharedPtr safe_cmd_pub_;
  rclcpp_lifecycle::LifecyclePublisher<teleop_msgs::msg::LoopMetrics>::SharedPtr metrics_pub_;
  rclcpp_lifecycle::LifecyclePublisher<sensor_msgs::msg::JointState>::SharedPtr joint_state_pub_;

  rclcpp::Subscription<teleop_msgs::msg::TeleopCommand>::SharedPtr cmd_sub_;
  rclcpp::Service<teleop_msgs::srv::SetTeleopMode>::SharedPtr mode_srv_;
  rclcpp_action::Server<MoveToHome>::SharedPtr home_action_srv_;

  rclcpp::TimerBase::SharedPtr control_timer_;
  rclcpp::TimerBase::SharedPtr metrics_timer_;
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr param_cb_handle_;
};

}  // namespace teleop_core
