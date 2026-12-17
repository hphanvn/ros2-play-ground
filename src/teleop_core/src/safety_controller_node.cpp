#include "teleop_core/safety_controller_node.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <functional>

namespace teleop_core
{
namespace
{

constexpr double kDefaultHomeDurationSec = 3.0;
constexpr double kControlPeriodSec = 0.01;  // 100 Hz

}  // namespace

SafetyControllerNode::SafetyControllerNode(const rclcpp::NodeOptions & options)
: rclcpp_lifecycle::LifecycleNode("safety_controller", options)
{
  this->declare_parameter<double>("max_linear_vel", 0.30);
  this->declare_parameter<double>("max_angular_vel", 1.00);
  this->declare_parameter<double>("max_linear_accel", 1.50);
  this->declare_parameter<double>("max_angular_accel", 4.00);
  this->declare_parameter<double>("workspace_min_x", 0.15);
  this->declare_parameter<double>("workspace_max_x", 0.75);
  this->declare_parameter<double>("workspace_min_y", -0.45);
  this->declare_parameter<double>("workspace_max_y", 0.45);
  this->declare_parameter<double>("workspace_min_z", 0.05);
  this->declare_parameter<double>("workspace_max_z", 0.85);
  this->declare_parameter<int>("watchdog_timeout_ms", 250);
  this->declare_parameter<double>("cautious_scale", 0.50);
  this->declare_parameter<std::string>("qos_reliability", "best_effort");
  this->declare_parameter<bool>("publish_joint_states", true);
}

SafetyConfig SafetyControllerNode::read_config_from_params() const
{
  SafetyConfig cfg;
  cfg.max_linear_vel = this->get_parameter("max_linear_vel").as_double();
  cfg.max_angular_vel = this->get_parameter("max_angular_vel").as_double();
  cfg.max_linear_accel = this->get_parameter("max_linear_accel").as_double();
  cfg.max_angular_accel = this->get_parameter("max_angular_accel").as_double();
  cfg.workspace_min = {
    this->get_parameter("workspace_min_x").as_double(),
    this->get_parameter("workspace_min_y").as_double(),
    this->get_parameter("workspace_min_z").as_double()
  };
  cfg.workspace_max = {
    this->get_parameter("workspace_max_x").as_double(),
    this->get_parameter("workspace_max_y").as_double(),
    this->get_parameter("workspace_max_z").as_double()
  };
  cfg.watchdog_timeout_ns =
    static_cast<int64_t>(this->get_parameter("watchdog_timeout_ms").as_int()) * 1'000'000LL;
  cfg.cautious_scale = this->get_parameter("cautious_scale").as_double();
  return cfg;
}

SafetyControllerNode::CallbackReturn SafetyControllerNode::on_configure(
  const rclcpp_lifecycle::State & state)
{
  (void)state;
  filter_.update_config(read_config_from_params());
  filter_.reset_state();
  loop_jitter_.reset();

  qos_reliability_ = this->get_parameter("qos_reliability").as_string();
  publish_joint_states_ = this->get_parameter("publish_joint_states").as_bool();
  active_qos_mode_ = (qos_reliability_ == "reliable")
    ? teleop_msgs::srv::SetTeleopMode::Request::QOS_RELIABLE
    : teleop_msgs::srv::SetTeleopMode::Request::QOS_BEST_EFFORT;

  // LifecyclePublishers suppress output while unconfigured/inactive so downstream hardware
  // never receives commands before safety validation is active.
  safe_cmd_pub_ = this->create_publisher<geometry_msgs::msg::TwistStamped>(
    "/teleop/safe_cmd", rclcpp::QoS(10));
  metrics_pub_ = this->create_publisher<teleop_msgs::msg::LoopMetrics>(
    "/teleop/loop_metrics", rclcpp::QoS(10));
  joint_state_pub_ = this->create_publisher<sensor_msgs::msg::JointState>(
    "/joint_states", rclcpp::QoS(10));

  mode_srv_ = this->create_service<teleop_msgs::srv::SetTeleopMode>(
    "/teleop/set_mode",
    std::bind(&SafetyControllerNode::on_set_mode, this, std::placeholders::_1, std::placeholders::_2));

  home_action_srv_ = rclcpp_action::create_server<MoveToHome>(
    this,
    "/teleop/move_to_home",
    std::bind(&SafetyControllerNode::handle_home_goal, this, std::placeholders::_1, std::placeholders::_2),
    std::bind(&SafetyControllerNode::handle_home_cancel, this, std::placeholders::_1),
    std::bind(&SafetyControllerNode::handle_home_accepted, this, std::placeholders::_1));

  // Keep the callback handle alive as a member; dropping it unregisters the callback.
  param_cb_handle_ = this->add_on_set_parameters_callback(
    std::bind(&SafetyControllerNode::on_parameters_changed, this, std::placeholders::_1));

  RCLCPP_INFO(this->get_logger(), "SafetyController configured (qos=%s)", qos_reliability_.c_str());
  return CallbackReturn::SUCCESS;
}

SafetyControllerNode::CallbackReturn SafetyControllerNode::on_activate(
  const rclcpp_lifecycle::State & state)
{
  (void)state;
  is_active_ = true;
  filter_.disarm_watchdog();
  last_control_ns_ = this->get_clock()->now().nanoseconds();
  last_joint_pub_ns_ = last_control_ns_;

  safe_cmd_pub_->on_activate();
  metrics_pub_->on_activate();
  joint_state_pub_->on_activate();

  create_command_subscription();

  control_timer_ = this->create_wall_timer(
    std::chrono::milliseconds(10),
    std::bind(&SafetyControllerNode::on_control_timer, this));
  metrics_timer_ = this->create_wall_timer(
    std::chrono::milliseconds(500),
    std::bind(&SafetyControllerNode::on_metrics_timer, this));

  RCLCPP_INFO(this->get_logger(), "SafetyController activated (100 Hz safety loop running)");
  return CallbackReturn::SUCCESS;
}

SafetyControllerNode::CallbackReturn SafetyControllerNode::on_deactivate(
  const rclcpp_lifecycle::State & state)
{
  (void)state;
  is_active_ = false;

  if (control_timer_) {
    control_timer_->cancel();
    control_timer_.reset();
  }
  if (metrics_timer_) {
    metrics_timer_->cancel();
    metrics_timer_.reset();
  }
  cmd_sub_.reset();

  if (active_home_goal_ && active_home_goal_->is_active()) {
    auto res = std::make_shared<MoveToHome::Result>();
    res->success = false;
    res->message = "Aborted: safety_controller deactivated";
    active_home_goal_->abort(res);
    active_home_goal_.reset();
  }

  // Emit one final zero twist before deactivating the publisher so actuators halt cleanly.
  if (safe_cmd_pub_ && safe_cmd_pub_->is_activated()) {
    geometry_msgs::msg::TwistStamped zero_msg;
    zero_msg.header.stamp = this->get_clock()->now();
    zero_msg.header.frame_id = "base_link";
    safe_cmd_pub_->publish(zero_msg);
  }

  if (safe_cmd_pub_) {
    safe_cmd_pub_->on_deactivate();
  }
  if (metrics_pub_) {
    metrics_pub_->on_deactivate();
  }
  if (joint_state_pub_) {
    joint_state_pub_->on_deactivate();
  }

  RCLCPP_INFO(this->get_logger(), "SafetyController deactivated");
  return CallbackReturn::SUCCESS;
}

SafetyControllerNode::CallbackReturn SafetyControllerNode::on_cleanup(
  const rclcpp_lifecycle::State & state)
{
  (void)state;
  cmd_sub_.reset();
  control_timer_.reset();
  metrics_timer_.reset();
  mode_srv_.reset();
  home_action_srv_.reset();
  param_cb_handle_.reset();
  safe_cmd_pub_.reset();
  metrics_pub_.reset();
  joint_state_pub_.reset();
  filter_.reset_state();
  loop_jitter_.reset();
  RCLCPP_INFO(this->get_logger(), "SafetyController cleaned up");
  return CallbackReturn::SUCCESS;
}

SafetyControllerNode::CallbackReturn SafetyControllerNode::on_shutdown(
  const rclcpp_lifecycle::State & state)
{
  if (is_active_) {
    on_deactivate(state);
  }
  on_cleanup(state);
  RCLCPP_INFO(this->get_logger(), "SafetyController shut down");
  return CallbackReturn::SUCCESS;
}

void SafetyControllerNode::create_command_subscription()
{
  rclcpp::QoS qos(rclcpp::KeepLast(1));
  if (qos_reliability_ == "reliable") {
    qos.reliable();
  } else {
    qos.best_effort();
  }
  qos.durability_volatile();

  rclcpp::SubscriptionOptions sub_opts;
  sub_opts.event_callbacks.incompatible_qos_callback =
    [this](rclcpp::QOSRequestedIncompatibleQoSInfo & info) {
      RCLCPP_WARN_THROTTLE(
        this->get_logger(), *this->get_clock(), 2000,
        "Incompatible QoS on /teleop/cmd (total_count=%d, last_policy_kind=%u)",
        info.total_count, static_cast<unsigned>(info.last_policy_kind));
    };

  cmd_sub_ = this->create_subscription<teleop_msgs::msg::TeleopCommand>(
    "/teleop/cmd", qos,
    std::bind(&SafetyControllerNode::on_teleop_command, this, std::placeholders::_1),
    sub_opts);
}

rcl_interfaces::msg::SetParametersResult SafetyControllerNode::on_parameters_changed(
  const std::vector<rclcpp::Parameter> & params)
{
  rcl_interfaces::msg::SetParametersResult result;
  result.successful = true;

  SafetyConfig cfg = filter_.config();
  for (const auto & p : params) {
    if (p.get_name() == "max_linear_vel") {
      if (p.as_double() <= 0.0) {
        result.successful = false;
        result.reason = "max_linear_vel must be > 0";
        return result;
      }
      cfg.max_linear_vel = p.as_double();
    } else if (p.get_name() == "max_angular_vel") {
      if (p.as_double() <= 0.0) {
        result.successful = false;
        result.reason = "max_angular_vel must be > 0";
        return result;
      }
      cfg.max_angular_vel = p.as_double();
    } else if (p.get_name() == "max_linear_accel") {
      if (p.as_double() <= 0.0) {
        result.successful = false;
        result.reason = "max_linear_accel must be > 0";
        return result;
      }
      cfg.max_linear_accel = p.as_double();
    } else if (p.get_name() == "max_angular_accel") {
      if (p.as_double() <= 0.0) {
        result.successful = false;
        result.reason = "max_angular_accel must be > 0";
        return result;
      }
      cfg.max_angular_accel = p.as_double();
    } else if (p.get_name() == "watchdog_timeout_ms") {
      if (p.as_int() < 20) {
        result.successful = false;
        result.reason = "watchdog_timeout_ms must be >= 20";
        return result;
      }
      cfg.watchdog_timeout_ns = static_cast<int64_t>(p.as_int()) * 1'000'000LL;
    } else if (p.get_name() == "cautious_scale") {
      const double s = p.as_double();
      if (s <= 0.0 || s > 1.0) {
        result.successful = false;
        result.reason = "cautious_scale must be in (0.0, 1.0]";
        return result;
      }
      cfg.cautious_scale = s;
    } else if (p.get_name() == "workspace_min_x") {
      cfg.workspace_min.x = p.as_double();
    } else if (p.get_name() == "workspace_max_x") {
      cfg.workspace_max.x = p.as_double();
    } else if (p.get_name() == "workspace_min_y") {
      cfg.workspace_min.y = p.as_double();
    } else if (p.get_name() == "workspace_max_y") {
      cfg.workspace_max.y = p.as_double();
    } else if (p.get_name() == "workspace_min_z") {
      cfg.workspace_min.z = p.as_double();
    } else if (p.get_name() == "workspace_max_z") {
      cfg.workspace_max.z = p.as_double();
    }
  }

  if (cfg.workspace_min.x >= cfg.workspace_max.x ||
      cfg.workspace_min.y >= cfg.workspace_max.y ||
      cfg.workspace_min.z >= cfg.workspace_max.z)
  {
    result.successful = false;
    result.reason = "workspace_min must be strictly less than workspace_max on all axes";
    return result;
  }

  filter_.update_config(cfg);
  return result;
}

void SafetyControllerNode::on_teleop_command(const teleop_msgs::msg::TeleopCommand::SharedPtr msg)
{
  const int64_t now_ns = this->get_clock()->now().nanoseconds();
  if (now_ns <= 0) {
    return;
  }
  CommandSample sample;
  sample.seq = msg->seq;
  sample.twist.linear = {
    msg->delta_pose.twist.linear.x,
    msg->delta_pose.twist.linear.y,
    msg->delta_pose.twist.linear.z
  };
  sample.twist.angular = {
    msg->delta_pose.twist.angular.x,
    msg->delta_pose.twist.angular.y,
    msg->delta_pose.twist.angular.z
  };
  sample.clutch_engaged = msg->clutch_engaged;
  sample.gripper_cmd = msg->gripper_cmd;

  filter_.ingest_command(sample, now_ns);
}

void SafetyControllerNode::on_control_timer()
{
  const rclcpp::Time now = this->get_clock()->now();
  const int64_t now_ns = now.nanoseconds();
  if (now_ns <= 0) {
    return;
  }
  const double raw_dt_sec = (last_control_ns_ > 0)
    ? static_cast<double>(now_ns - last_control_ns_) * 1e-9
    : kControlPeriodSec;
  const double dt_sec = std::clamp(raw_dt_sec, 0.0, 0.05);

  if (last_control_ns_ > 0) {
    const double jitter_us = (raw_dt_sec - kControlPeriodSec) * 1e6;
    loop_jitter_.record(jitter_us);
  }
  last_control_ns_ = now_ns;

  if (active_home_goal_) {
    step_homing_motion(now);
  }

  const Twist6 safe = filter_.step(now_ns, dt_sec);

  // While homing is not running, integrate safe velocity lightly into joint_positions_
  // so joints move away from zero and MoveToHome has real joint error to zero out.
  if (!active_home_goal_) {
    const double dt_clamped = std::clamp(dt_sec, 0.0, 0.05);
    joint_positions_[0] = std::clamp(joint_positions_[0] + safe.linear.x * dt_clamped, -1.5, 1.5);
    joint_positions_[1] = std::clamp(joint_positions_[1] + safe.linear.y * dt_clamped, -1.5, 1.5);
    joint_positions_[2] = std::clamp(joint_positions_[2] + safe.linear.z * dt_clamped, -1.5, 1.5);
    joint_positions_[5] = std::clamp(joint_positions_[5] + safe.angular.z * dt_clamped, -1.5, 1.5);
  }

  if (safe_cmd_pub_ && safe_cmd_pub_->is_activated()) {
    geometry_msgs::msg::TwistStamped out;
    out.header.stamp = now;
    out.header.frame_id = "base_link";
    if (!active_home_goal_) {
      out.twist.linear.x = safe.linear.x;
      out.twist.linear.y = safe.linear.y;
      out.twist.linear.z = safe.linear.z;
      out.twist.angular.x = safe.angular.x;
      out.twist.angular.y = safe.angular.y;
      out.twist.angular.z = safe.angular.z;
    }
    safe_cmd_pub_->publish(out);
  }

  if (publish_joint_states_ && (now_ns - last_joint_pub_ns_) >= 20'000'000LL) {
    last_joint_pub_ns_ = now_ns;
    publish_joint_states(now);
  }
}

void SafetyControllerNode::on_metrics_timer()
{
  if (!metrics_pub_ || !metrics_pub_->is_activated()) {
    return;
  }
  const auto pct = loop_jitter_.compute();
  teleop_msgs::msg::LoopMetrics m;
  m.stamp = this->get_clock()->now();
  m.jitter_p50_us = pct.p50_us;
  m.jitter_p95_us = pct.p95_us;
  m.jitter_p99_us = pct.p99_us;
  m.dropped_packet_count = filter_.dropped_packet_count();
  m.watchdog_state = static_cast<uint8_t>(filter_.watchdog_state());
  m.window_samples = pct.count;
  metrics_pub_->publish(m);
}

void SafetyControllerNode::on_set_mode(
  const std::shared_ptr<teleop_msgs::srv::SetTeleopMode::Request> req,
  std::shared_ptr<teleop_msgs::srv::SetTeleopMode::Response> res)
{
  using Req = teleop_msgs::srv::SetTeleopMode::Request;

  if (req->reset_estop) {
    filter_.reset_estop();
  }
  if (req->set_clutch) {
    filter_.set_clutch(req->clutch_enabled);
  }
  if (req->safety_mode == Req::MODE_NORMAL || req->safety_mode == Req::MODE_CAUTIOUS) {
    filter_.set_safety_mode(req->safety_mode);
  }
  if (req->qos_mode == Req::QOS_BEST_EFFORT || req->qos_mode == Req::QOS_RELIABLE) {
    active_qos_mode_ = req->qos_mode;
    qos_reliability_ = (req->qos_mode == Req::QOS_RELIABLE) ? "reliable" : "best_effort";
    if (is_active_) {
      create_command_subscription();
    }
  }

  res->success = true;
  res->message = "Teleop mode updated";
  res->clutch_active = filter_.clutch_active();
  res->estop_active = filter_.estop_active();
  res->active_safety_mode = filter_.safety_mode();
  res->active_qos_mode = active_qos_mode_;
}

rclcpp_action::GoalResponse SafetyControllerNode::handle_home_goal(
  const rclcpp_action::GoalUUID & uuid,
  std::shared_ptr<const MoveToHome::Goal> goal)
{
  (void)uuid;
  (void)goal;
  if (!is_active_ || filter_.estop_active()) {
    RCLCPP_WARN(this->get_logger(), "Rejecting MoveToHome goal (active=%d, estop=%d)",
      is_active_ ? 1 : 0, filter_.estop_active() ? 1 : 0);
    return rclcpp_action::GoalResponse::REJECT;
  }
  return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
}

rclcpp_action::CancelResponse SafetyControllerNode::handle_home_cancel(
  const std::shared_ptr<GoalHandleHome> goal_handle)
{
  (void)goal_handle;
  RCLCPP_INFO(this->get_logger(), "MoveToHome cancellation requested");
  return rclcpp_action::CancelResponse::ACCEPT;
}

void SafetyControllerNode::handle_home_accepted(const std::shared_ptr<GoalHandleHome> goal_handle)
{
  if (active_home_goal_ && active_home_goal_->is_active()) {
    auto abort_res = std::make_shared<MoveToHome::Result>();
    abort_res->success = false;
    abort_res->message = "Preempted by a newer MoveToHome goal";
    active_home_goal_->abort(abort_res);
  }

  active_home_goal_ = goal_handle;
  home_start_joints_ = joint_positions_;
  home_start_ns_ = this->get_clock()->now().nanoseconds();
  home_last_feedback_ns_ = 0;

  const float req_dur = goal_handle->get_goal()->duration_sec;
  home_duration_sec_ = (req_dur > 0.05F) ? static_cast<double>(req_dur) : kDefaultHomeDurationSec;
}

void SafetyControllerNode::step_homing_motion(const rclcpp::Time & now)
{
  if (!active_home_goal_) {
    return;
  }

  const int64_t now_ns = now.nanoseconds();
  const double elapsed_sec = static_cast<double>(now_ns - home_start_ns_) * 1e-9;

  auto compute_max_err = [&]() -> double {
    double max_err = 0.0;
    for (double q : joint_positions_) {
      max_err = std::max(max_err, std::abs(q));
    }
    return max_err;
  };

  if (active_home_goal_->is_canceling()) {
    auto res = std::make_shared<MoveToHome::Result>();
    res->success = false;
    res->message = "MoveToHome canceled by client";
    res->final_max_joint_error_rad = compute_max_err();
    res->elapsed_sec = static_cast<float>(elapsed_sec);
    active_home_goal_->canceled(res);
    active_home_goal_.reset();
    return;
  }

  const double u = std::clamp(elapsed_sec / home_duration_sec_, 0.0, 1.0);
  // Quintic/cubic smoothstep ensures zero velocity at start and end of homing.
  const double alpha = u * u * (3.0 - 2.0 * u);

  double max_err = 0.0;
  for (std::size_t i = 0; i < 6; ++i) {
    joint_positions_[i] = home_start_joints_[i] * (1.0 - alpha);
    max_err = std::max(max_err, std::abs(joint_positions_[i]));
  }

  if ((now_ns - home_last_feedback_ns_) >= 50'000'000LL) {
    home_last_feedback_ns_ = now_ns;
    auto fb = std::make_shared<MoveToHome::Feedback>();
    fb->max_joint_error_rad = max_err;
    for (std::size_t i = 0; i < 6; ++i) {
      fb->joint_errors_rad[i] = std::abs(joint_positions_[i]);
    }
    fb->progress_ratio = static_cast<float>(u);
    active_home_goal_->publish_feedback(fb);
  }

  if (u >= 1.0) {
    joint_positions_.fill(0.0);
    auto res = std::make_shared<MoveToHome::Result>();
    res->success = true;
    res->message = "Arm reached home configuration";
    res->final_max_joint_error_rad = 0.0;
    res->elapsed_sec = static_cast<float>(elapsed_sec);
    active_home_goal_->succeed(res);
    active_home_goal_.reset();
  }
}

void SafetyControllerNode::publish_joint_states(const rclcpp::Time & now)
{
  if (!joint_state_pub_ || !joint_state_pub_->is_activated()) {
    return;
  }
  sensor_msgs::msg::JointState js;
  js.header.stamp = now;
  js.name = {"joint1", "joint2", "joint3", "joint4", "joint5", "joint6"};
  js.position.assign(joint_positions_.begin(), joint_positions_.end());
  joint_state_pub_->publish(js);
}

}  // namespace teleop_core

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<teleop_core::SafetyControllerNode>();
  rclcpp::spin(node->get_node_base_interface());
  rclcpp::shutdown();
  return 0;
}
