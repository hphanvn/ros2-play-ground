#include <algorithm>
#include <chrono>
#include <cmath>
#include <memory>
#include <string>
#include <vector>

#include "geometry_msgs/msg/twist_stamped.hpp"
#include "rcl_interfaces/msg/set_parameters_result.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "std_msgs/msg/float64_multi_array.hpp"
#include "teleop_core/arm_kinematics.hpp"

namespace teleop_core
{

/// Converts /teleop/safe_cmd Cartesian twists into joint commands using Damped Least Squares IK.
class CartesianIkNode : public rclcpp::Node
{
public:
  CartesianIkNode()
  : Node("cartesian_ik_node"),
    q_(ArmKinematics::ready_pose())
  {
    damping_lambda_ = this->declare_parameter<double>("damping_lambda", 0.05);
    max_joint_vel_ = this->declare_parameter<double>("max_joint_vel", 2.0);
    publish_joint_states_ = this->declare_parameter<bool>("publish_joint_states", true);
    publish_forward_cmd_ = this->declare_parameter<bool>("publish_forward_cmd", false);
    drive_to_singularity_ = this->declare_parameter<bool>("drive_to_singularity", false);

    twist_sub_ = this->create_subscription<geometry_msgs::msg::TwistStamped>(
      "/teleop/safe_cmd", rclcpp::QoS(10),
      [this](const geometry_msgs::msg::TwistStamped::SharedPtr msg) {
        last_twist_(0) = msg->twist.linear.x;
        last_twist_(1) = msg->twist.linear.y;
        last_twist_(2) = msg->twist.linear.z;
        last_twist_(3) = msg->twist.angular.x;
        last_twist_(4) = msg->twist.angular.y;
        last_twist_(5) = msg->twist.angular.z;
      });

    if (publish_joint_states_) {
      joint_pub_ = this->create_publisher<sensor_msgs::msg::JointState>("/joint_states", rclcpp::QoS(10));
    } else {
      // Track live joint_states from ros2_control when hardware owns /joint_states.
      joint_sub_ = this->create_subscription<sensor_msgs::msg::JointState>(
        "/joint_states", rclcpp::QoS(10),
        [this](const sensor_msgs::msg::JointState::SharedPtr msg) {
          if (has_hw_feedback_ || msg->name.size() != msg->position.size()) {
            return;
          }
          std::size_t matched = 0;
          JointVec q_init = q_;
          for (std::size_t i = 0; i < msg->name.size(); ++i) {
            const double val = msg->position[i];
            if (!std::isfinite(val)) {
              continue;
            }
            for (int j = 0; j < 6; ++j) {
              if (msg->name[i] == ("joint" + std::to_string(j + 1))) {
                q_init(j) = val;
                ++matched;
                break;
              }
            }
          }
          if (matched == 6) {
            q_ = kin_.clamp_joints(q_init);
            has_hw_feedback_ = true;
          }
        });
    }

    if (publish_forward_cmd_) {
      forward_cmd_pub_ = this->create_publisher<std_msgs::msg::Float64MultiArray>(
        "/forward_position_controller/commands", rclcpp::QoS(10));
    }

    param_cb_handle_ = this->add_on_set_parameters_callback(
      [this](const std::vector<rclcpp::Parameter> & params) {
        rcl_interfaces::msg::SetParametersResult res;
        res.successful = true;
        for (const auto & p : params) {
          if (p.get_name() == "damping_lambda") {
            if (p.as_double() < 0.0) {
              res.successful = false;
              res.reason = "damping_lambda must be >= 0.0";
              return res;
            }
            damping_lambda_ = p.as_double();
          } else if (p.get_name() == "max_joint_vel") {
            max_joint_vel_ = std::max(0.05, p.as_double());
          } else if (p.get_name() == "drive_to_singularity") {
            drive_to_singularity_ = p.as_bool();
          }
        }
        return res;
      });

    timer_ = this->create_wall_timer(
      std::chrono::milliseconds(10),
      std::bind(&CartesianIkNode::on_timer, this));

    RCLCPP_INFO(
      this->get_logger(),
      "Cartesian IK node started (lambda=%.4f, pub_js=%d, pub_fwd=%d)",
      damping_lambda_, publish_joint_states_ ? 1 : 0, publish_forward_cmd_ ? 1 : 0);
  }

private:
  void on_timer()
  {
    constexpr double kDt = 0.01;

    if (drive_to_singularity_) {
      const JointVec target = ArmKinematics::singular_pose();
      const JointVec diff = target - q_;
      for (int i = 0; i < 6; ++i) {
        q_(i) += std::clamp(diff(i), -0.5 * kDt, 0.5 * kDt);
      }
      q_ = kin_.clamp_joints(q_);
    }

    const IkResult ik = kin_.solve_dls_ik(q_, last_twist_, damping_lambda_, max_joint_vel_);
    if (!drive_to_singularity_) {
      q_ = kin_.clamp_joints(q_ + ik.dq_clamped * kDt);
    }

    RCLCPP_INFO_THROTTLE(
      this->get_logger(), *this->get_clock(), 2000,
      "IK lambda=%.4f sigma_min=%.5f ||dq_raw||=%.3f ||dq_clamped||=%.3f",
      damping_lambda_, ik.sigma_min, ik.dq_unclamped.norm(), ik.dq_clamped.norm());

    const rclcpp::Time now = this->get_clock()->now();
    if (joint_pub_) {
      sensor_msgs::msg::JointState js;
      js.header.stamp = now;
      js.name = {"joint1", "joint2", "joint3", "joint4", "joint5", "joint6"};
      js.position.resize(6);
      js.velocity.resize(6);
      for (int i = 0; i < 6; ++i) {
        js.position[static_cast<std::size_t>(i)] = q_(i);
        js.velocity[static_cast<std::size_t>(i)] = ik.dq_clamped(i);
      }
      joint_pub_->publish(js);
    }

    if (forward_cmd_pub_) {
      std_msgs::msg::Float64MultiArray cmd;
      cmd.data.resize(6);
      for (int i = 0; i < 6; ++i) {
        cmd.data[static_cast<std::size_t>(i)] = q_(i);
      }
      forward_cmd_pub_->publish(cmd);
    }
  }

  ArmKinematics kin_{};
  JointVec q_{JointVec::Zero()};
  TwistVec last_twist_{TwistVec::Zero()};
  bool has_hw_feedback_{false};

  double damping_lambda_{0.05};
  double max_joint_vel_{2.0};
  bool publish_joint_states_{true};
  bool publish_forward_cmd_{false};
  bool drive_to_singularity_{false};

  rclcpp::Subscription<geometry_msgs::msg::TwistStamped>::SharedPtr twist_sub_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_sub_;
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr joint_pub_;
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr forward_cmd_pub_;
  rclcpp::TimerBase::SharedPtr timer_;
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr param_cb_handle_;
};

}  // namespace teleop_core

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<teleop_core::CartesianIkNode>());
  rclcpp::shutdown();
  return 0;
}
