#include "arm_hardware/six_dof_arm_hardware.hpp"

#include <cmath>
#include <cstdlib>

#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "rclcpp/rclcpp.hpp"

namespace arm_hardware
{

hardware_interface::CallbackReturn SixDofArmHardware::on_init(
  const hardware_interface::HardwareComponentInterfaceParams & params)
{
  if (hardware_interface::SystemInterface::on_init(params) !=
    hardware_interface::CallbackReturn::SUCCESS)
  {
    return hardware_interface::CallbackReturn::ERROR;
  }

  if (info_.joints.size() != 6) {
    RCLCPP_ERROR(
      get_logger(), "Expected 6 joints in URDF <ros2_control>, got %zu", info_.joints.size());
    return hardware_interface::CallbackReturn::ERROR;
  }

  for (std::size_t i = 0; i < 6; ++i) {
    joint_names_[i] = info_.joints[i].name;
    for (const auto & state_if : info_.joints[i].state_interfaces) {
      if (state_if.name == hardware_interface::HW_IF_POSITION && !state_if.initial_value.empty()) {
        initial_positions_[i] = std::strtod(state_if.initial_value.c_str(), nullptr);
      }
    }
  }

  sdk_.initialize(initial_positions_);
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn SixDofArmHardware::on_configure(
  const rclcpp_lifecycle::State & previous_state)
{
  (void)previous_state;
  sdk_.initialize(initial_positions_);
  const auto & pos = sdk_.positions();
  const auto & vel = sdk_.velocities();
  for (std::size_t i = 0; i < 6; ++i) {
    set_state(joint_names_[i] + "/position", pos[i]);
    set_state(joint_names_[i] + "/velocity", vel[i]);
    set_command(joint_names_[i] + "/position", pos[i]);
  }
  RCLCPP_INFO(get_logger(), "SixDofArmHardware configured");
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn SixDofArmHardware::on_activate(
  const rclcpp_lifecycle::State & previous_state)
{
  (void)previous_state;
  sdk_.set_enabled(true);
  const auto & pos = sdk_.positions();
  for (std::size_t i = 0; i < 6; ++i) {
    set_command(joint_names_[i] + "/position", pos[i]);
  }
  RCLCPP_INFO(get_logger(), "SixDofArmHardware activated");
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn SixDofArmHardware::on_deactivate(
  const rclcpp_lifecycle::State & previous_state)
{
  (void)previous_state;
  sdk_.set_enabled(false);
  RCLCPP_INFO(get_logger(), "SixDofArmHardware deactivated");
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::return_type SixDofArmHardware::read(
  const rclcpp::Time & time,
  const rclcpp::Duration & period)
{
  (void)time;
  sdk_.step(period.seconds());
  const auto & pos = sdk_.positions();
  const auto & vel = sdk_.velocities();
  for (std::size_t i = 0; i < 6; ++i) {
    set_state(joint_names_[i] + "/position", pos[i]);
    set_state(joint_names_[i] + "/velocity", vel[i]);
  }
  return hardware_interface::return_type::OK;
}

hardware_interface::return_type SixDofArmHardware::write(
  const rclcpp::Time & time,
  const rclcpp::Duration & period)
{
  (void)time;
  (void)period;
  std::array<double, 6> targets{};
  for (std::size_t i = 0; i < 6; ++i) {
    const double cmd = get_command<double>(joint_names_[i] + "/position");
    targets[i] = std::isfinite(cmd) ? cmd : sdk_.positions()[i];
  }
  sdk_.set_target_positions(targets);
  return hardware_interface::return_type::OK;
}

}  // namespace arm_hardware

PLUGINLIB_EXPORT_CLASS(arm_hardware::SixDofArmHardware, hardware_interface::SystemInterface)
