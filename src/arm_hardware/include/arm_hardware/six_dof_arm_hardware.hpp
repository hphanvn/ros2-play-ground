#pragma once

#include <array>
#include <string>

#include "arm_hardware/mock_vendor_sdk.hpp"
#include "hardware_interface/handle.hpp"
#include "hardware_interface/hardware_info.hpp"
#include "hardware_interface/system_interface.hpp"
#include "hardware_interface/types/hardware_interface_return_values.hpp"
#include "rclcpp/macros.hpp"
#include "rclcpp_lifecycle/state.hpp"

namespace arm_hardware
{

/// Minimal ros2_control SystemInterface plugin wrapping MockVendorSdk.
/// Uses the ROS 2 Jazzy framework-managed state/command interface handles.
class SixDofArmHardware : public hardware_interface::SystemInterface
{
public:
  RCLCPP_SHARED_PTR_DEFINITIONS(SixDofArmHardware)

  hardware_interface::CallbackReturn on_init(
    const hardware_interface::HardwareComponentInterfaceParams & params) override;

  hardware_interface::CallbackReturn on_configure(
    const rclcpp_lifecycle::State & previous_state) override;

  hardware_interface::CallbackReturn on_activate(
    const rclcpp_lifecycle::State & previous_state) override;

  hardware_interface::CallbackReturn on_deactivate(
    const rclcpp_lifecycle::State & previous_state) override;

  hardware_interface::return_type read(
    const rclcpp::Time & time,
    const rclcpp::Duration & period) override;

  hardware_interface::return_type write(
    const rclcpp::Time & time,
    const rclcpp::Duration & period) override;

private:
  MockVendorSdk sdk_{};
  std::array<std::string, 6> joint_names_{
    "joint1", "joint2", "joint3", "joint4", "joint5", "joint6"};
  std::array<double, 6> initial_positions_{0.0, 0.25, -0.35, 0.0, 0.55, 0.0};
};

}  // namespace arm_hardware
