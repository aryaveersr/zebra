#include "swerve_controller/swerve_controller.hpp"
#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include <controller_interface/controller_interface_base.hpp>
#include <pluginlib/class_list_macros.hpp>

namespace swerve_controller {

SwerveController::SwerveController() : ControllerInterface() {}

controller_interface::CallbackReturn SwerveController::on_init() {
  auto node = get_node();

  // Declare parameters required by the controller.
  node->declare_parameter<std::vector<std::string>>("wheel_joints",
                                                    std::vector<std::string>{});
  node->declare_parameter<std::vector<std::string>>("steering_joints",
                                                    std::vector<std::string>{});

  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn
SwerveController::on_configure(const rclcpp_lifecycle::State &previous_state) {
  ControllerInterface::on_configure(previous_state);
  auto node = get_node();

  // Read parameter values and configure the controller.
  node->get_parameter("wheel_joints", wheel_joints_);
  node->get_parameter("steering_joints", steering_joints_);

  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::InterfaceConfiguration
SwerveController::command_interface_configuration() const {
  // Request command interfaces (the joints that we send commands to).
  // Extract the list of interface names from the joint names provided.
  std::vector<std::string> interfaces;

  for (const auto &joint : wheel_joints_) {
    interfaces.push_back(joint + "/" + hardware_interface::HW_IF_VELOCITY);
  }

  for (const auto &joint : steering_joints_) {
    interfaces.push_back(joint + "/" + hardware_interface::HW_IF_POSITION);
  }

  return controller_interface::InterfaceConfiguration{
      controller_interface::interface_configuration_type::INDIVIDUAL,
      interfaces,
  };
}

controller_interface::InterfaceConfiguration
SwerveController::state_interface_configuration() const {
  // The controller requires no state interfaces, so we request none.
  return controller_interface::InterfaceConfiguration{
      controller_interface::interface_configuration_type::NONE,
  };
}

controller_interface::CallbackReturn
SwerveController::on_activate(const rclcpp_lifecycle::State &previous_state) {
  (void)previous_state;
  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn
SwerveController::on_deactivate(const rclcpp_lifecycle::State &previous_state) {
  (void)previous_state;
  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::return_type
SwerveController::update(const rclcpp::Time &time,
                         const rclcpp::Duration &period) {
  (void)time;
  (void)period;

  // If we didn't receive the command interfaces we requested, return an error.
  if (command_interfaces_.size() !=
      wheel_joints_.size() + steering_joints_.size()) {
    return controller_interface::return_type::ERROR;
  }

  constexpr double forward_wheel_speed = 1.0;

  for (std::size_t i = 0; i < wheel_joints_.size(); ++i) {
    const bool right_wheel = i % 2 == 1;
    const double wheel_speed =
        right_wheel ? -forward_wheel_speed : forward_wheel_speed;

    if (!command_interfaces_[i].set_value(wheel_speed)) {
      return controller_interface::return_type::ERROR;
    }
  }

  const auto steering_offset = wheel_joints_.size();
  for (std::size_t i = 0; i < steering_joints_.size(); ++i) {
    if (!command_interfaces_[steering_offset + i].set_value(0.0)) {
      return controller_interface::return_type::ERROR;
    }
  }

  return controller_interface::return_type::OK;
}

} // namespace swerve_controller

PLUGINLIB_EXPORT_CLASS(swerve_controller::SwerveController,
                       controller_interface::ControllerInterface)
