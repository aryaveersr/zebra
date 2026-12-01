#ifndef SWERVE_CONTROLLER_HPP
#define SWERVE_CONTROLLER_HPP

#include "controller_interface/controller_interface.hpp"
#include <controller_interface/controller_interface_base.hpp>
#include <string>
#include <vector>

namespace swerve_controller {

class SwerveController : public controller_interface::ControllerInterface {
public:
  SwerveController();

  controller_interface::CallbackReturn on_init() override;

  controller_interface::InterfaceConfiguration
  command_interface_configuration() const override;

  controller_interface::InterfaceConfiguration
  state_interface_configuration() const override;

  controller_interface::CallbackReturn
  on_configure(const rclcpp_lifecycle::State &previous_state) override;

  controller_interface::CallbackReturn
  on_activate(const rclcpp_lifecycle::State &previous_state) override;

  controller_interface::CallbackReturn
  on_deactivate(const rclcpp_lifecycle::State &previous_state) override;

  controller_interface::return_type
  update(const rclcpp::Time &time, const rclcpp::Duration &period) override;

private:
  std::vector<std::string> wheel_joints_;
  std::vector<std::string> steering_joints_;
};

} // namespace swerve_controller

#endif // SWERVE_CONTROLLER_HPP
