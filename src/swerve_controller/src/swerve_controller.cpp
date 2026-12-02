#include "swerve_controller/swerve_controller.hpp"
#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include <controller_interface/controller_interface_base.hpp>
#include <pluginlib/class_list_macros.hpp>
#include <utility>
#include <vector>

namespace swerve_controller {

SwerveController::SwerveController() : ControllerInterface() {}

controller_interface::CallbackReturn SwerveController::on_init() {
  auto node = get_node();

  // Declare parameters required by the controller.
  node->declare_parameter<std::vector<std::string>>("wheel_joints",
                                                    std::vector<std::string>{});
  node->declare_parameter<std::vector<std::string>>("steering_joints",
                                                    std::vector<std::string>{});
  node->declare_parameter<double>("half_width", 0.0);
  node->declare_parameter<double>("half_length", 0.0);
  node->declare_parameter<double>("wheel_radius", 0.0);

  // Subscribe to the twist command topic.
  twist_sub_ = node->create_subscription<geometry_msgs::msg::Twist>(
      "/cmd_vel", 10, [this](const geometry_msgs::msg::Twist::SharedPtr msg) {
        this->twist_msg_ = msg;
      });

  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn
SwerveController::on_configure(const rclcpp_lifecycle::State &previous_state) {
  ControllerInterface::on_configure(previous_state);
  auto node = get_node();

  // Read parameter values and configure the controller.
  node->get_parameter("wheel_joints", wheel_joints_);
  node->get_parameter("steering_joints", steering_joints_);
  node->get_parameter("wheel_radius", wheel_radius_);

  double half_width, half_length;
  node->get_parameter("half_width", half_width);
  node->get_parameter("half_length", half_length);

  wheel_offsets_.clear();
  wheel_offsets_.emplace_back(half_length, half_width);
  wheel_offsets_.emplace_back(half_length, -half_width);
  wheel_offsets_.emplace_back(-half_length, half_width);
  wheel_offsets_.emplace_back(-half_length, -half_width);

  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::InterfaceConfiguration
SwerveController::command_interface_configuration() const {
  // Request command interfaces (to send commands to).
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
  // Request state interfaces (to read state from).
  // We need the state interfaces for the steering joints.
  std::vector<std::string> state_interfaces;

  for (const auto &joint : steering_joints_) {
    state_interfaces.push_back(joint + "/" +
                               hardware_interface::HW_IF_POSITION);
  }

  return controller_interface::InterfaceConfiguration{
      controller_interface::interface_configuration_type::INDIVIDUAL,
      state_interfaces,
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

constexpr double PI = 3.14159265358979323846;

double wrap_to_pi(double angle) { return std::remainder(angle, 2.0 * PI); }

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

  // If we didn't receive the state interfaces we requested, return an error.
  if (state_interfaces_.size() != steering_joints_.size()) {
    return controller_interface::return_type::ERROR;
  }

  // If we haven't received a command, set all wheel joints to 0 and return.
  if (!twist_msg_) {
    for (std::size_t i = 0; i < wheel_joints_.size(); ++i) {
      if (!command_interfaces_[i].set_value(0.0)) {
        return controller_interface::return_type::ERROR;
      }
    }

    return controller_interface::return_type::OK;
  }

  const auto steering_offset = wheel_joints_.size();

  auto v = twist_msg_->linear;
  auto w = twist_msg_->angular.z;

  bool is_steering_complete = true;
  std::vector<std::pair<double, double>> speed_steer_values{};

  for (std::size_t i = 0; i < wheel_joints_.size(); ++i) {
    const double Ix = wheel_offsets_[i].first;
    const double Iy = wheel_offsets_[i].second;

    const double vix = v.x - Iy * w;
    const double viy = v.y + Ix * w;

    double vi = std::sqrt(vix * vix + viy * viy);
    double vtheta = -std::atan2(viy, vix);

    const double theta = state_interfaces_[i].get_optional().value_or(0.0);

    if (vi > 1e-4 && std::abs(wrap_to_pi(vtheta - theta)) > PI / 2.0) {
      vtheta = wrap_to_pi(vtheta + PI);
      vi = -vi;
    }

    if (std::abs(wrap_to_pi(theta - vtheta)) > 0.1) {
      is_steering_complete = false;
    }

    speed_steer_values.emplace_back(vi, vtheta);
  }

  for (std::size_t i = 0; i < wheel_joints_.size(); ++i) {
    if (!command_interfaces_[i + steering_offset].set_value(
            speed_steer_values[i].second)) {
      return controller_interface::return_type::ERROR;
    }
  }

  if (!is_steering_complete) {
    for (std::size_t i = 0; i < wheel_joints_.size(); ++i) {
      if (!command_interfaces_[i].set_value(0.0)) {
        return controller_interface::return_type::ERROR;
      }
    }

    return controller_interface::return_type::OK;
  }

  for (std::size_t i = 0; i < wheel_joints_.size(); ++i) {
    const double speed = speed_steer_values[i].first;
    const double sign = (i % 2 == 0) ? 1.0 : -1.0;

    if (std::abs(speed) < 1e-4) {
      if (!command_interfaces_[i].set_value(0.0)) {
        return controller_interface::return_type::ERROR;
      }

      continue;
    }

    if (!command_interfaces_[i].set_value(speed * sign / wheel_radius_)) {
      return controller_interface::return_type::ERROR;
    }
  }

  return controller_interface::return_type::OK;
}

} // namespace swerve_controller

PLUGINLIB_EXPORT_CLASS(swerve_controller::SwerveController,
                       controller_interface::ControllerInterface)
