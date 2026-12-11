#include "swerve_controller/swerve_controller.hpp"
#include <hardware_interface/types/hardware_interface_type_values.hpp>
#include <pluginlib/class_list_macros.hpp>
#include <tf2/LinearMath/Quaternion.hpp>

constexpr double PI = 3.14159265358979323846;

// Wraps an angle to the range [-π, π]
double wrap_angle(double angle) { return std::remainder(angle, 2.0 * PI); }

namespace swerve_controller {

SwerveController::SwerveController() : ControllerInterface() {
  constexpr double nan = std::numeric_limits<double>::quiet_NaN();

  // Initializes the twist message with NaNs to indicate initial condition.
  twist_msg_.twist.linear.x = nan;
  twist_msg_.twist.linear.y = nan;
  twist_msg_.twist.linear.z = nan;
  twist_msg_.twist.angular.x = nan;
  twist_msg_.twist.angular.y = nan;
  twist_msg_.twist.angular.z = nan;
  twist_msg_box_.set(twist_msg_);

  odom_msg_ = std::make_shared<nav_msgs::msg::Odometry>();
  tf_msg_ = std::make_shared<geometry_msgs::msg::TransformStamped>();
}

controller_interface::CallbackReturn SwerveController::on_init() {
  auto node = get_node();

  // Declare parameters required by the controller.
  node->declare_parameter<double>("half_width");
  node->declare_parameter<double>("half_length");
  node->declare_parameter<double>("wheel_radius");
  node->declare_parameter<double>("steer_threshold", 0.1);
  node->declare_parameter<double>("cmd_vel_timeout", 0.5);
  node->declare_parameter<std::string>("odom_frame_id", "odom");
  node->declare_parameter<std::string>("base_frame_id", "base_link");
  node->declare_parameter<std::vector<std::string>>("wheel_joints",
                                                    std::vector<std::string>{});
  node->declare_parameter<std::vector<std::string>>("steering_joints",
                                                    std::vector<std::string>{});

  // Subscribe to the twist command topic.
  twist_sub_ = node->create_subscription<geometry_msgs::msg::TwistStamped>(
      "/cmd_vel", 10,
      [this](const geometry_msgs::msg::TwistStamped::SharedPtr msg) {
        if ((msg->header.stamp.sec == 0) && (msg->header.stamp.nanosec == 0)) {
          msg->header.stamp = get_node()->now();
        }

        twist_msg_box_.set(*msg);
      });

  odom_pub_ = node->create_publisher<nav_msgs::msg::Odometry>("/odom", 10);
  tf_broadcaster_ = std::make_shared<tf2_ros::TransformBroadcaster>(node);

  RCLCPP_INFO(node->get_logger(), "SwerveController initialized");

  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn
SwerveController::on_configure(const rclcpp_lifecycle::State &previous_state) {
  ControllerInterface::on_configure(previous_state);
  auto node = get_node();

  double half_width, half_length, cmd_vel_timeout;

  // Read parameter values and configure the controller.
  node->get_parameter("wheel_joints", wheel_joints_);
  node->get_parameter("steering_joints", steering_joints_);
  node->get_parameter("wheel_radius", wheel_radius_);
  node->get_parameter("steer_threshold", steer_threshold_);
  node->get_parameter("cmd_vel_timeout", cmd_vel_timeout);
  node->get_parameter("odom_frame_id", odom_frame_id_);
  node->get_parameter("base_frame_id", base_frame_id_);
  node->get_parameter("half_width", half_width);
  node->get_parameter("half_length", half_length);

  // Convert cmd_vel_timeout to rclcpp::Duration.
  cmd_vel_timeout_ = rclcpp::Duration::from_seconds(cmd_vel_timeout);

  // Validate parameter values.
  if (wheel_joints_.size() != 4 || steering_joints_.size() != 4) {
    RCLCPP_ERROR(
        node->get_logger(),
        "wheel_joints and steering_joints must have exactly 4 elements");

    return controller_interface::CallbackReturn::FAILURE;
  }

  if (wheel_radius_ <= 0) {
    RCLCPP_ERROR(node->get_logger(), "wheel_radius must be greater than 0");
    return controller_interface::CallbackReturn::FAILURE;
  }

  // Wheel offsets in order: front-left, front-right, back-left, back-right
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
  // Extract the list of interface names from the joint names provided.
  std::vector<std::string> state_interfaces;

  for (const auto &joint : wheel_joints_) {
    state_interfaces.push_back(joint + "/" +
                               hardware_interface::HW_IF_POSITION);
  }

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

controller_interface::return_type
SwerveController::update(const rclcpp::Time &time,
                         const rclcpp::Duration &period) {
  (void)period;

  // If we didn't receive the command interfaces we requested, return an error.
  if (command_interfaces_.size() != 8) {
    return controller_interface::return_type::ERROR;
  }

  // If we didn't receive the state interfaces we requested, return an error.
  if (state_interfaces_.size() != 8) {
    return controller_interface::return_type::ERROR;
  }

  // Try to update the last received twist message.
  if (auto twist_msg = twist_msg_box_.try_get()) {
    twist_msg_ = twist_msg.value();
  }

  if (isfinite(twist_msg_.twist.linear.x) &&
      isfinite(twist_msg_.twist.angular.z) &&
      (time - twist_msg_.header.stamp) < cmd_vel_timeout_) {
    // If the twist message is valid and within the timeout, update the motors.
    auto result = update_motors();

    if (result != controller_interface::return_type::OK) {
      return result;
    }
  } else {
    // Otherwise, set wheels to 0 (doesn't touch steering joints).
    for (int i = 0; i < 4; ++i) {
      if (!command_interfaces_[i].set_value(0.0)) {
        RCLCPP_ERROR(get_node()->get_logger(),
                     "Failed to set value for wheel %d", i);
        return controller_interface::return_type::ERROR;
      }
    }
  }

  return update_odometry(time, period);
}

controller_interface::return_type SwerveController::update_motors() {
  // Read the linear and angular velocity from the twist message.
  auto v = twist_msg_.twist.linear;
  auto w = twist_msg_.twist.angular.z;

  for (int i = 0; i < 4; ++i) {
    // Read the current steering angle from the state interface.
    const double theta = state_interfaces_[4 + i].get_optional().value_or(0.0);

    // Right side wheels are inverted.
    const double sign = (i % 2 == 0) ? 1.0 : -1.0;

    const double Ix = wheel_offsets_[i].first;
    const double Iy = wheel_offsets_[i].second;

    const double vix = v.x - Iy * w;
    const double viy = v.y + Ix * w;

    double vi = std::sqrt(vix * vix + viy * viy);
    double vtheta = -std::atan2(viy, vix);

    // If the difference to the target angle is greater than 90deg, reverse the
    // direction and wheel speed to reach it faster.
    if (vi > 1e-4 && std::abs(wrap_angle(vtheta - theta)) > PI / 2.0) {
      vtheta = wrap_angle(vtheta + PI);
      vi = -vi;
    }

    // If the speed is 0, do not send any steer commands
    if (std::abs(vi) < 1e-4) {
      if (!command_interfaces_[i].set_value(0.0)) {
        RCLCPP_ERROR(get_node()->get_logger(),
                     "Failed to set value for wheel %d", i);
        return controller_interface::return_type::ERROR;
      }

      continue;
    }

    // If we haven't finished steering to the target angle yet,
    // set the speed to zero and keep steering.
    if (std::abs(wrap_angle(theta - vtheta)) > steer_threshold_) {
      if (!command_interfaces_[i].set_value(0.0)) {
        RCLCPP_ERROR(get_node()->get_logger(),
                     "Failed to set value for wheel %d", i);
        return controller_interface::return_type::ERROR;
      }

      if (!command_interfaces_[4 + i].set_value(vtheta)) {
        RCLCPP_ERROR(get_node()->get_logger(),
                     "Failed to set value for steering %d", i);
        return controller_interface::return_type::ERROR;
      }

      continue;
    }

    // If we've finished steering and have a non-zero speed,
    // write the appropriate commands.

    if (!command_interfaces_[i].set_value(vi * sign / wheel_radius_)) {
      RCLCPP_ERROR(get_node()->get_logger(), "Failed to set value for wheel %d",
                   i);
      return controller_interface::return_type::ERROR;
    }

    if (!command_interfaces_[4 + i].set_value(vtheta)) {
      RCLCPP_ERROR(get_node()->get_logger(),
                   "Failed to set value for steering %d", i);
      return controller_interface::return_type::ERROR;
    }
  }

  return controller_interface::return_type::OK;
}

controller_interface::return_type
SwerveController::update_odometry(const rclcpp::Time &time,
                                  const rclcpp::Duration &period) {
  // Calculate odometry and update the odometry topics.

  // Get new wheel positions from the state interfaces.
  std::array<double, 4> new_wheel_pos;

  double d_theta_numerator = 0.0;
  double d_theta_denominator = 0.0;

  double omega_numerator = 0.0;
  double omega_denominator = 0.0;

  double dx = 0.0;
  double dy = 0.0;

  double vx = 0.0;
  double vy = 0.0;

  for (int i = 0; i < 4; ++i) {
    new_wheel_pos[i] = ((i % 2 == 0) ? 1.0 : -1.0) *
                       state_interfaces_[i].get_optional().value_or(0.0);

    const double angle = -state_interfaces_[i + 4].get_optional().value_or(0.0);
    const double delta = (new_wheel_pos[i] - wheel_pos_[i]) * wheel_radius_;

    const double dxi = delta * std::cos(angle);
    const double dyi = delta * std::sin(angle);

    const double Ix = wheel_offsets_[i].first;
    const double Iy = wheel_offsets_[i].second;

    dx += dxi / 4.0;
    dy += dyi / 4.0;

    d_theta_numerator += dyi * Ix - dxi * Iy;
    d_theta_denominator += Ix * Ix + Iy * Iy;

    if (period.seconds() == 0.0) {
      omega_denominator = 1.0;
      continue;
    }

    const double vix = dxi / period.seconds();
    const double viy = dyi / period.seconds();

    vx += vix / 4.0;
    vy += viy / 4.0;

    omega_numerator += viy * Ix - vix * Iy;
    omega_denominator += Ix * Ix + Iy * Iy;
  }

  auto omega = omega_numerator / omega_denominator;
  auto d_theta = d_theta_numerator / d_theta_denominator;
  auto theta_mid = theta_ + d_theta / 2.0;

  x_ += dx * std::cos(theta_mid) - dy * std::sin(theta_mid);
  y_ += dx * std::sin(theta_mid) + dy * std::cos(theta_mid);
  theta_ += d_theta;

  tf2::Quaternion orientation;
  orientation.setRPY(0.0, 0.0, theta_);

  odom_msg_->header.stamp = time;
  odom_msg_->header.frame_id = odom_frame_id_;
  odom_msg_->child_frame_id = base_frame_id_;
  odom_msg_->pose.pose.position.x = x_;
  odom_msg_->pose.pose.position.y = y_;
  odom_msg_->pose.pose.orientation.x = orientation.x();
  odom_msg_->pose.pose.orientation.y = orientation.y();
  odom_msg_->pose.pose.orientation.z = orientation.z();
  odom_msg_->pose.pose.orientation.w = orientation.w();
  odom_msg_->twist.twist.linear.x = vx;
  odom_msg_->twist.twist.linear.y = vy;
  odom_msg_->twist.twist.angular.z = omega;
  odom_pub_->publish(*odom_msg_);

  tf_msg_->header.stamp = time;
  tf_msg_->header.frame_id = odom_frame_id_;
  tf_msg_->child_frame_id = base_frame_id_;
  tf_msg_->transform.translation.x = x_;
  tf_msg_->transform.translation.y = y_;
  tf_msg_->transform.translation.z = 0.0;
  tf_msg_->transform.rotation.x = orientation.x();
  tf_msg_->transform.rotation.y = orientation.y();
  tf_msg_->transform.rotation.z = orientation.z();
  tf_msg_->transform.rotation.w = orientation.w();
  tf_broadcaster_->sendTransform(*tf_msg_);

  wheel_pos_ = new_wheel_pos;

  return controller_interface::return_type::OK;
}

} // namespace swerve_controller

PLUGINLIB_EXPORT_CLASS(swerve_controller::SwerveController,
                       controller_interface::ControllerInterface)
