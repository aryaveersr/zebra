#include "swerve_controller/swerve_controller.hpp"
#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include <array>
#include <controller_interface/controller_interface_base.hpp>
#include <pluginlib/class_list_macros.hpp>
#include <tf2/LinearMath/Quaternion.hpp>
#include <utility>
#include <vector>

constexpr double PI = 3.14159265358979323846;

// Wraps an angle to the range [-π, π]
double wrap_angle(double angle) { return std::remainder(angle, 2.0 * PI); }

namespace swerve_controller {

SwerveController::SwerveController() : ControllerInterface() {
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
  node->declare_parameter<std::string>("odom_frame_id", "odom");
  node->declare_parameter<std::string>("base_frame_id", "base_link");
  node->declare_parameter<std::vector<std::string>>("wheel_joints",
                                                    std::vector<std::string>{});
  node->declare_parameter<std::vector<std::string>>("steering_joints",
                                                    std::vector<std::string>{});

  // Subscribe to the twist command topic.
  twist_sub_ = node->create_subscription<geometry_msgs::msg::Twist>(
      "/cmd_vel", 10, [this](const geometry_msgs::msg::Twist::SharedPtr msg) {
        this->twist_msg_ = msg;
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

  double half_width, half_length;

  // Read parameter values and configure the controller.
  node->get_parameter("wheel_joints", wheel_joints_);
  node->get_parameter("steering_joints", steering_joints_);
  node->get_parameter("wheel_radius", wheel_radius_);
  node->get_parameter("steer_threshold", steer_threshold_);
  node->get_parameter("odom_frame_id", odom_frame_id_);
  node->get_parameter("base_frame_id", base_frame_id_);
  node->get_parameter("half_width", half_width);
  node->get_parameter("half_length", half_length);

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
  (void)time;
  (void)period;

  // If we didn't receive the command interfaces we requested, return an error.
  if (command_interfaces_.size() != 8) {
    return controller_interface::return_type::ERROR;
  }

  // If we didn't receive the state interfaces we requested, return an error.
  if (state_interfaces_.size() != 8) {
    return controller_interface::return_type::ERROR;
  }

  if (twist_msg_) {
    // Update the motors if we have received a command.
    auto result = update_motors();
    if (result != controller_interface::return_type::OK) {
      return result;
    }
  } else {
    // If we haven't received a command, set all wheel joints to 0 and return.
    for (std::size_t i = 0; i < 4; ++i) {
      if (!command_interfaces_[i].set_value(0.0)) {
        return controller_interface::return_type::ERROR;
      }
    }
  }

  return update_odometry(time, period);
}

controller_interface::return_type SwerveController::update_motors() {
  // Calculate and update motor outputs for the wheel and steering joints.

  // Read the linear and angular velocity from the twist message.
  auto v = twist_msg_->linear;
  auto w = twist_msg_->angular.z;

  // The speed and steering values for each wheel.
  std::array<std::pair<double, double>, 4> speed_steer_values{};

  // Whether we have reached the target steering angle for all wheel.
  bool is_steering_complete = true;

  for (std::size_t i = 0; i < 4; ++i) {
    const double Ix = wheel_offsets_[i].first;
    const double Iy = wheel_offsets_[i].second;

    const double vix = v.x - Iy * w;
    const double viy = v.y + Ix * w;

    double vi = std::sqrt(vix * vix + viy * viy);
    double vtheta = -std::atan2(viy, vix);

    // Read the current steering angle from the state interface.
    const double theta = state_interfaces_[4 + i].get_optional().value_or(0.0);

    // If the difference to the target angle is greater than 90deg, reverse the
    // direction and wheel speed to reach it faster.
    if (vi > 1e-4 && std::abs(wrap_angle(vtheta - theta)) > PI / 2.0) {
      vtheta = wrap_angle(vtheta + PI);
      vi = -vi;
    }

    // If we haven't reached the target angle, set the flag to false.
    if (std::abs(wrap_angle(theta - vtheta)) > steer_threshold_) {
      is_steering_complete = false;
    }

    speed_steer_values[i] = std::make_pair(vi, vtheta);
  }

  // Write the steering values to the command interfaces.
  for (std::size_t i = 0; i < 4; ++i) {
    if (!command_interfaces_[4 + i].set_value(speed_steer_values[i].second)) {
      RCLCPP_ERROR(get_node()->get_logger(),
                   "Failed to set value for steering joint %zu", i);
      return controller_interface::return_type::ERROR;
    }
  }

  // Write the speed values to the command interfaces.
  for (std::size_t i = 0; i < 4; ++i) {
    const double speed = speed_steer_values[i].first;

    // The right wheels' speed has to be inverted.
    const double sign = (i % 2 == 0) ? 1.0 : -1.0;

    // If the steering is not complete or the speed is close to zero, set the
    // value to 0.
    if (!is_steering_complete || std::abs(speed) < 1e-4) {
      if (!command_interfaces_[i].set_value(0.0)) {
        RCLCPP_ERROR(get_node()->get_logger(),
                     "Failed to set value for wheel %zu", i);
        return controller_interface::return_type::ERROR;
      }

      continue;
    }

    // Convert the speed to rad/s and write it.
    if (!command_interfaces_[i].set_value(speed * sign / wheel_radius_)) {
      RCLCPP_ERROR(get_node()->get_logger(),
                   "Failed to set value for wheel %zu", i);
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

  for (std::size_t i = 0; i < 4; ++i) {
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
