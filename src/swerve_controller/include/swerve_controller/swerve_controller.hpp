#ifndef SWERVE_CONTROLLER_HPP
#define SWERVE_CONTROLLER_HPP

#include "controller_interface/controller_interface.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include <controller_interface/controller_interface_base.hpp>
#include <string>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_broadcaster.h>
#include <tf2_ros/transform_listener.h>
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
  // Joint names.
  std::vector<std::string> wheel_joints_;
  std::vector<std::string> steering_joints_;

  // Position of each wheel relative to the robot center.
  std::vector<std::pair<double, double>> wheel_offsets_;

  double wheel_radius_;
  double steer_threshold_;

  // Last known wheel positions.
  std::array<double, 4> wheel_pos_ = {0.0, 0.0, 0.0, 0.0};

  // Receiving twist messages.
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr twist_sub_;
  geometry_msgs::msg::Twist::SharedPtr twist_msg_;

  // Odometry state.
  double x_ = 0.0;
  double y_ = 0.0;
  double theta_ = 0.0;

  // Publishing /odom.
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
  nav_msgs::msg::Odometry::SharedPtr odom_msg_ =
      std::make_shared<nav_msgs::msg::Odometry>();

  // Publishing /tf.
  std::shared_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
  geometry_msgs::msg::TransformStamped::SharedPtr tf_msg_ =
      std::make_shared<geometry_msgs::msg::TransformStamped>();

  controller_interface::return_type update_motors();
  controller_interface::return_type
  update_odometry(const rclcpp::Time &time, const rclcpp::Duration &period);
};

} // namespace swerve_controller

#endif // SWERVE_CONTROLLER_HPP
