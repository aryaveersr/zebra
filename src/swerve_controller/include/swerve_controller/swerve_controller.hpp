#ifndef SWERVE_CONTROLLER_HPP
#define SWERVE_CONTROLLER_HPP

#include <array>
#include <controller_interface/controller_interface.hpp>
#include <controller_interface/controller_interface_base.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/duration.hpp>
#include <rclcpp/time.hpp>
#include <realtime_tools/realtime_thread_safe_box.hpp>
#include <string>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_broadcaster.h>
#include <tf2_ros/transform_listener.h>
#include <utility>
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
  double wheel_radius_;
  double steer_threshold_;

  std::string odom_frame_id_;
  std::string base_frame_id_;

  rclcpp::Duration cmd_vel_timeout_ = rclcpp::Duration::from_seconds(0.5);

  // Joint names.
  std::vector<std::string> wheel_joints_;
  std::vector<std::string> steering_joints_;

  // Position of each wheel relative to the robot center.
  std::vector<std::pair<double, double>> wheel_offsets_;

  // Receiving twist messages.
  rclcpp::Subscription<geometry_msgs::msg::TwistStamped>::SharedPtr twist_sub_;
  geometry_msgs::msg::TwistStamped twist_msg_;
  realtime_tools::RealtimeThreadSafeBox<geometry_msgs::msg::TwistStamped>
      twist_msg_box_{};

  // Odometry state.
  double x_ = 0.0;
  double y_ = 0.0;
  double theta_ = 0.0;

  // Last known wheel positions.
  std::array<double, 4> wheel_pos_ = {0.0, 0.0, 0.0, 0.0};

  // Publishing /odom.
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
  nav_msgs::msg::Odometry::SharedPtr odom_msg_;

  // Publishing /tf.
  std::shared_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
  geometry_msgs::msg::TransformStamped::SharedPtr tf_msg_;

  // Helper functions.
  controller_interface::return_type update_motors();

  controller_interface::return_type
  update_odometry(const rclcpp::Time &time, const rclcpp::Duration &period);
};

} // namespace swerve_controller

#endif // SWERVE_CONTROLLER_HPP
