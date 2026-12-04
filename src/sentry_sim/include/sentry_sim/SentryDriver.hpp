#ifndef SENTRY_DRIVER_HPP
#define SENTRY_DRIVER_HPP

#include <rclcpp/macros.hpp>
#include <webots_ros2_driver/PluginInterface.hpp>
#include <webots_ros2_driver/WebotsNode.hpp>

#include <geometry_msgs/msg/twist.hpp>
#include <rclcpp/subscription.hpp>

class SentryDriver : public webots_ros2_driver::PluginInterface {
public:
  void step() override;
  void init(webots_ros2_driver::WebotsNode *node,
            std::unordered_map<std::string, std::string> &parameters) override;

  void driveBasedOnHeading(float forward, float sideways, float rotational, float heading);

private:
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr
      cmd_vel_subscription;
  geometry_msgs::msg::Twist cmd_vel_msg;

  WbDeviceTag wheel_fl;
  WbDeviceTag wheel_bl;
  WbDeviceTag wheel_br;
  WbDeviceTag wheel_fr;

  WbDeviceTag imu;
};

#endif // SENTRY_DRIVER_HPP
