#include <cmath>
#include <memory>

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/quaternion.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"

namespace
{

double yaw_degrees(const geometry_msgs::msg::Quaternion & orientation)
{
  constexpr double radians_to_degrees = 180.0 / 3.14159265358979323846;
  const auto & q = orientation;
  const double sin_yaw = 2.0 * (q.w * q.z + q.x * q.y);
  const double cos_yaw = 1.0 - 2.0 * (q.y * q.y + q.z * q.z);
  return std::atan2(sin_yaw, cos_yaw) * radians_to_degrees;
}

class LocalizationSubscriber : public rclcpp::Node
{
public:
  LocalizationSubscriber()
  : Node("localization_subscriber_cpp")
  {
    const rclcpp::QoS qos(10);
    odometry_subscription_ = create_subscription<nav_msgs::msg::Odometry>(
      "/odom", qos,
      [this](const nav_msgs::msg::Odometry & message) {on_odometry(message);});
    map_pose_subscription_ = create_subscription<geometry_msgs::msg::PoseStamped>(
      "/localization/pose", qos,
      [this](const geometry_msgs::msg::PoseStamped & message) {on_map_pose(message);});
  }

private:
  void on_odometry(const nav_msgs::msg::Odometry & message)
  {
    const auto & pose = message.pose.pose;
    RCLCPP_INFO_THROTTLE(
      get_logger(), *get_clock(), 1000, "%s -> %s: x=%.3f m y=%.3f m z=%.3f m yaw=%.1f deg",
      message.header.frame_id.c_str(), message.child_frame_id.c_str(),
      pose.position.x, pose.position.y, pose.position.z, yaw_degrees(pose.orientation));
  }

  void on_map_pose(const geometry_msgs::msg::PoseStamped & message)
  {
    const double age_s = (now() - rclcpp::Time(message.header.stamp)).seconds();
    if (age_s < -0.020 || age_s > 0.750) {
      return;
    }

    const auto & pose = message.pose;
    RCLCPP_INFO_THROTTLE(
      get_logger(), *get_clock(), 1000, "%s -> mid360_imu: x=%.3f m y=%.3f m z=%.3f m yaw=%.1f deg",
      message.header.frame_id.c_str(), pose.position.x, pose.position.y, pose.position.z,
      yaw_degrees(pose.orientation));
  }

  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odometry_subscription_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr map_pose_subscription_;
};

}  // namespace

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<LocalizationSubscriber>());
  rclcpp::shutdown();
  return 0;
}
