#include <chrono>
#include <cmath>
#include <memory>
#include <stdexcept>

#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <rclcpp/rclcpp.hpp>

namespace slam_robot_slam_3d
{

// Separate executor: a stalled GICP callback or frozen /clock must not keep
// the previous command alive. Never replay commands received while blocked.
class LocalizationVelocityGate : public rclcpp::Node
{
  using Clock = std::chrono::steady_clock;
  using Twist = geometry_msgs::msg::Twist;
  using Diagnostics = diagnostic_msgs::msg::DiagnosticArray;

public:
  LocalizationVelocityGate()
  : Node("localization_velocity_gate")
  {
    timeout_ = declare_parameter<double>("localization.watchdog_seconds", 0.5);
    if (!std::isfinite(timeout_) || timeout_ <= 0.0) {
      throw std::invalid_argument("invalid localization watchdog interval");
    }
    output_ = create_publisher<Twist>("/cmd_vel", 1);
    input_ = create_subscription<Twist>(
      "/custom_slam_3d/navigation_cmd_vel", 1,
      [this](Twist::ConstSharedPtr command) {
        if (allowed()) {
          last_command_ = Clock::now();
          output_->publish(*command);
        } else {
          stop();
        }
      });
    status_ = create_subscription<Diagnostics>(
      "/custom_slam_3d/front_end_diagnostics", 1,
      [this](Diagnostics::ConstSharedPtr message) {
        tracking_ = false;
        for (const auto & status : message->status) {
          if (status.name != "custom_slam_3d/scan_to_map_front_end") {
            continue;
          }
          for (const auto & item : status.values) {
            if (item.key == "localization_state" && item.value == "tracking") {
              tracking_ = true;
            }
          }
        }
        scan_stamp_ = message->header.stamp;
        last_status_ = Clock::now();
        if (!allowed()) {
          stop();
        }
      });
    timer_ = create_wall_timer(
      std::chrono::milliseconds(50), [this]() {
        if (!allowed() || expired(last_command_)) {
          stop();
        }
      });
  }

private:
  bool expired(Clock::time_point time) const
  {
    return std::chrono::duration<double>(Clock::now() - time).count() > timeout_;
  }

  bool allowed() const
  {
    const double age = (now() - scan_stamp_).seconds();
    return tracking_ && !expired(last_status_) && age >= -0.05 && age <= timeout_;
  }

  void stop()
  {
    output_->publish(Twist{});
  }

  double timeout_;
  bool tracking_{false};
  rclcpp::Time scan_stamp_{0, 0, RCL_ROS_TIME};
  Clock::time_point last_status_{};
  Clock::time_point last_command_{};
  rclcpp::Publisher<Twist>::SharedPtr output_;
  rclcpp::Subscription<Twist>::SharedPtr input_;
  rclcpp::Subscription<Diagnostics>::SharedPtr status_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace slam_robot_slam_3d

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<slam_robot_slam_3d::LocalizationVelocityGate>());
  rclcpp::shutdown();
  return 0;
}
