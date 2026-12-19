// Copyright 2026 Jerry

#include <chrono>
#include <memory>
#include <optional>
#include <string>

#include "behaviortree_cpp/bt_factory.h"
#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <rclcpp/rclcpp.hpp>

namespace slam_robot_navigation
{

// Halt only the navigation subtree, not the outer NavigateToPose action.
// Re-entering the subtree starts with ComputePathToPose, never the old path.
class WaitForLocalization : public BT::DecoratorNode
{
  using Diagnostics = diagnostic_msgs::msg::DiagnosticArray;
  using Clock = std::chrono::steady_clock;

public:
  WaitForLocalization(const std::string & name, const BT::NodeConfig & config)
  : BT::DecoratorNode(name, config),
    node_(config.blackboard->get<rclcpp::Node::SharedPtr>("node"))
  {
    group_ = node_->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive, false);
    executor_.add_callback_group(group_, node_->get_node_base_interface());
    rclcpp::SubscriptionOptions options;
    options.callback_group = group_;
    diagnostics_ = node_->create_subscription<Diagnostics>(
      "/custom_slam_3d/front_end_diagnostics", 10,
      [this](Diagnostics::ConstSharedPtr message) {
        for (const auto & status : message->status) {
          if (status.name != "custom_slam_3d/scan_to_map_front_end") {
            continue;
          }
          for (const auto & item : status.values) {
            if (item.key == "localization_state") {
              tracking_ = item.value == "tracking";
              interrupted_ |= !tracking_;
              stamp_ = message->header.stamp;
              received_ = Clock::now();
            }
          }
        }
      }, options);
  }

  static BT::PortsList providedPorts()
  {
    return {
      BT::InputPort<double>("timeout", 15.0, "Maximum wait for tracking, wall seconds"),
      BT::InputPort<double>("freshness", 0.5, "Maximum age of localization, seconds"),
      BT::InputPort<double>("settle", 0.2, "Tracking span before replanning, ROS seconds")};
  }

  void halt() override
  {
    waiting_.reset();
    restored_.reset();
    tracking_ = false;
    interrupted_ = false;
    BT::DecoratorNode::halt();
  }

private:
  BT::NodeStatus tick() override
  {
    executor_.spin_some();
    const auto now = Clock::now();
    const double age = (node_->now() - stamp_).seconds();
    const double freshness = getInput<double>("freshness").value();
    const bool ready = tracking_ && age >= -0.05 && age <= freshness &&
      std::chrono::duration<double>(now - received_).count() <= freshness;
    if (!ready || interrupted_) {
      restored_.reset();
      interrupted_ = false;
      if (!waiting_) {
        waiting_ = now;
        resetChild();
        RCLCPP_INFO(node_->get_logger(), "Paused navigation: waiting for localization");
      }
    }
    if (waiting_) {
      if (std::chrono::duration<double>(now - *waiting_).count() >=
        getInput<double>("timeout").value())
      {
        waiting_.reset();
        restored_.reset();
        RCLCPP_ERROR(node_->get_logger(), "Localization timeout; aborting navigation");
        return BT::NodeStatus::FAILURE;
      }
      if (!ready) {
        return BT::NodeStatus::RUNNING;
      }
      // The first map->odom after a jump is future-dated by the transform
      // tolerance. Planning immediately can interpolate across the jump.
      if (!restored_ || stamp_ < *restored_) {
        restored_ = stamp_;
      }
      if ((stamp_ - *restored_).seconds() < getInput<double>("settle").value()) {
        return BT::NodeStatus::RUNNING;
      }
      waiting_.reset();
      restored_.reset();
      RCLCPP_INFO(node_->get_logger(), "Localization restored; replanning to original goal");
    }
    return child_node_->executeTick();
  }

  rclcpp::Node::SharedPtr node_;
  rclcpp::CallbackGroup::SharedPtr group_;
  rclcpp::executors::SingleThreadedExecutor executor_;
  rclcpp::Subscription<Diagnostics>::SharedPtr diagnostics_;
  bool tracking_{false};
  bool interrupted_{false};
  rclcpp::Time stamp_{0, 0, RCL_ROS_TIME};
  Clock::time_point received_{};
  std::optional<Clock::time_point> waiting_;
  std::optional<rclcpp::Time> restored_;
};

}  // namespace slam_robot_navigation

BT_REGISTER_NODES(factory)
{
  factory.registerNodeType<slam_robot_navigation::WaitForLocalization>("WaitForLocalization");
}
