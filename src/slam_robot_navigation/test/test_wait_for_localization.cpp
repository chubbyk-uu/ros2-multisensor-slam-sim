// Copyright 2026 Jerry

#include <gtest/gtest.h>

#include <chrono>
#include <memory>
#include <string>
#include <thread>

#include "behaviortree_cpp/bt_factory.h"
#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <rclcpp/rclcpp.hpp>

namespace
{

using namespace std::chrono_literals;
using BT::NodeStatus;
using Diagnostics = diagnostic_msgs::msg::DiagnosticArray;

class Route : public BT::StatefulActionNode
{
public:
  using BT::StatefulActionNode::StatefulActionNode;
  static BT::PortsList providedPorts() {return {};}
  NodeStatus onStart() override
  {
    ++starts;
    return NodeStatus::RUNNING;
  }
  NodeStatus onRunning() override {return NodeStatus::RUNNING;}
  void onHalted() override {++stops;}
  int starts{0};
  int stops{0};
};

class LocalizationTree : public testing::Test
{
protected:
  static void SetUpTestSuite() {rclcpp::init(0, nullptr);}
  static void TearDownTestSuite() {rclcpp::shutdown();}

  void SetUp() override
  {
    // Isolate the test from any other running ROS nodes.
    rclcpp::NodeOptions options;
    options.parameter_overrides({rclcpp::Parameter("use_sim_time", true)});
    options.arguments({"--ros-args", "-r", "/custom_slam_3d/front_end_diagnostics:=~/test"});
    node = std::make_shared<rclcpp::Node>("test_wait_for_localization", options);
    publisher = node->create_publisher<Diagnostics>("~/test", 10);
    factory.registerFromPlugin(PLUGIN_PATH);
    factory.registerNodeType<Route>("Route");
    auto board = BT::Blackboard::create();
    board->set("node", node);
    const std::string xml =
      R"(<root BTCPP_format="4"><BehaviorTree ID="MainTree">
      <WaitForLocalization timeout="0.3" settle="0.01"><Route/></WaitForLocalization>
      </BehaviorTree></root>)";
    tree = factory.createTreeFromText(xml, board);
    route = dynamic_cast<Route *>(tree.subtrees.at(0)->nodes.at(1).get());
    ASSERT_NE(route, nullptr);
    const auto limit = std::chrono::steady_clock::now() + 3s;
    while (!publisher->get_subscription_count() && std::chrono::steady_clock::now() < limit) {
      std::this_thread::sleep_for(5ms);
    }
    ASSERT_GT(publisher->get_subscription_count(), 0U);
  }

  NodeStatus send(const std::string & state, unsigned int milliseconds)
  {
    Diagnostics msg;
    msg.header.stamp.nanosec = milliseconds * 1000000U;
    auto & status = msg.status.emplace_back();
    status.name = "custom_slam_3d/scan_to_map_front_end";
    auto & item = status.values.emplace_back();
    item.key = "localization_state";
    item.value = state;
    publisher->publish(msg);
    // Spin discovery and subscription events even on a busy test host.
    NodeStatus result = NodeStatus::RUNNING;
    const auto end = std::chrono::steady_clock::now() + 25ms;
    do {
      std::this_thread::sleep_for(2ms);
      result = tree.tickExactlyOnce();
    } while (result == NodeStatus::RUNNING && std::chrono::steady_clock::now() < end);
    return result;
  }

  rclcpp::Node::SharedPtr node;
  rclcpp::Publisher<Diagnostics>::SharedPtr publisher;
  BT::BehaviorTreeFactory factory;
  BT::Tree tree;
  Route * route{nullptr};
};

TEST_F(LocalizationTree, CancelsOldPathAndStartsANewOneAfterFreshScans)
{
  ASSERT_EQ(tree.tickExactlyOnce(), NodeStatus::RUNNING);
  ASSERT_EQ(send("tracking", 0), NodeStatus::RUNNING);
  ASSERT_EQ(send("tracking", 10), NodeStatus::RUNNING);
  ASSERT_EQ(route->starts, 1);
  ASSERT_EQ(send("verifying", 15), NodeStatus::RUNNING);
  EXPECT_EQ(route->stops, 1);
  ASSERT_EQ(send("lost", 20), NodeStatus::RUNNING);
  ASSERT_EQ(send("tracking", 25), NodeStatus::RUNNING);
  ASSERT_EQ(send("tracking", 25), NodeStatus::RUNNING);
  EXPECT_EQ(route->starts, 1);
  ASSERT_EQ(send("tracking", 40), NodeStatus::RUNNING);
  EXPECT_EQ(route->starts, 2);
  EXPECT_EQ(route->stops, 1);
}

TEST_F(LocalizationTree, WaitExpiresEvenWithoutClockOrDiagnostics)
{
  ASSERT_EQ(tree.tickExactlyOnce(), NodeStatus::RUNNING);
  std::this_thread::sleep_for(350ms);
  EXPECT_EQ(tree.tickExactlyOnce(), NodeStatus::FAILURE);
  EXPECT_EQ(route->starts, 0);
}

TEST_F(LocalizationTree, CancelClearsTheDeadlineAndDoesNotResumeTheOldRoute)
{
  ASSERT_EQ(send("tracking", 0), NodeStatus::RUNNING);
  ASSERT_EQ(send("tracking", 10), NodeStatus::RUNNING);
  ASSERT_EQ(send("lost", 15), NodeStatus::RUNNING);
  tree.haltTree();
  std::this_thread::sleep_for(350ms);
  EXPECT_EQ(tree.tickExactlyOnce(), NodeStatus::RUNNING);
  EXPECT_EQ(route->starts, 1);
  EXPECT_EQ(route->stops, 1);
}

}  // namespace
