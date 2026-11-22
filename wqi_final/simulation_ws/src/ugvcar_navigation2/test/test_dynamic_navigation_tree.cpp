#include <cstdlib>
#include <fstream>
#include <memory>
#include <sstream>
#include <string>

#include "behaviortree_cpp_v3/bt_factory.h"
#include "gtest/gtest.h"
#include "nav_msgs/msg/path.hpp"

namespace
{
struct Scenario
{
  bool planner_ok{true}, follow_fails{false};
  int follows{0}, empty_follows{0}, empty_truncations{0};
};

// Keep the real Nav2 control nodes and our path-selection/guard nodes. Script
// only the ROS action/service boundaries so failure sequences need no DDS.
class BoundaryNode : public BT::SyncActionNode
{
public:
  BoundaryNode(const std::string & name, const BT::NodeConfiguration & config)
  : BT::SyncActionNode(name, config) {}
  static BT::PortsList providedPorts()
  {
    return {
      BT::BidirectionalPort<nav_msgs::msg::Path>("path"),
      BT::InputPort<nav_msgs::msg::Path>("input_path"),
      BT::OutputPort<nav_msgs::msg::Path>("output_path"),
      BT::InputPort<geometry_msgs::msg::PoseStamped>("goal"),
      BT::InputPort<std::string>("planner_id"), BT::InputPort<std::string>("controller_id"),
      BT::InputPort<std::string>("status_topic"), BT::InputPort<std::string>("service_name"),
      BT::InputPort<double>("seconds"), BT::InputPort<double>("wait_duration"),
      BT::InputPort<double>("distance_forward"), BT::InputPort<double>("distance_backward")};
  }
  BT::NodeStatus tick() override
  {
    auto state = config().blackboard->get<std::shared_ptr<Scenario>>("scenario");
    const auto & type = registrationName();
    if (type == "ComputePathToPose") {
      nav_msgs::msg::Path path;
      if (state->planner_ok) {
        auto goal = getInput<geometry_msgs::msg::PoseStamped>("goal").value();
        path.header = goal.header;
        path.poses.push_back(goal);
      }
      setOutput("path", path);  // Nav2 clears this output on action failure.
      return state->planner_ok ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
    }
    if (type == "TruncatePathLocal") {
      nav_msgs::msg::Path path;
      getInput("input_path", path);
      if (path.poses.empty()) {++state->empty_truncations;}
      setOutput("output_path", path);
      return path.poses.empty() ? BT::NodeStatus::FAILURE : BT::NodeStatus::SUCCESS;
    }
    if (type == "IsPathValid") {return BT::NodeStatus::FAILURE;}
    if (type == "GlobalUpdatedGoal" || type == "GoalUpdated" ||
      type == "DynamicObstacleChanged" || type == "PathExpiringTimer")
    {
      return BT::NodeStatus::FAILURE;
    }
    return BT::NodeStatus::SUCCESS;
  }
};

class FollowBoundary : public BT::StatefulActionNode
{
public:
  FollowBoundary(const std::string & name, const BT::NodeConfiguration & config)
  : BT::StatefulActionNode(name, config) {}
  static BT::PortsList providedPorts() {return BoundaryNode::providedPorts();}
  BT::NodeStatus onStart() override {return control();}
  BT::NodeStatus onRunning() override {return control();}
  void onHalted() override {}
  BT::NodeStatus control()
  {
    auto state = config().blackboard->get<std::shared_ptr<Scenario>>("scenario");
    ++state->follows;
    nav_msgs::msg::Path path;
    getInput("path", path);
    if (path.poses.empty()) {++state->empty_follows;}
    return state->follow_fails ? BT::NodeStatus::FAILURE : BT::NodeStatus::RUNNING;
  }
};

class DynamicTreeTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    factory.registerFromPlugin(BT_TEST_PLUGIN);
    for (const auto & lib :
      {"recovery_node", "pipeline_sequence", "rate_controller", "round_robin_node"})
    {
      factory.registerFromPlugin(std::string("libnav2_") + lib + "_bt_node.so");
    }
    // DynamicObstacleChanged comes from the production plugin but subscribes
    // to ROS. Replace only that sensor boundary in this deterministic test.
    factory.unregisterBuilder("DynamicObstacleChanged");
    for (const auto & name : {"ComputePathToPose", "TruncatePathLocal", "IsPathValid",
        "GlobalUpdatedGoal", "GoalUpdated", "DynamicObstacleChanged", "PathExpiringTimer",
        "ClearEntireCostmap", "Wait"})
    {
      factory.registerNodeType<BoundaryNode>(name);
    }
    factory.registerNodeType<FollowBoundary>("FollowPath");
    board = BT::Blackboard::create();
    state = std::make_shared<Scenario>();
    board->set("scenario", state);
    geometry_msgs::msg::PoseStamped goal;
    goal.header.frame_id = "map";
    goal.pose.position.x = 10;
    goal.pose.orientation.w = 1;
    board->set("goal", goal);
    const char * override_xml = std::getenv("WQI_NAV_BT_XML");
    std::ifstream file(override_xml ? override_xml : BT_TEST_XML);
    std::ostringstream text;
    text << file.rdbuf();
    xml = text.str();
    // Exercise scheduling and recovery without a wall-clock one-second wait.
    const auto rate = xml.find("hz=\"1.0\"");
    xml.replace(rate, std::string("hz=\"1.0\"").size(), "hz=\"1000000.0\"");
  }
  BT::BehaviorTreeFactory factory;
  BT::Blackboard::Ptr board;
  std::shared_ptr<Scenario> state;
  std::string xml;
};

TEST_F(DynamicTreeTest, FirstPlanFailureNeverSendsEmptyPathOrRequestsEmptyFrameTransform)
{
  state->planner_ok = false;
  auto tree = factory.createTreeFromText(xml, board);
  tree.tickRoot();
  EXPECT_EQ(state->follows, 0);
  EXPECT_EQ(state->empty_truncations, 0);
}

TEST_F(DynamicTreeTest, RecoveryPlanningFailurePreservesAcceptedPath)
{
  auto tree = factory.createTreeFromText(xml, board);
  tree.tickRoot();
  ASSERT_GT(state->follows, 0);
  ASSERT_FALSE(board->get<nav_msgs::msg::Path>("path").poses.empty());
  state->planner_ok = false;
  state->follow_fails = true;
  for (int i = 0; i < 10; ++i) {
    tree.tickRoot();
  }
  EXPECT_FALSE(board->get<nav_msgs::msg::Path>("path").poses.empty());
  EXPECT_EQ(state->empty_follows, 0);
  EXPECT_EQ(state->empty_truncations, 0);
}

TEST_F(DynamicTreeTest, PathFromPreviousDeliveryLegCannotBeUsedForBlockedNewGoal)
{
  nav_msgs::msg::Path previous;
  previous.header.frame_id = "map";
  previous.poses.push_back(geometry_msgs::msg::PoseStamped());
  board->set("path", previous);
  state->planner_ok = false;
  auto tree = factory.createTreeFromText(xml, board);
  tree.tickRoot();
  EXPECT_EQ(state->follows, 0);
}

TEST_F(DynamicTreeTest, FirstPathBecomesAvailableAfterTemporaryPlannerFailure)
{
  state->planner_ok = false;
  auto tree = factory.createTreeFromText(xml, board);
  tree.tickRoot();
  EXPECT_EQ(state->follows, 0);
  state->planner_ok = true;
  for (int i = 0; i < 5 && state->follows == 0; ++i) {
    tree.tickRoot();
  }
  EXPECT_GT(state->follows, 0);
  EXPECT_EQ(state->empty_follows, 0);
}
}  // namespace
