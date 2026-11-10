#include <memory>
#include "gtest/gtest.h"
#include "behaviortree_cpp_v3/bt_factory.h"
#include "nav2_behavior_tree/plugins/control/pipeline_sequence.hpp"
#include "nav2_behavior_tree/plugins/decorator/rate_controller.hpp"
#include "nav2_controller/keep_last_path.hpp"

class FollowNode : public BT::StatefulActionNode
{
public:
  FollowNode(const std::string & name, const BT::NodeConfiguration & config, int & count)
  : BT::StatefulActionNode(name, config), count_(count) {}
  static BT::PortsList providedPorts() {return {};}
  BT::NodeStatus onStart() override {return onRunning();}
  BT::NodeStatus onRunning() override {++count_; return BT::NodeStatus::RUNNING;}
  void onHalted() override {}
private:
  int & count_;
};

TEST(KeepLastPath, keeps_path_across_pipeline_ticks_and_bounds_failures)
{
  BT::BehaviorTreeFactory factory;
  factory.registerNodeType<xiaoxin_navigation::KeepLastPath>("KeepLastPath");
  factory.registerNodeType<nav2_behavior_tree::PipelineSequence>("PipelineSequence");
  factory.registerNodeType<nav2_behavior_tree::RateController>("RateController");
  auto result = BT::NodeStatus::SUCCESS;
  bool valid = true;
  int followed = 0;
  factory.registerSimpleAction("Plan", [&result](BT::TreeNode &) {return result;});
  factory.registerSimpleCondition("Valid", [&valid](BT::TreeNode &) {
      return valid ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
    });
  factory.registerBuilder<FollowNode>("Follow",
    [&followed](const std::string & name, const BT::NodeConfiguration & config) {
      return std::make_unique<FollowNode>(name, config, followed);
    });
  const char * xml = R"(
    <root main_tree_to_execute="Main"><BehaviorTree ID="Main">
      <PipelineSequence>
        <RateController hz="1000000000">
          <Sequence>
            <KeepLastPath candidate="{candidate}" path="{path}" goal="{goal}">
              <Plan/>
            </KeepLastPath>
            <Valid/>
          </Sequence>
        </RateController>
        <Follow/>
      </PipelineSequence>
    </BehaviorTree></root>)";
  auto board = BT::Blackboard::create();
  nav_msgs::msg::Path candidate;
  candidate.poses.resize(2);
  board->set("candidate", candidate);
  board->set("goal", geometry_msgs::msg::PoseStamped());
  auto tree = factory.createTreeFromText(xml, board);
  EXPECT_EQ(tree.tickRoot(), BT::NodeStatus::RUNNING);
  result = BT::NodeStatus::FAILURE;
  EXPECT_EQ(tree.tickRoot(), BT::NodeStatus::RUNNING);
  EXPECT_EQ(tree.tickRoot(), BT::NodeStatus::RUNNING);
  EXPECT_EQ(followed, 3);
  EXPECT_EQ(tree.tickRoot(), BT::NodeStatus::FAILURE);

  tree.haltTree();
  // 新任务首次规划失败，不能从上一任务继承路径。
  EXPECT_EQ(tree.tickRoot(), BT::NodeStatus::FAILURE);
  result = BT::NodeStatus::SUCCESS;
  EXPECT_EQ(tree.tickRoot(), BT::NodeStatus::RUNNING);
  result = BT::NodeStatus::FAILURE;
  valid = false;
  EXPECT_EQ(tree.tickRoot(), BT::NodeStatus::FAILURE);
}

TEST(KeepLastPath, changed_goal_never_uses_previous_goal_path)
{
  BT::BehaviorTreeFactory factory;
  factory.registerNodeType<xiaoxin_navigation::KeepLastPath>("KeepLastPath");
  auto result = BT::NodeStatus::SUCCESS;
  factory.registerSimpleAction("Plan", [&result](BT::TreeNode &) {return result;});
  auto board = BT::Blackboard::create();
  nav_msgs::msg::Path path;
  path.poses.resize(1);
  geometry_msgs::msg::PoseStamped goal;
  board->set("candidate", path);
  board->set("goal", goal);
  auto tree = factory.createTreeFromText(R"(
    <root main_tree_to_execute="Main"><BehaviorTree ID="Main">
      <KeepLastPath candidate="{candidate}" path="{path}" goal="{goal}"><Plan/></KeepLastPath>
    </BehaviorTree></root>)", board);
  EXPECT_EQ(tree.tickRoot(), BT::NodeStatus::SUCCESS);
  goal.pose.position.x = 2.0;
  board->set("goal", goal);
  result = BT::NodeStatus::FAILURE;
  EXPECT_EQ(tree.tickRoot(), BT::NodeStatus::FAILURE);
}
