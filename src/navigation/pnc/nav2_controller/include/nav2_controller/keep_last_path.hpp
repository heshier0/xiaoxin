#pragma once

#include <string>
#include <vector>
#include "behaviortree_cpp_v3/decorator_node.h"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "nav_msgs/msg/path.hpp"

namespace xiaoxin_navigation
{
class KeepLastPath : public BT::DecoratorNode
{
public:
  KeepLastPath(const std::string & name, const BT::NodeConfiguration & config)
  : BT::DecoratorNode(name, config) {}

  static BT::PortsList providedPorts()
  {
    return {BT::InputPort<nav_msgs::msg::Path>("candidate"),
      BT::OutputPort<nav_msgs::msg::Path>("path"),
      BT::InputPort<geometry_msgs::msg::PoseStamped>("goal"),
      BT::InputPort<std::vector<geometry_msgs::msg::PoseStamped>>("goals")};
  }

  void halt() override
  {
    failures_ = 0;
    path_ = nav_msgs::msg::Path();
    goals_.clear();
    BT::DecoratorNode::halt();
  }

private:
  BT::NodeStatus tick() override
  {
    std::vector<geometry_msgs::msg::PoseStamped> goals;
    geometry_msgs::msg::PoseStamped goal;
    if (getInput("goal", goal)) {
      goals.push_back(goal);
    } else {
      getInput("goals", goals);
    }
    // 目标改变后，旧目标的路径绝不能继续作为新目标的后备结果。
    if (goals != goals_) {
      resetChild();
      path_ = nav_msgs::msg::Path();
      failures_ = 0;
      goals_ = goals;
    }
    const auto status = child_node_->executeTick();
    if (status == BT::NodeStatus::RUNNING) {
      return status;
    }
    resetChild();
    nav_msgs::msg::Path candidate;
    if (status == BT::NodeStatus::SUCCESS &&
      getInput("candidate", candidate) && !candidate.poses.empty())
    {
      path_ = candidate;
      failures_ = 0;
    } else if (path_.poses.empty() || ++failures_ >= 3) {
      return BT::NodeStatus::FAILURE;
    }
    // 返回的旧路径还必须通过树中的 IsPathValid，才允许继续跟踪。
    setOutput("path", path_);
    return BT::NodeStatus::SUCCESS;
  }

  unsigned int failures_{0};
  nav_msgs::msg::Path path_;
  std::vector<geometry_msgs::msg::PoseStamped> goals_;
};
}  // namespace xiaoxin_navigation
