#include <chrono>
#include <memory>
#include <string>
#include <thread>

#include "gtest/gtest.h"
#include "nav2_controller/costmap_health_layer.hpp"
#include "pluginlib/class_loader.hpp"

class InputLayer : public nav2_costmap_2d::Layer
{
public:
  void onInitialize() override {enabled_ = true; current_ = true;}
  void reset() override {}
  bool isClearable() override {return false;}
  void updateBounds(double, double, double, double *, double *, double *, double *) override {}
  void updateCosts(nav2_costmap_2d::Costmap2D &, int, int, int, int) override {}
  void setCurrent(bool current) {current_ = current;}
};

TEST(CostmapHealthLayer, exported_plugin_is_loadable)
{
  pluginlib::ClassLoader<nav2_costmap_2d::Layer> loader(
    "nav2_costmap_2d", "nav2_costmap_2d::Layer");
  EXPECT_NE(loader.createSharedInstance("xiaoxin_navigation::CostmapHealthLayer"), nullptr);
}

TEST(CostmapHealthLayer, fresh_cycle_does_not_hide_stale_observations_or_transform)
{
  auto node = std::make_shared<nav2_util::LifecycleNode>("costmap_health_test");
  node->declare_parameter("robot_base_frame", "base_link");
  nav2_costmap_2d::LayeredCostmap parent("map", false, false);
  tf2_ros::Buffer buffer(node->get_clock());
  auto input = std::make_shared<InputLayer>();
  auto health = std::make_shared<xiaoxin_navigation::CostmapHealthLayer>();
  parent.addPlugin(input);
  parent.addPlugin(health);
  auto group = node->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
  input->initialize(&parent, "input", &buffer, node, group);
  health->initialize(&parent, "health", &buffer, node, group);
  health->activate();
  std::string received;
  auto subscriber = node->create_subscription<std_msgs::msg::String>(
    "navigation_data_health", 10,
    [&received](const std_msgs::msg::String & message) {received = message.data;});
  auto publish_until = [&](const std::string & expected) {
      received.clear();
      const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(3);
      do {
        health->reset();
        health->updateCosts(*parent.getCostmap(), 0, 0, 0, 0);
        rclcpp::spin_some(node->get_node_base_interface());
        if (received.find(expected) != std::string::npos) {return true;}
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
      } while (std::chrono::steady_clock::now() < deadline);
      return false;
    };
  input->setCurrent(false);
  ASSERT_TRUE(publish_until("\"costmap_current\":false"));
  input->setCurrent(true);
  ASSERT_TRUE(publish_until("\"tf_ready\":false"));
  geometry_msgs::msg::TransformStamped transform;
  transform.header.frame_id = "map";
  transform.child_frame_id = "base_link";
  transform.header.stamp = node->get_clock()->now();
  transform.transform.rotation.w = 1.0;
  ASSERT_TRUE(buffer.setTransform(transform, "test", false));
  ASSERT_TRUE(publish_until("\"tf_ready\":true"));
  EXPECT_NE(received.find("\"costmap_current\":true"), std::string::npos);
  health->deactivate();
}

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  testing::InitGoogleTest(&argc, argv);
  const int result = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return result;
}
