#ifndef NAV2_CONTROLLER__COSTMAP_HEALTH_LAYER_HPP_
#define NAV2_CONTROLLER__COSTMAP_HEALTH_LAYER_HPP_

#include <chrono>
#include <string>

#include "nav2_costmap_2d/layer.hpp"
#include "std_msgs/msg/string.hpp"

namespace xiaoxin_navigation
{
// 不修改栅格，只在地图真正完成一次更新时报告消费链状态。
class CostmapHealthLayer : public nav2_costmap_2d::Layer
{
public:
  void onInitialize() override;
  void activate() override;
  void deactivate() override;
  void reset() override;
  bool isClearable() override {return false;}
  void updateBounds(double, double, double, double *, double *, double *, double *) override {}
  void updateCosts(nav2_costmap_2d::Costmap2D &, int, int, int, int) override;

private:
  rclcpp_lifecycle::LifecyclePublisher<std_msgs::msg::String>::SharedPtr publisher_;
  rclcpp::Clock::SharedPtr clock_;
  std::string base_frame_;
  std::chrono::steady_clock::time_point last_publish_{};
};
}  // namespace xiaoxin_navigation
#endif  // NAV2_CONTROLLER__COSTMAP_HEALTH_LAYER_HPP_
