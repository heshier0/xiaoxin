#include "nav2_controller/costmap_health_layer.hpp"

#include <sstream>
#include <stdexcept>

#include "pluginlib/class_list_macros.hpp"

namespace xiaoxin_navigation
{
void CostmapHealthLayer::onInitialize()
{
  auto node = node_.lock();
  if (!node) {throw std::runtime_error("Costmap health node unavailable");}
  clock_ = node->get_clock();
  base_frame_ = node->get_parameter("robot_base_frame").as_string();
  publisher_ = node->create_publisher<std_msgs::msg::String>("navigation_data_health", 1);
  enabled_ = true;
  current_ = true;
}

void CostmapHealthLayer::activate() {publisher_->on_activate();}
void CostmapHealthLayer::deactivate() {publisher_->on_deactivate();}
void CostmapHealthLayer::reset() {last_publish_ = {};}

void CostmapHealthLayer::updateCosts(nav2_costmap_2d::Costmap2D &, int, int, int, int)
{
  const auto steady_now = std::chrono::steady_clock::now();
  if (!publisher_->is_activated() ||
    steady_now - last_publish_ < std::chrono::milliseconds(500))
  {
    return;
  }
  last_publish_ = steady_now;
  bool data_current = true;
  for (const auto & layer : *layered_costmap_->getPlugins()) {
    if (layer.get() != this && layer->isEnabled() && !layer->isCurrent()) {
      data_current = false;
    }
  }
  bool tf_ready = false;
  try {
    const auto transform = tf_->lookupTransform(
      layered_costmap_->getGlobalFrameID(), base_frame_, tf2::TimePointZero);
    const double age = (clock_->now() - rclcpp::Time(transform.header.stamp)).seconds();
    tf_ready = age >= -0.05 && age <= 0.5;
  } catch (const tf2::TransformException &) {
    // 无可用变换时报告不可用，不等待、不使用旧坐标替代。
  }
  std::ostringstream body;
  body.precision(16);
  body << "{\"stamp\":" << clock_->now().seconds()
       << ",\"costmap_current\":" << (data_current ? "true" : "false")
       << ",\"tf_ready\":" << (tf_ready ? "true" : "false") << "}";
  std_msgs::msg::String message;
  message.data = body.str();
  publisher_->publish(message);
}
}  // namespace xiaoxin_navigation

PLUGINLIB_EXPORT_CLASS(xiaoxin_navigation::CostmapHealthLayer, nav2_costmap_2d::Layer)
