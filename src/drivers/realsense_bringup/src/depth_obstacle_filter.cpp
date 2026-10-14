// Copyright 2026 heshier
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <deque>
#include <functional>
#include <limits>
#include <memory>
#include <sstream>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "sensor_msgs/point_cloud2_iterator.hpp"
#include "std_msgs/msg/string.hpp"
#include "std_srvs/srv/empty.hpp"
#include "tf2/LinearMath/Matrix3x3.h"
#include "tf2/LinearMath/Quaternion.h"
#include "tf2/LinearMath/Vector3.h"
#include "tf2/exceptions.h"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"

namespace
{

struct Point
{
  float x;
  float y;
  float z;
};

struct VoxelKey
{
  int32_t x;
  int32_t y;
  int32_t z;

  bool operator==(const VoxelKey & other) const
  {
    return x == other.x && y == other.y && z == other.z;
  }
};

struct VoxelKeyHash
{
  std::size_t operator()(const VoxelKey & key) const
  {
    std::size_t seed = std::hash<int32_t>{}(key.x);
    seed ^= std::hash<int32_t>{}(key.y) + 0x9e3779b9U + (seed << 6U) + (seed >> 2U);
    seed ^= std::hash<int32_t>{}(key.z) + 0x9e3779b9U + (seed << 6U) + (seed >> 2U);
    return seed;
  }
};

struct PointCluster
{
  std::size_t raw_points{0};
  std::unordered_set<VoxelKey, VoxelKeyHash> voxels;
  std::vector<Point> points;
};

void append_optional_number(
  std::ostringstream & stream, const char * name, const double value)
{
  stream << ",\"" << name << "\":";
  if (std::isfinite(value)) {
    stream << value;
  } else {
    stream << "null";
  }
}

class DepthObstacleFilter : public rclcpp::Node
{
public:
  DepthObstacleFilter()
  : Node("depth_obstacle_filter"),
    tf_buffer_(get_clock()),
    tf_listener_(tf_buffer_)
  {
    input_topic_ = declare_parameter<std::string>("input_topic", "");
    input_topic_candidates_ = declare_parameter<std::vector<std::string>>(
      "input_topic_candidates",
      {"/camera_lower/camera_lower/depth/color/points",
        "/camera_lower/camera_lower/depth/points",
        "/camera_lower/camera_lower/points"});
    if (!input_topic_.empty()) {
      input_topic_candidates_ = {input_topic_};
    }
    output_topic_ = declare_parameter<std::string>("output_topic", "/depth_obstacles/points");
    target_frame_ = declare_parameter<std::string>("target_frame", "base_link");
    min_x_ = declare_parameter<double>("min_x", 0.5);
    max_x_ = declare_parameter<double>("max_x", 2.2);
    min_y_ = declare_parameter<double>("min_y", -1.0);
    max_y_ = declare_parameter<double>("max_y", 1.0);
    min_z_ = declare_parameter<double>("min_z", 0.15);
    max_z_ = declare_parameter<double>("max_z", 1.2);
    voxel_size_ = declare_parameter<double>("voxel_size", 0.05);
    max_rate_hz_ = declare_parameter<double>("max_rate_hz", 8.0);
    input_stride_ = declare_parameter<int>("input_stride", 4);
    max_input_points_per_frame_ = declare_parameter<int>(
      "max_input_points_per_frame", 25000);
    debug_log_period_sec_ = declare_parameter<double>("debug_log_period_sec", 5.0);
    status_publish_hz_ = declare_parameter<double>("status_publish_hz", 1.0);
    self_mask_max_x_ = declare_parameter<double>("self_mask_max_x", 0.5);
    self_mask_half_width_ = declare_parameter<double>("self_mask_half_width", 0.38);
    self_mask_max_z_ = declare_parameter<double>("self_mask_max_z", 0.4);
    cluster_leaf_ = declare_parameter<double>("cluster_leaf", 0.12);
    min_cluster_raw_points_ = declare_parameter<int>("min_cluster_raw_points", 30);
    min_cluster_voxels_ = declare_parameter<int>("min_cluster_voxels", 3);
    transform_timeout_ = declare_parameter<double>("transform_timeout", 0.1);
    auto_recovery_enabled_ = declare_parameter<bool>("auto_recovery.enabled", false);
    auto_recovery_reset_service_ = declare_parameter<std::string>(
      "auto_recovery.reset_service", "");
    auto_recovery_stale_input_sec_ = declare_parameter<double>(
      "auto_recovery.stale_input_sec", 3.0);
    auto_recovery_startup_grace_sec_ = declare_parameter<double>(
      "auto_recovery.startup_grace_sec", 15.0);
    auto_recovery_cooldown_sec_ = declare_parameter<double>(
      "auto_recovery.cooldown_sec", 30.0);
    auto_recovery_response_timeout_sec_ = declare_parameter<double>(
      "auto_recovery.response_timeout_sec", 5.0);
    auto_recovery_max_attempts_ = declare_parameter<int>(
      "auto_recovery.max_attempts", 2);
    auto_recovery_attempt_window_sec_ = declare_parameter<double>(
      "auto_recovery.attempt_window_sec", 300.0);
    source_rotation_auto_select_ = declare_parameter<bool>(
      "source_rotation_auto_select", true);
    source_rotation_auto_min_roi_points_ = declare_parameter<int>(
      "source_rotation_auto_min_roi_points", 20);
    const double source_rotation_correction_degrees = declare_parameter<double>(
      "source_rotation_correction_degrees", 0.0);
    const double source_rotation_correction_radians =
      source_rotation_correction_degrees * std::acos(-1.0) / 180.0;
    source_rotation_correction_cos_ = std::cos(source_rotation_correction_radians);
    source_rotation_correction_sin_ = std::sin(source_rotation_correction_radians);

    if (voxel_size_ <= 0.0 || cluster_leaf_ <= 0.0 || input_stride_ <= 0 ||
      max_input_points_per_frame_ <= 0 || debug_log_period_sec_ <= 0.0 ||
      status_publish_hz_ <= 0.0 ||
      min_cluster_raw_points_ <= 0 || min_cluster_voxels_ <= 0 ||
      source_rotation_auto_min_roi_points_ < 0)
    {
      throw std::invalid_argument("depth filter sampling and cluster parameters must be positive");
    }
    if (input_topic_candidates_.empty()) {
      throw std::invalid_argument("input_topic_candidates must not be empty");
    }
    if (auto_recovery_enabled_ &&
      (auto_recovery_reset_service_.empty() || auto_recovery_stale_input_sec_ <= 0.0 ||
      auto_recovery_startup_grace_sec_ < 0.0 || auto_recovery_cooldown_sec_ <= 0.0 ||
      auto_recovery_response_timeout_sec_ <= 0.0 || auto_recovery_max_attempts_ <= 0 ||
      auto_recovery_attempt_window_sec_ <= 0.0))
    {
      throw std::invalid_argument("depth auto recovery parameters are invalid");
    }

    publisher_ = create_publisher<sensor_msgs::msg::PointCloud2>(
      output_topic_, rclcpp::SensorDataQoS());
    status_publisher_ = create_publisher<std_msgs::msg::String>(
      "/depth_obstacle_filter/status", rclcpp::QoS(1).transient_local().reliable());
    if (auto_recovery_enabled_) {
      hw_reset_client_ = create_client<std_srvs::srv::Empty>(auto_recovery_reset_service_);
    }
    for (const auto & topic : input_topic_candidates_) {
      subscriptions_.push_back(
        create_subscription<sensor_msgs::msg::PointCloud2>(
          topic, rclcpp::SensorDataQoS(),
          [this, topic](sensor_msgs::msg::PointCloud2::SharedPtr msg) {
            filter(topic, msg);
          }));
      RCLCPP_INFO(get_logger(), "Listening for depth point cloud: %s", topic.c_str());
    }

    start_time_ = std::chrono::steady_clock::now();
    last_stats_time_ = start_time_;
    last_status_time_ = start_time_;
    status_input_msg_count_ = input_msg_count_;
    status_output_msg_count_ = output_msg_count_;
    status_tf_fail_count_ = tf_fail_count_;
    diagnostics_timer_ = create_wall_timer(
      std::chrono::duration_cast<std::chrono::milliseconds>(
        std::chrono::duration<double>(debug_log_period_sec_)),
      std::bind(&DepthObstacleFilter::report_stats_log, this));
    status_timer_ = create_wall_timer(
      std::chrono::duration_cast<std::chrono::milliseconds>(
        std::chrono::duration<double>(1.0 / status_publish_hz_)),
      std::bind(&DepthObstacleFilter::publish_status, this));
    RCLCPP_INFO(
      get_logger(),
      "Filtering depth points into %s in %s (source XY correction %.1f deg, auto_select=%s)",
      output_topic_.c_str(), target_frame_.c_str(), source_rotation_correction_degrees,
      source_rotation_auto_select_ ? "true" : "false");
    if (auto_recovery_enabled_) {
      RCLCPP_INFO(
        get_logger(),
        "Depth auto recovery enabled: reset_service=%s stale_input=%.1fs cooldown=%.1fs max_attempts=%d/%0.0fs",
        auto_recovery_reset_service_.c_str(), auto_recovery_stale_input_sec_,
        auto_recovery_cooldown_sec_, auto_recovery_max_attempts_,
        auto_recovery_attempt_window_sec_);
    }
  }

private:
  bool accept_topic(
    const std::string & topic, const std::chrono::steady_clock::time_point & now)
  {
    if (current_input_topic_.empty()) {
      current_input_topic_ = topic;
      RCLCPP_INFO(
        get_logger(), "DEPTH_FILTER_ACTIVE_INPUT topic=%s", topic.c_str());
      return true;
    }
    if (current_input_topic_ == topic) {
      return true;
    }

    const double active_age = std::chrono::duration<double>(now - last_message_time_).count();
    if (active_age <= 2.0) {
      return false;
    }

    RCLCPP_WARN(
      get_logger(), "Depth input switched from %s to %s after %.1fs without data",
      current_input_topic_.c_str(), topic.c_str(), active_age);
    current_input_topic_ = topic;
    rate_credit_ = 1.0;
    last_rate_input_time_ = {};
    RCLCPP_INFO(
      get_logger(), "DEPTH_FILTER_ACTIVE_INPUT topic=%s", topic.c_str());
    return true;
  }

  bool rate_limited(const std::chrono::steady_clock::time_point & now)
  {
    if (max_rate_hz_ <= 0.0) {
      return false;
    }

    if (last_rate_input_time_.time_since_epoch().count() != 0) {
      const double elapsed = std::chrono::duration<double>(now - last_rate_input_time_).count();
      rate_credit_ = std::min(2.0, rate_credit_ + elapsed * max_rate_hz_);
    }
    last_rate_input_time_ = now;

    if (rate_credit_ < 1.0) {
      return true;
    }
    rate_credit_ -= 1.0;
    return false;
  }

  void maybe_request_hw_reset(
    const std::chrono::steady_clock::time_point & now,
    const double input_age,
    const bool pipeline_ready)
  {
    if (!auto_recovery_enabled_) {
      return;
    }
    if (pipeline_ready) {
      has_seen_pipeline_ready_ = true;
      if (auto_recovery_in_flight_) {
        RCLCPP_INFO(get_logger(), "DEPTH_AUTO_RECOVERY_COMPLETE pipeline_ready=true");
      }
      auto_recovery_in_flight_ = false;
      auto_recovery_attempt_times_.clear();
      return;
    }
    if (!has_seen_pipeline_ready_ ||
      std::chrono::duration<double>(now - start_time_).count() < auto_recovery_startup_grace_sec_ ||
      input_age < auto_recovery_stale_input_sec_)
    {
      return;
    }

    if (auto_recovery_in_flight_) {
      if (std::chrono::duration<double>(now - auto_recovery_request_time_).count() >=
        auto_recovery_response_timeout_sec_)
      {
        auto_recovery_in_flight_ = false;
        RCLCPP_ERROR(
          get_logger(), "DEPTH_AUTO_RECOVERY_TIMEOUT service=%s",
          auto_recovery_reset_service_.c_str());
      }
      return;
    }

    if (auto_recovery_last_request_time_.time_since_epoch().count() != 0 &&
      std::chrono::duration<double>(now - auto_recovery_last_request_time_).count() <
      auto_recovery_cooldown_sec_)
    {
      return;
    }
    while (!auto_recovery_attempt_times_.empty() &&
      std::chrono::duration<double>(now - auto_recovery_attempt_times_.front()).count() >=
      auto_recovery_attempt_window_sec_)
    {
      auto_recovery_attempt_times_.pop_front();
    }
    if (static_cast<int>(auto_recovery_attempt_times_.size()) >= auto_recovery_max_attempts_) {
      RCLCPP_ERROR_THROTTLE(
        get_logger(), *get_clock(), 30000,
        "DEPTH_AUTO_RECOVERY_GIVE_UP attempts=%zu window=%.0fs; keep navigation locked",
        auto_recovery_attempt_times_.size(), auto_recovery_attempt_window_sec_);
      return;
    }
    if (!hw_reset_client_->service_is_ready()) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 5000,
        "DEPTH_AUTO_RECOVERY_WAITING service=%s unavailable",
        auto_recovery_reset_service_.c_str());
      return;
    }

    auto_recovery_in_flight_ = true;
    auto_recovery_request_time_ = now;
    auto_recovery_last_request_time_ = now;
    auto_recovery_attempt_times_.push_back(now);
    const auto attempt = auto_recovery_attempt_times_.size();
    RCLCPP_WARN(
      get_logger(),
      "DEPTH_AUTO_RECOVERY_HW_RESET attempt=%zu input_age=%.2fs service=%s",
      attempt, input_age, auto_recovery_reset_service_.c_str());
    hw_reset_client_->async_send_request(
      std::make_shared<std_srvs::srv::Empty::Request>(),
      [this, attempt](rclcpp::Client<std_srvs::srv::Empty>::SharedFuture future) {
        try {
          future.get();
          RCLCPP_INFO(get_logger(), "DEPTH_AUTO_RECOVERY_HW_RESET_ACCEPTED attempt=%zu", attempt);
        } catch (const std::exception & error) {
          RCLCPP_ERROR(
            get_logger(), "DEPTH_AUTO_RECOVERY_HW_RESET_FAILED attempt=%zu error=%s",
            attempt, error.what());
        }
        auto_recovery_in_flight_ = false;
      });
  }

  void report_stats_log()
  {
    const auto now = std::chrono::steady_clock::now();
    const double interval = std::chrono::duration<double>(now - last_stats_time_).count();
    const double input_age = std::chrono::duration<double>(
      now - (last_message_time_.time_since_epoch().count() == 0 ? start_time_ : last_message_time_)
    ).count();
    const double output_age = std::chrono::duration<double>(
      now - (last_output_time_.time_since_epoch().count() == 0 ? start_time_ : last_output_time_)
    ).count();
    const char * topic = current_input_topic_.empty() ?
      input_topic_candidates_.front().c_str() : current_input_topic_.c_str();
    const double input_hz = interval > 0.0 ?
      static_cast<double>(input_msg_count_ - previous_input_msg_count_) / interval : 0.0;
    const double output_hz = interval > 0.0 ?
      static_cast<double>(output_msg_count_ - previous_output_msg_count_) / interval : 0.0;

    for (std::size_t index = 0; index < input_topic_candidates_.size(); ++index) {
      const auto & candidate = input_topic_candidates_[index];
      const auto last_message = candidate_last_message_times_.find(candidate);
      if (last_message == candidate_last_message_times_.end()) {
        RCLCPP_DEBUG(
          get_logger(), "DEPTH_FILTER_CANDIDATES topic=%s publishers=%zu last_msg_age=inf",
          candidate.c_str(), subscriptions_[index]->get_publisher_count());
      } else {
        const double candidate_age = std::chrono::duration<double>(
          now - last_message->second).count();
        RCLCPP_DEBUG(
          get_logger(),
          "DEPTH_FILTER_CANDIDATES topic=%s publishers=%zu last_msg_age=%.2fs",
          candidate.c_str(), subscriptions_[index]->get_publisher_count(), candidate_age);
      }
    }

    if (input_msg_count_ == 0 || input_age > 2.5) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 60000,
        "DEPTH_FILTER_NO_INPUT_ALL candidates=%zu last_input_age=%.2fs",
        input_topic_candidates_.size(), input_age);
    } else if (output_age > 2.5) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 60000,
        "DEPTH_FILTER_NO_OUTPUT input_hz=%.1f last_output_age=%.2fs tf_fail=%lu invalid=%lu",
        input_hz, output_age, tf_fail_count_, invalid_cloud_count_);
    } else if (!last_geometry_ready_) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 60000,
        "DEPTH_FILTER_GEOMETRY_NOT_READY topic=%s input_points=%zu",
        topic, last_input_points_);
    }
    RCLCPP_DEBUG(
      get_logger(),
      "DEPTH_FILTER_STATS input_hz=%.1f output_hz=%.1f input_msg_count=%lu "
      "output_msg_count=%lu last_input_age=%.2fs last_output_age=%.2fs "
      "tf_fail=%lu invalid=%lu input_points=%zu filtered_points=%zu "
      "output_points=%zu front_corridor_points=%zu near_self_points=%zu "
      "ground_band_points=%zu rotation_mode=%s configured_roi=%zu identity_roi=%zu "
      "geometry_ready=%s closest=(%.2f,%.2f,%.2f) topic=%s",
      input_hz, output_hz, input_msg_count_, output_msg_count_, input_age, output_age,
      tf_fail_count_, invalid_cloud_count_, last_input_points_, last_filtered_points_,
      last_output_points_, last_front_corridor_points_, last_near_self_points_,
      last_ground_band_points_, selected_rotation_mode_.c_str(),
      last_configured_roi_candidates_, last_identity_roi_candidates_,
      last_geometry_ready_ ? "true" : "false",
      last_closest_x_, last_closest_y_, last_closest_z_, topic);

    previous_input_msg_count_ = input_msg_count_;
    previous_output_msg_count_ = output_msg_count_;
    previous_tf_fail_count_ = tf_fail_count_;
    last_stats_time_ = now;
  }

  void publish_status()
  {
    const auto now = std::chrono::steady_clock::now();
    const double interval = std::max(
      std::chrono::duration<double>(now - last_status_time_).count(), 0.001);
    const double input_age = std::chrono::duration<double>(
      now - (last_message_time_.time_since_epoch().count() == 0 ? start_time_ : last_message_time_)
    ).count();
    const double output_age = std::chrono::duration<double>(
      now - (last_output_time_.time_since_epoch().count() == 0 ? start_time_ : last_output_time_)
    ).count();
    const double input_hz = static_cast<double>(
      input_msg_count_ - status_input_msg_count_) / interval;
    const double output_hz = static_cast<double>(
      output_msg_count_ - status_output_msg_count_) / interval;
    const bool tf_ready = tf_fail_count_ == status_tf_fail_count_;
    const bool input_ready = input_age < 1.0 && input_hz >= 5.0;
    const bool output_ready = output_age < 1.0 && output_hz >= 3.0;
    const bool pipeline_ready = !current_input_topic_.empty() &&
      input_ready && output_ready && tf_ready && last_geometry_ready_;
    const bool obstacle_detected = last_output_points_ > 0;
    const bool front_obstacle_detected = last_front_corridor_points_ > 0;
    const bool clear_scene_ok = !front_obstacle_detected &&
      (!std::isfinite(last_closest_x_) || last_closest_x_ >= 0.8);
    const bool healthy = pipeline_ready;

    std::ostringstream status_json;
    status_json << std::boolalpha <<
      "{\"pipeline_ready\":" << pipeline_ready <<
      ",\"input_ready\":" << input_ready <<
      ",\"output_ready\":" << output_ready <<
      ",\"tf_ready\":" << tf_ready <<
      ",\"clear_scene_ok\":" << clear_scene_ok <<
      ",\"obstacle_detected\":" << obstacle_detected <<
      ",\"front_obstacle_detected\":" << front_obstacle_detected <<
      ",\"healthy\":" << healthy <<
      ",\"active_topic\":\"" << (current_input_topic_.empty() ? "" : current_input_topic_) <<
      "\",\"input_hz\":" << input_hz <<
      ",\"output_hz\":" << output_hz <<
      ",\"last_input_age\":" << input_age <<
      ",\"last_output_age\":" << output_age <<
      ",\"input_points\":" << last_input_points_ <<
      ",\"filtered_points\":" << last_filtered_points_ <<
      ",\"output_points\":" << last_output_points_ <<
      ",\"front_corridor_points\":" << last_front_corridor_points_ <<
      ",\"near_self_points\":" << last_near_self_points_ <<
      ",\"ground_band_points\":" << last_ground_band_points_ <<
      ",\"tf_fail_count\":" << tf_fail_count_ <<
      ",\"invalid_cloud_count\":" << invalid_cloud_count_;
    append_optional_number(status_json, "closest_x", last_closest_x_);
    append_optional_number(status_json, "closest_y", last_closest_y_);
    append_optional_number(status_json, "closest_z", last_closest_z_);
    append_optional_number(status_json, "min_x", last_min_x_);
    append_optional_number(status_json, "max_x", last_max_x_);
    append_optional_number(status_json, "min_y", last_min_y_);
    append_optional_number(status_json, "max_y", last_max_y_);
    append_optional_number(status_json, "min_z", last_min_z_);
    append_optional_number(status_json, "max_z", last_max_z_);
    status_json << "}";
    std_msgs::msg::String status;
    status.data = status_json.str();
    status_publisher_->publish(status);
    maybe_request_hw_reset(now, input_age, pipeline_ready);

    status_input_msg_count_ = input_msg_count_;
    status_output_msg_count_ = output_msg_count_;
    status_tf_fail_count_ = tf_fail_count_;
    last_status_time_ = now;
  }

  void filter(
    const std::string & topic, const sensor_msgs::msg::PointCloud2::SharedPtr msg)
  {
    const auto now = std::chrono::steady_clock::now();
    candidate_last_message_times_[topic] = now;
    if (!accept_topic(topic, now)) {
      return;
    }

    ++input_msg_count_;
    last_message_time_ = now;
    last_input_points_ = static_cast<std::size_t>(msg->width) * msg->height;
    if (rate_limited(now)) {
      return;
    }

    geometry_msgs::msg::TransformStamped transform;
    try {
      transform = tf_buffer_.lookupTransform(
        target_frame_, msg->header.frame_id, rclcpp::Time(msg->header.stamp),
        rclcpp::Duration::from_seconds(transform_timeout_));
    } catch (const tf2::TransformException & error) {
      ++tf_fail_count_;
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 2000,
        "DEPTH_FILTER_TF_FAIL target=%s source=%s error=%s",
        target_frame_.c_str(), msg->header.frame_id.c_str(), error.what());
      return;
    }

    const auto & rotation_msg = transform.transform.rotation;
    tf2::Quaternion quaternion(
      rotation_msg.x, rotation_msg.y, rotation_msg.z, rotation_msg.w);
    quaternion.normalize();
    const tf2::Matrix3x3 rotation(quaternion);
    const auto & translation_msg = transform.transform.translation;
    const tf2::Vector3 translation(
      translation_msg.x, translation_msg.y, translation_msg.z);

    std::unordered_map<VoxelKey, PointCluster, VoxelKeyHash> clusters;
    clusters.reserve(256);
    std::size_t filtered_points = 0;
    std::size_t ground_band_points = 0;
    std::size_t near_self_points = 0;
    std::size_t configured_roi_candidates = 0;
    std::size_t identity_roi_candidates = 0;
    std::size_t configured_geometry_candidates = 0;
    std::size_t identity_geometry_candidates = 0;
    std::size_t input_index = 0;
    int processed_points = 0;
    std::vector<Point> source_points;
    source_points.reserve(static_cast<std::size_t>(max_input_points_per_frame_));

    auto in_roi = [this](const tf2::Vector3 & point) {
        return point.x() >= min_x_ && point.x() <= max_x_ &&
          point.y() >= min_y_ && point.y() <= max_y_ &&
          point.z() >= min_z_ && point.z() <= max_z_;
      };
    // Broad geometry test: unlike the obstacle ROI, this remains true in a
    // clear scene and lets us diagnose a bad optical-frame orientation.
    auto geometrically_plausible = [](const tf2::Vector3 & point) {
        return point.x() >= 0.05 && point.x() <= 4.0 &&
          std::abs(point.y()) <= 3.0 && point.z() >= -0.6 && point.z() <= 2.5;
      };

    try {
      sensor_msgs::PointCloud2ConstIterator<float> x(*msg, "x");
      sensor_msgs::PointCloud2ConstIterator<float> y(*msg, "y");
      sensor_msgs::PointCloud2ConstIterator<float> z(*msg, "z");
      for (; x != x.end(); ++x, ++y, ++z) {
        if (input_index++ % static_cast<std::size_t>(input_stride_) != 0U) {
          continue;
        }
        if (processed_points++ >= max_input_points_per_frame_) {
          break;
        }
        if (!std::isfinite(*x) || !std::isfinite(*y) || !std::isfinite(*z)) {
          continue;
        }
        source_points.push_back(Point{*x, *y, *z});

        const double corrected_x =
          source_rotation_correction_cos_ * *x - source_rotation_correction_sin_ * *y;
        const double corrected_y =
          source_rotation_correction_sin_ * *x + source_rotation_correction_cos_ * *y;
        const tf2::Vector3 configured_point =
          rotation * tf2::Vector3(corrected_x, corrected_y, *z) + translation;
        const tf2::Vector3 identity_point =
          rotation * tf2::Vector3(*x, *y, *z) + translation;
        if (in_roi(configured_point)) {
          ++configured_roi_candidates;
        }
        if (in_roi(identity_point)) {
          ++identity_roi_candidates;
        }
        if (geometrically_plausible(configured_point)) {
          ++configured_geometry_candidates;
        }
        if (geometrically_plausible(identity_point)) {
          ++identity_geometry_candidates;
        }
      }
    } catch (const std::runtime_error & error) {
      ++invalid_cloud_count_;
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 2000, "DEPTH_FILTER_INVALID_CLOUD error=%s", error.what());
      return;
    }


    const bool identity_has_clear_advantage =
      source_rotation_auto_select_ &&
      identity_roi_candidates >= static_cast<std::size_t>(source_rotation_auto_min_roi_points_) &&
      identity_roi_candidates > configured_roi_candidates +
        static_cast<std::size_t>(source_rotation_auto_min_roi_points_);
    const bool configured_geometry_bad = configured_geometry_candidates < 20U;
    const bool identity_geometry_good = identity_geometry_candidates >= 20U;
    const bool use_identity_rotation =
      identity_has_clear_advantage ||
      (source_rotation_auto_select_ && configured_geometry_bad && identity_geometry_good);
    const char * selected_rotation_mode = use_identity_rotation ? "identity" : "configured";
    if (selected_rotation_mode_ != selected_rotation_mode) {
      RCLCPP_WARN(
        get_logger(),
        "DEPTH_FILTER_ROTATION_MODE selected=%s configured_roi=%zu identity_roi=%zu "
        "configured_geometry=%zu identity_geometry=%zu",
        selected_rotation_mode, configured_roi_candidates, identity_roi_candidates,
        configured_geometry_candidates, identity_geometry_candidates);
      selected_rotation_mode_ = selected_rotation_mode;
    }

    for (const auto & source : source_points) {
      double source_x = source.x;
      double source_y = source.y;
      if (!use_identity_rotation) {
        const double corrected_x =
          source_rotation_correction_cos_ * source.x - source_rotation_correction_sin_ * source.y;
        const double corrected_y =
          source_rotation_correction_sin_ * source.x + source_rotation_correction_cos_ * source.y;
        source_x = corrected_x;
        source_y = corrected_y;
      }
      const tf2::Vector3 point =
        rotation * tf2::Vector3(source_x, source_y, source.z) + translation;
      if (point.z() < min_z_) {
        ++ground_band_points;
        continue;
      }
      if (point.x() >= -0.1 && point.x() <= self_mask_max_x_ &&
        std::abs(point.y()) <= self_mask_half_width_ &&
        point.z() <= self_mask_max_z_)
      {
        ++near_self_points;
        continue;
      }
      if (!in_roi(point)) {
        continue;
      }
      ++filtered_points;

      const VoxelKey cluster_key{
        static_cast<int32_t>(std::floor(point.x() / cluster_leaf_)),
        static_cast<int32_t>(std::floor(point.y() / cluster_leaf_)),
        static_cast<int32_t>(std::floor(point.z() / cluster_leaf_))};
      auto & cluster = clusters[cluster_key];
      ++cluster.raw_points;
      const VoxelKey voxel_key{
        static_cast<int32_t>(std::floor(point.x() / voxel_size_)),
        static_cast<int32_t>(std::floor(point.y() / voxel_size_)),
        static_cast<int32_t>(std::floor(point.z() / voxel_size_))};
      if (cluster.voxels.insert(voxel_key).second) {
        cluster.points.push_back(
          Point{
            static_cast<float>(point.x()),
            static_cast<float>(point.y()),
            static_cast<float>(point.z())});
      }
    }

    last_configured_roi_candidates_ = configured_roi_candidates;
    last_identity_roi_candidates_ = identity_roi_candidates;
    last_configured_geometry_candidates_ = configured_geometry_candidates;
    last_identity_geometry_candidates_ = identity_geometry_candidates;
    last_geometry_ready_ = use_identity_rotation ? identity_geometry_good : !configured_geometry_bad;

    std::vector<Point> points;
    points.reserve(filtered_points / 8U);
    for (const auto & entry : clusters) {
      const auto & cluster = entry.second;
      if (cluster.raw_points < static_cast<std::size_t>(min_cluster_raw_points_) ||
        cluster.points.size() < static_cast<std::size_t>(min_cluster_voxels_))
      {
        continue;
      }
      points.insert(points.end(), cluster.points.begin(), cluster.points.end());
    }

    double closest_x = std::numeric_limits<double>::quiet_NaN();
    double closest_y = std::numeric_limits<double>::quiet_NaN();
    double closest_z = std::numeric_limits<double>::quiet_NaN();
    double output_min_x = std::numeric_limits<double>::quiet_NaN();
    double output_max_x = std::numeric_limits<double>::quiet_NaN();
    double output_min_y = std::numeric_limits<double>::quiet_NaN();
    double output_max_y = std::numeric_limits<double>::quiet_NaN();
    double output_min_z = std::numeric_limits<double>::quiet_NaN();
    double output_max_z = std::numeric_limits<double>::quiet_NaN();
    std::size_t front_corridor_points = 0;
    for (const auto & point : points) {
      const double point_x = point.x;
      const double point_y = point.y;
      const double point_z = point.z;
      if (!std::isfinite(closest_x) || point_x < closest_x) {
        closest_x = point_x;
        closest_y = point_y;
        closest_z = point_z;
      }
      output_min_x = std::isfinite(output_min_x) ? std::min(output_min_x, point_x) : point_x;
      output_max_x = std::isfinite(output_max_x) ? std::max(output_max_x, point_x) : point_x;
      output_min_y = std::isfinite(output_min_y) ? std::min(output_min_y, point_y) : point_y;
      output_max_y = std::isfinite(output_max_y) ? std::max(output_max_y, point_y) : point_y;
      output_min_z = std::isfinite(output_min_z) ? std::min(output_min_z, point_z) : point_z;
      output_max_z = std::isfinite(output_max_z) ? std::max(output_max_z, point_z) : point_z;
      if (point.x >= 0.4F && point.x <= 1.2F &&
        std::abs(point.y) <= 0.35F && point.z >= 0.08F && point.z <= 0.8F)
      {
        ++front_corridor_points;
      }
    }

    sensor_msgs::msg::PointCloud2 output;
    output.header.stamp = msg->header.stamp;
    output.header.frame_id = target_frame_;
    sensor_msgs::PointCloud2Modifier modifier(output);
    modifier.setPointCloud2FieldsByString(1, "xyz");
    modifier.resize(points.size());

    sensor_msgs::PointCloud2Iterator<float> out_x(output, "x");
    sensor_msgs::PointCloud2Iterator<float> out_y(output, "y");
    sensor_msgs::PointCloud2Iterator<float> out_z(output, "z");
    for (const auto & point : points) {
      *out_x = point.x;
      *out_y = point.y;
      *out_z = point.z;
      ++out_x;
      ++out_y;
      ++out_z;
    }
    output.is_dense = true;
    publisher_->publish(output);
    ++output_msg_count_;
    last_output_time_ = now;
    last_filtered_points_ = filtered_points;
    last_output_points_ = points.size();
    last_front_corridor_points_ = front_corridor_points;
    last_near_self_points_ = near_self_points;
    last_ground_band_points_ = ground_band_points;
    last_closest_x_ = closest_x;
    last_closest_y_ = closest_y;
    last_closest_z_ = closest_z;
    last_min_x_ = output_min_x;
    last_max_x_ = output_max_x;
    last_min_y_ = output_min_y;
    last_max_y_ = output_max_y;
    last_min_z_ = output_min_z;
    last_max_z_ = output_max_z;
  }

  std::string input_topic_;
  std::vector<std::string> input_topic_candidates_;
  std::unordered_map<std::string, std::chrono::steady_clock::time_point>
  candidate_last_message_times_;
  std::string current_input_topic_;
  std::string output_topic_;
  std::string target_frame_;
  double min_x_;
  double max_x_;
  double min_y_;
  double max_y_;
  double min_z_;
  double max_z_;
  double voxel_size_;
  double max_rate_hz_;
  int input_stride_;
  int max_input_points_per_frame_;
  double debug_log_period_sec_;
  double status_publish_hz_;
  double self_mask_max_x_;
  double self_mask_half_width_;
  double self_mask_max_z_;
  double cluster_leaf_;
  int min_cluster_raw_points_;
  int min_cluster_voxels_;
  double transform_timeout_;
  bool auto_recovery_enabled_;
  std::string auto_recovery_reset_service_;
  double auto_recovery_stale_input_sec_;
  double auto_recovery_startup_grace_sec_;
  double auto_recovery_cooldown_sec_;
  double auto_recovery_response_timeout_sec_;
  int auto_recovery_max_attempts_;
  double auto_recovery_attempt_window_sec_;
  bool source_rotation_auto_select_;
  int source_rotation_auto_min_roi_points_;
  double source_rotation_correction_cos_;
  double source_rotation_correction_sin_;
  std::string selected_rotation_mode_{"configured"};
  double rate_credit_{1.0};
  uint64_t input_msg_count_{0};
  uint64_t output_msg_count_{0};
  uint64_t previous_input_msg_count_{0};
  uint64_t previous_output_msg_count_{0};
  uint64_t previous_tf_fail_count_{0};
  uint64_t status_input_msg_count_{0};
  uint64_t status_output_msg_count_{0};
  uint64_t status_tf_fail_count_{0};
  uint64_t tf_fail_count_{0};
  uint64_t invalid_cloud_count_{0};
  std::size_t last_input_points_{0};
  std::size_t last_filtered_points_{0};
  std::size_t last_output_points_{0};
  std::size_t last_front_corridor_points_{0};
  std::size_t last_near_self_points_{0};
  std::size_t last_ground_band_points_{0};
  std::size_t last_configured_roi_candidates_{0};
  std::size_t last_identity_roi_candidates_{0};
  std::size_t last_configured_geometry_candidates_{0};
  std::size_t last_identity_geometry_candidates_{0};
  bool last_geometry_ready_{false};
  double last_closest_x_{std::numeric_limits<double>::quiet_NaN()};
  double last_closest_y_{std::numeric_limits<double>::quiet_NaN()};
  double last_closest_z_{std::numeric_limits<double>::quiet_NaN()};
  double last_min_x_{std::numeric_limits<double>::quiet_NaN()};
  double last_max_x_{std::numeric_limits<double>::quiet_NaN()};
  double last_min_y_{std::numeric_limits<double>::quiet_NaN()};
  double last_max_y_{std::numeric_limits<double>::quiet_NaN()};
  double last_min_z_{std::numeric_limits<double>::quiet_NaN()};
  double last_max_z_{std::numeric_limits<double>::quiet_NaN()};
  std::chrono::steady_clock::time_point start_time_;
  std::chrono::steady_clock::time_point last_stats_time_;
  std::chrono::steady_clock::time_point last_status_time_;
  std::chrono::steady_clock::time_point last_message_time_;
  std::chrono::steady_clock::time_point last_output_time_;
  std::chrono::steady_clock::time_point last_rate_input_time_;
  std::chrono::steady_clock::time_point auto_recovery_request_time_;
  std::chrono::steady_clock::time_point auto_recovery_last_request_time_;
  std::deque<std::chrono::steady_clock::time_point> auto_recovery_attempt_times_;
  bool has_seen_pipeline_ready_{false};
  bool auto_recovery_in_flight_{false};
  tf2_ros::Buffer tf_buffer_;
  tf2_ros::TransformListener tf_listener_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr publisher_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_publisher_;
  rclcpp::Client<std_srvs::srv::Empty>::SharedPtr hw_reset_client_;
  std::vector<rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr> subscriptions_;
  rclcpp::TimerBase::SharedPtr diagnostics_timer_;
  rclcpp::TimerBase::SharedPtr status_timer_;
};

}  // namespace

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<DepthObstacleFilter>());
  rclcpp::shutdown();
  return 0;
}
