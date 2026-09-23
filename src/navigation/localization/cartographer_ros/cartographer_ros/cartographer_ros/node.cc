/*
 * Copyright 2016 The Cartographer Authors
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *      http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 */

#include "cartographer_ros/node.h"

#include <chrono>
#include <limits>
#include <sstream>
#include <string>
#include <vector>

#include "Eigen/Core"
#include "cartographer/common/configuration_file_resolver.h"
#include "cartographer/common/lua_parameter_dictionary.h"
#include "cartographer/common/make_unique.h"
#include "cartographer/common/port.h"
#include "cartographer/common/time.h"
#include "cartographer/mapping/proto/submap_visualization.pb.h"
#include "cartographer/sensor/point_cloud.h"
#include "cartographer/transform/rigid_transform.h"
#include "cartographer/transform/transform.h"
#include "cartographer_ros/msg_conversion.h"
#include "cartographer_ros/sensor_bridge.h"
#include "cartographer_ros/tf_bridge.h"
#include "cartographer_ros/time_conversion.h"
#include "cartographer_ros_msgs/msg/status_code.hpp"
#include "cartographer_ros_msgs/msg/status_response.hpp"
#include "glog/logging.h"
#include "gflags/gflags.h"
#include <fstream>
#include <iomanip>
#include <filesystem>
#include <cmath>
#include <chrono>
#include <mutex>
#include <nav_msgs/msg/odometry.hpp>
#include "cartographer_ros/pbstream_to_ros_map.h"

#include <sensor_msgs/msg/point_cloud2.hpp>
#include <tf2_eigen/tf2_eigen.hpp>
#include "visualization_msgs/msg/marker_array.hpp"

// Declare the saved pose filename flag at file scope so it links to the
// DEFINE in `node_main.cc` (not inside an anonymous namespace).
DECLARE_string(saved_pose_filename);

namespace cartographer_ros {

namespace {

std::mutex g_sensor_time_mutex;
rclcpp::Time g_latest_sensor_message_time(
    std::numeric_limits<int64_t>::min(), RCL_ROS_TIME);

cartographer_ros_msgs::msg::SensorTopics DefaultSensorTopics() {
  cartographer_ros_msgs::msg::SensorTopics topics;
  topics.laser_scan_topic = kLaserScanTopic;
  topics.multi_echo_laser_scan_topic = kMultiEchoLaserScanTopic;
  topics.point_cloud2_topic = kPointCloud2Topic;
  topics.imu_topic = kImuTopic;
  topics.odometry_topic = kOdometryTopic;
  topics.nav_sat_fix_topic = kNavSatFixTopic;
  topics.landmark_topic = kLandmarkTopic;
  return topics;
}

// Subscribes to the 'topic' for 'trajectory_id' using the 'node_handle' and
// calls 'handler' on the 'node' to handle messages. Returns the subscriber.
template <typename MessageType>
::rclcpp::SubscriptionBase::SharedPtr SubscribeWithHandler(
    void (Cartographer::*handler)(int, const std::string&,
                          const typename MessageType::ConstSharedPtr),
    const int trajectory_id, const std::string& topic,
    ::rclcpp::Node::SharedPtr node_handle, Cartographer* const node) {
  auto last_message_time = std::make_shared<rclcpp::Time>(node_handle->now());
  {
    std::lock_guard<std::mutex> lock(g_sensor_time_mutex);
    if (g_latest_sensor_message_time > *last_message_time) {
      *last_message_time = g_latest_sensor_message_time;
    }
  }
  return node_handle->create_subscription<MessageType>(
      topic, rclcpp::SensorDataQoS(),
      [node, handler, trajectory_id, topic, last_message_time](const typename MessageType::ConstSharedPtr msg) {
        rclcpp::Time current_message_time = msg->header.stamp;
        if (current_message_time > *last_message_time) {
            (node->*handler)(trajectory_id, topic, msg);
            *last_message_time = current_message_time;
            std::lock_guard<std::mutex> lock(g_sensor_time_mutex);
            if (current_message_time > g_latest_sensor_message_time) {
              g_latest_sensor_message_time = current_message_time;
            }
        }
      });
}

// Interval between saves (seconds).
constexpr double kSavedPoseIntervalSec = 2.0;
constexpr double kTfPublishAheadSec = 0.0;

static std::chrono::steady_clock::time_point g_last_saved_time =
    std::chrono::steady_clock::now() - std::chrono::seconds(10);

// Write a small JSON file with the same fields used by the Python helper.
bool SavePoseJsonToFile(const std::string& path, const nav_msgs::msg::Odometry& odom) {
  try {
    if (path.empty()) return false;
    std::filesystem::path p(path);
    if (p.has_parent_path()) std::filesystem::create_directories(p.parent_path());
    std::ofstream ofs(path, std::ofstream::trunc);
    if (!ofs.good()) return false;
    ofs << std::fixed << std::setprecision(9);
    ofs << "{\n";
    ofs << "  \"frame_id\": \"" << odom.header.frame_id << "\",\n";
    ofs << "  \"x\": " << odom.pose.pose.position.x << ",\n";
    ofs << "  \"y\": " << odom.pose.pose.position.y << ",\n";
    ofs << "  \"z\": " << odom.pose.pose.position.z << ",\n";
    ofs << "  \"qx\": " << odom.pose.pose.orientation.x << ",\n";
    ofs << "  \"qy\": " << odom.pose.pose.orientation.y << ",\n";
    ofs << "  \"qz\": " << odom.pose.pose.orientation.z << ",\n";
    ofs << "  \"qw\": " << odom.pose.pose.orientation.w << ",\n";
    ofs << "  \"ts\": " << odom.header.stamp.sec << "\n";
    ofs << "}\n";
    ofs.close();

    // Also print x, y, yaw to the log so it's easy to inspect when saving.
    const double x = odom.pose.pose.position.x;
    const double y = odom.pose.pose.position.y;
    const double qx = odom.pose.pose.orientation.x;
    const double qy = odom.pose.pose.orientation.y;
    const double qz = odom.pose.pose.orientation.z;
    const double qw = odom.pose.pose.orientation.w;
    // Yaw (rotation about Z) from quaternion (x, y, z, w):
    // yaw = atan2(2*(w*z + x*y), 1 - 2*(y*y + z*z))
    const double yaw = std::atan2(2.0 * (qw * qz + qx * qy),
                                  1.0 - 2.0 * (qy * qy + qz * qz));
    LOG(INFO) << "Saved pose x=" << x << " y=" << y
              << " yaw=" << yaw;
    return true;
  } catch (...) {
    return false;
  }
}

// Save if enough time has passed since last save and a filename is configured.
void MaybeSavePose(const nav_msgs::msg::Odometry& odom) {
  if (FLAGS_saved_pose_filename.empty()) return;
  const auto now = std::chrono::steady_clock::now();
  const auto elapsed = std::chrono::duration_cast<std::chrono::duration<double>>(now - g_last_saved_time).count();
  if (elapsed < kSavedPoseIntervalSec) return;
  if (SavePoseJsonToFile(FLAGS_saved_pose_filename, odom)) {
    g_last_saved_time = now;
  } else {
    LOG(WARNING) << "Failed to save pose to " << FLAGS_saved_pose_filename;
  }
}

}  // namespace

namespace carto = ::cartographer;

using carto::transform::Rigid3d;

Cartographer::Cartographer(
  const NodeOptions& node_options,
  std::unique_ptr<cartographer::mapping::MapBuilderInterface> map_builder)
  : Node("cartographer_node"),
    node_options_(node_options)
{
  node_handle_ = std::shared_ptr<::rclcpp::Node>(this, [](::rclcpp::Node *) {});

  constexpr double kTfBufferCacheTimeInSeconds = 10.;
  tf_broadcaster_.reset(new tf2_ros::TransformBroadcaster(node_handle_));
  tf_buffer_.reset(new tf2_ros::Buffer(get_clock(), ::tf2::durationFromSec(kTfBufferCacheTimeInSeconds)));
  tf_listener_.reset(new tf2_ros::TransformListener(*tf_buffer_));

  map_builder_bridge_.reset(new cartographer_ros::MapBuilderBridge(node_options_, std::move(map_builder), tf_buffer_.get()));

  carto::common::MutexLocker lock(&mutex_);

  submap_list_publisher_ =
      this->create_publisher<::cartographer_ros_msgs::msg::SubmapList>(
          kSubmapListTopic, 10);
  trajectory_node_list_publisher_ =
      this->create_publisher<::visualization_msgs::msg::MarkerArray>(
          kTrajectoryNodeListTopic, 10);
  landmark_poses_list_publisher_ =
      this->create_publisher<::visualization_msgs::msg::MarkerArray>(
          kLandmarkPosesListTopic, 10);
  constraint_list_publisher_ =
      this->create_publisher<::visualization_msgs::msg::MarkerArray>(
          kConstraintListTopic, 10);
  scan_matched_point_cloud_publisher_ =
      this->create_publisher<sensor_msgs::msg::PointCloud2>(
        kScanMatchedPointCloudTopic, 10);
  // Publisher for directly publishing the SLAM pose. Do not publish this on
  // "odom": launch remaps use that name for the odometry input, and publishing
  // map-frame poses there pollutes the EKF/Nav2 odometry stream.
  odom_publisher_ = this->create_publisher<nav_msgs::msg::Odometry>(
      "cartographer_pose", 10);
  local_slam_pose_publisher_ = this->create_publisher<nav_msgs::msg::Odometry>(
      "cartographer/local_slam_pose", 20);
  map_to_published_pose_publisher_ =
      this->create_publisher<nav_msgs::msg::Odometry>(
          "cartographer/map_to_published_pose", 20);
  relocalization_status_publisher_ =
      this->create_publisher<std_msgs::msg::String>(
          "/cartographer/relocalization_status", 10);
  map_builder_bridge_->SetInitialRelocalizationCallback(
      [this](const carto::mapping::PoseGraphInterface::
                 InitialRelocalizationResult& result) {
        std::uint64_t request_id = 0;
        {
          carto::common::MutexLocker lock(&relocalization_status_mutex_);
          const auto request =
              relocalization_request_ids_.find(result.trajectory_id);
          if (request != relocalization_request_ids_.end()) {
            request_id = request->second;
            relocalization_request_ids_.erase(request);
          }
        }
        const auto requested = carto::transform::Project2D(result.requested_pose);
        const auto matched = carto::transform::Project2D(result.matched_pose);
        const char* reason = result.accepted
                                 ? "accepted"
                                 : (result.matched ? "safety_gate" : "no_match");
        std::ostringstream stream;
        stream << std::setprecision(9) << std::boolalpha
               << "{\"phase\":\"result\""
               << ",\"trajectory_id\":" << result.trajectory_id
               << ",\"request_id\":" << request_id
               << ",\"matched\":" << result.matched
               << ",\"accepted\":" << result.accepted
               << ",\"reason\":\"" << reason << "\""
               << ",\"score\":" << result.score
               << ",\"origin_score\":" << result.origin_score
               << ",\"correction_distance\":"
               << result.correction_distance
               << ",\"correction_yaw\":" << result.correction_yaw
               << ",\"requested_pose\":{\"x\":"
               << requested.translation().x() << ",\"y\":"
               << requested.translation().y() << ",\"yaw\":"
               << requested.rotation().angle() << "}"
               << ",\"matched_pose\":{\"x\":"
               << matched.translation().x() << ",\"y\":"
               << matched.translation().y() << ",\"yaw\":"
               << matched.rotation().angle() << "}}";
        std_msgs::msg::String message;
        message.data = stream.str();
        relocalization_status_publisher_->publish(message);
      });

  auto submap_query_callback =
    [this](const std::shared_ptr<rmw_request_id_t> request_header,
      const std::shared_ptr<cartographer_ros_msgs::srv::SubmapQuery::Request> request,
      std::shared_ptr<cartographer_ros_msgs::srv::SubmapQuery::Response> response) -> void
    {
      HandleSubmapQuery(request_header, request, response);
    };

  submap_query_server_ = create_service<cartographer_ros_msgs::srv::SubmapQuery>(
      kSubmapQueryServiceName, submap_query_callback);

  auto start_trajectory_callback =
    [this](const std::shared_ptr<rmw_request_id_t> request_header,
      const std::shared_ptr<cartographer_ros_msgs::srv::StartTrajectory::Request> request,
      std::shared_ptr<cartographer_ros_msgs::srv::StartTrajectory::Response> response) -> void
    {
      HandleStartTrajectory(request_header, request, response);
    };

  start_trajectory_server_ = create_service<cartographer_ros_msgs::srv::StartTrajectory>(
      kStartTrajectoryServiceName, start_trajectory_callback);

  auto finish_trajectory_callback =
    [this](const std::shared_ptr<rmw_request_id_t> request_header,
      const std::shared_ptr<cartographer_ros_msgs::srv::FinishTrajectory::Request> request,
      std::shared_ptr<cartographer_ros_msgs::srv::FinishTrajectory::Response> response) -> void
    {
      HandleFinishTrajectory(request_header, request, response);
    };

  finish_trajectory_server_ = create_service<cartographer_ros_msgs::srv::FinishTrajectory>(
      kFinishTrajectoryServiceName, finish_trajectory_callback);

  auto write_state_callback =
    [this](const std::shared_ptr<rmw_request_id_t> request_header,
      const std::shared_ptr<cartographer_ros_msgs::srv::WriteState::Request> request,
      std::shared_ptr<cartographer_ros_msgs::srv::WriteState::Response> response) -> void
    {
      HandleWriteState(request_header, request, response);
    };

  write_state_server_ = create_service<cartographer_ros_msgs::srv::WriteState>(
      kWriteStateServiceName, write_state_callback);

  submap_list_timer_ = this->create_wall_timer(
    std::chrono::milliseconds(int(node_options_.submap_publish_period_sec * 1000)),
    [this]() {
      PublishSubmapList();
    });

  trajectory_states_timer_ = this->create_wall_timer(
    std::chrono::milliseconds(int(node_options_.pose_publish_period_sec * 1000)),
    [this]() {
      PublishTrajectoryStates();
    });

  trajectory_node_list_timer_ = this->create_wall_timer(
    std::chrono::milliseconds(int(node_options_.trajectory_publish_period_sec * 1000)),
    [this]() {
      PublishTrajectoryNodeList();
    });

  landmark_pose_list_timer_ = this->create_wall_timer(
    std::chrono::milliseconds(int(node_options_.trajectory_publish_period_sec * 1000)),
    [this]() {
      PublishLandmarkPosesList();
    });

  constrain_list_timer_ = this->create_wall_timer(
    std::chrono::milliseconds(int(kConstraintPublishPeriodSec * 1000)),
    [this]() {
      PublishConstraintList();
    });
}

Cartographer::~Cartographer() { FinishAllTrajectories(); }

::rclcpp::Node::SharedPtr Cartographer::node_handle() { return node_handle_; }

void Cartographer::HandleSubmapQuery(
    const std::shared_ptr<rmw_request_id_t> request_header,
    const std::shared_ptr<::cartographer_ros_msgs::srv::SubmapQuery::Request> request,
    std::shared_ptr<::cartographer_ros_msgs::srv::SubmapQuery::Response> response) {

  (void)request_header;
  carto::common::MutexLocker lock(&mutex_);
  map_builder_bridge_->HandleSubmapQuery(request, response);
}

void Cartographer::PublishSubmapList() {
  carto::common::MutexLocker lock(&mutex_);
  submap_list_publisher_->publish(map_builder_bridge_->GetSubmapList(this->now()));
}

void Cartographer::AddExtrapolator(const int trajectory_id,
                           const TrajectoryOptions& options) {
  constexpr double kExtrapolationEstimationTimeSec = 0.001;  // 1 ms
  CHECK(extrapolators_.count(trajectory_id) == 0);
  const double gravity_time_constant =
      node_options_.map_builder_options.use_trajectory_builder_3d()
          ? options.trajectory_builder_options.trajectory_builder_3d_options()
                .imu_gravity_time_constant()
          : options.trajectory_builder_options.trajectory_builder_2d_options()
                .imu_gravity_time_constant();
  extrapolators_.emplace(
      std::piecewise_construct, std::forward_as_tuple(trajectory_id),
      std::forward_as_tuple(
          ::cartographer::common::FromSeconds(kExtrapolationEstimationTimeSec),
          gravity_time_constant));
}

void Cartographer::AddSensorSamplers(const int trajectory_id,
                             const TrajectoryOptions& options) {
  CHECK(sensor_samplers_.count(trajectory_id) == 0);
  sensor_samplers_.emplace(
      std::piecewise_construct, std::forward_as_tuple(trajectory_id),
      std::forward_as_tuple(
          options.rangefinder_sampling_ratio, options.odometry_sampling_ratio,
          options.fixed_frame_pose_sampling_ratio, options.imu_sampling_ratio,
          options.landmarks_sampling_ratio));
}

void Cartographer::PublishTrajectoryStates() {
  carto::common::MutexLocker lock(&mutex_);
  for (const auto& entry : map_builder_bridge_->GetTrajectoryStates()) {
    const auto& trajectory_state = entry.second;

    auto& extrapolator = extrapolators_.at(entry.first);
    // We only publish a point cloud if it has changed. It is not needed at high
    // frequency, and republishing it would be computationally wasteful.
    if (trajectory_state.local_slam_data->time !=
        extrapolator.GetLastPoseTime()) {
      if (this->count_subscribers(kScanMatchedPointCloudTopic) > 0) {
        // TODO(gaschler): Consider using other message without time
        // information.
        carto::sensor::TimedPointCloud point_cloud;
        point_cloud.reserve(trajectory_state.local_slam_data
                                ->range_data_in_local.returns.size());
        for (const Eigen::Vector3f &point :
              trajectory_state.local_slam_data->range_data_in_local.returns) {
          Eigen::Vector4f point_time;
          point_time << point, 0.f;
          point_cloud.push_back(point_time);
        }
        scan_matched_point_cloud_publisher_->publish(ToPointCloud2Message(
            carto::common::ToUniversal(trajectory_state.local_slam_data->time),
            node_options_.map_frame,
            carto::sensor::TransformTimedPointCloud(
                point_cloud, trajectory_state.local_to_map.cast<float>())));
      }
      // Publish the raw local-SLAM pose before pose-graph/global-map
      // correction.  This is diagnostic data only.  The trajectory id is
      // encoded in frame_id so consumers can reset their baselines when a
      // relocalization starts a new trajectory.
      if (local_slam_pose_publisher_ != nullptr) {
        nav_msgs::msg::Odometry local_pose_msg;
        local_pose_msg.header.stamp =
            ToRos(trajectory_state.local_slam_data->time);
        local_pose_msg.header.frame_id =
            "cartographer_local_" + std::to_string(entry.first);
        local_pose_msg.child_frame_id =
            trajectory_state.trajectory_options.tracking_frame;
        local_pose_msg.pose.pose = ToGeometryMsgPose(
            trajectory_state.local_slam_data->local_pose);
        local_slam_pose_publisher_->publish(local_pose_msg);
      }
      extrapolator.AddPose(trajectory_state.local_slam_data->time,
                           trajectory_state.local_slam_data->local_pose);
    }

    geometry_msgs::msg::TransformStamped stamped_transform;
    // If we do not publish a new point cloud, we still allow time of the
    // published poses to advance. If we already know a newer pose, we use its
    // time instead. Since tf knows how to interpolate, providing newer
    // information is better.
    const ::cartographer::common::Time ros_now = FromRos(this->now());
    const ::cartographer::common::Time last_pose_time =
        extrapolator.GetLastPoseTime();
    const double pose_age =
        carto::common::ToSeconds(ros_now - last_pose_time);
    const bool pose_is_stale = pose_age > 0.5;
    const ::cartographer::common::Time extrapolation_time =
        std::max(ros_now, extrapolator.GetLastExtrapolatedTime());
    const ::cartographer::common::Time publish_time =
        pose_is_stale ? ros_now : extrapolation_time;
    if (pose_is_stale) {
      LOG_EVERY_N(WARNING, 50)
          << "Trajectory state publish is reusing the latest observed pose "
             "because SLAM pose is stale by "
          << pose_age << " seconds.";
    }
    const ::cartographer::common::Time tf_stamp =
        pose_is_stale ? ros_now
                      : extrapolation_time +
                            carto::common::FromSeconds(kTfPublishAheadSec);
    stamped_transform.header.stamp = ToRos(tf_stamp);

    const Rigid3d tracking_to_local = [&] {
      if (pose_is_stale) {
        if (trajectory_state.trajectory_options.publish_frame_projected_to_2d) {
          return carto::transform::Embed3D(carto::transform::Project2D(
              trajectory_state.local_slam_data->local_pose));
        }
        return trajectory_state.local_slam_data->local_pose;
      }
      if (trajectory_state.trajectory_options.publish_frame_projected_to_2d) {
        return carto::transform::Embed3D(
            carto::transform::Project2D(
                extrapolator.ExtrapolatePose(extrapolation_time)));
      }
      return extrapolator.ExtrapolatePose(extrapolation_time);
    }();

    const Rigid3d tracking_to_map =
        trajectory_state.local_to_map * tracking_to_local;

    // Publish the true map->published_frame transform separately for drift
    // diagnostics.  With the xiaoxin external-odometry localization config
    // published_frame is "odom", so this is the map->odom correction.
    if (map_to_published_pose_publisher_ != nullptr &&
        trajectory_state.published_to_tracking != nullptr) {
      nav_msgs::msg::Odometry map_to_published_msg;
      map_to_published_msg.header.stamp = ToRos(publish_time);
      map_to_published_msg.header.frame_id = node_options_.map_frame;
      map_to_published_msg.child_frame_id =
          trajectory_state.trajectory_options.published_frame;
      map_to_published_msg.pose.pose = ToGeometryMsgPose(
          tracking_to_map * (*trajectory_state.published_to_tracking));
      map_to_published_pose_publisher_->publish(map_to_published_msg);
    }

    // Publish Odometry message derived from the current SLAM pose (tracking_to_map).
    // This publishes a simple odometry message with pose in the map frame and
    // child frame equal to the published_frame configured for the trajectory.
    {
      nav_msgs::msg::Odometry odom_msg;
      odom_msg.header.stamp = ToRos(publish_time);
      odom_msg.header.frame_id = node_options_.map_frame;
      odom_msg.child_frame_id = trajectory_state.trajectory_options.published_frame;
      odom_msg.pose.pose = ToGeometryMsgPose(tracking_to_map);
      // Leave covariances and twist empty/default; users can extend if needed.
      if (odom_publisher_ != nullptr) {
        odom_publisher_->publish(odom_msg);
        // Also attempt to save the latest localization pose to disk periodically.
        MaybeSavePose(odom_msg);
      }
    }

    if (trajectory_state.published_to_tracking != nullptr) {
      if (trajectory_state.trajectory_options.provide_odom_frame) {
        std::vector<geometry_msgs::msg::TransformStamped> stamped_transforms;

        stamped_transform.header.frame_id = node_options_.map_frame;
        stamped_transform.child_frame_id =
            trajectory_state.trajectory_options.odom_frame;
        stamped_transform.transform =
            ToGeometryMsgTransform(trajectory_state.local_to_map);
        stamped_transforms.push_back(stamped_transform);

        stamped_transform.header.frame_id =
            trajectory_state.trajectory_options.odom_frame;
        stamped_transform.child_frame_id =
            trajectory_state.trajectory_options.published_frame;
        stamped_transform.transform = ToGeometryMsgTransform(
            tracking_to_local * (*trajectory_state.published_to_tracking));
        stamped_transforms.push_back(stamped_transform);

        tf_broadcaster_->sendTransform(stamped_transforms);
      } else {
        stamped_transform.header.frame_id = node_options_.map_frame;
        stamped_transform.child_frame_id =
            trajectory_state.trajectory_options.published_frame;
        stamped_transform.transform = ToGeometryMsgTransform(
            tracking_to_map * (*trajectory_state.published_to_tracking));
        tf_broadcaster_->sendTransform(stamped_transform);
      }
    }
  }
}

void Cartographer::PublishTrajectoryNodeList() {
  if (this->count_subscribers(kTrajectoryNodeListTopic) > 0) {
    carto::common::MutexLocker lock(&mutex_);
    trajectory_node_list_publisher_->publish(
        map_builder_bridge_->GetTrajectoryNodeList(this->now()));
  }
}

void Cartographer::PublishLandmarkPosesList() {
  if (this->count_subscribers(kLandmarkPosesListTopic) > 0) {
    carto::common::MutexLocker lock(&mutex_);
    constraint_list_publisher_->publish(map_builder_bridge_->GetLandmarkPosesList(this->now()));
  }
}

void Cartographer::PublishConstraintList() {
  if (this->count_subscribers(kConstraintListTopic) > 0) {
    carto::common::MutexLocker lock(&mutex_);
    constraint_list_publisher_->publish(map_builder_bridge_->GetConstraintList(this->now()));
  }
}

std::set<cartographer::mapping::TrajectoryBuilderInterface::SensorId>
Cartographer::ComputeExpectedSensorIds(
    const TrajectoryOptions& options,
    const cartographer_ros_msgs::msg::SensorTopics& topics) const {
  using SensorId = cartographer::mapping::TrajectoryBuilderInterface::SensorId;
  using SensorType = SensorId::SensorType;
  std::set<SensorId> expected_topics;
  // Subscribe to all laser scan, multi echo laser scan, and point cloud topics.
  for (const std::string& topic : ComputeRepeatedTopicNames(
           topics.laser_scan_topic, options.num_laser_scans)) {
    expected_topics.insert(SensorId{SensorType::RANGE, topic});
  }
  for (const std::string& topic :
       ComputeRepeatedTopicNames(topics.multi_echo_laser_scan_topic,
                                 options.num_multi_echo_laser_scans)) {
    expected_topics.insert(SensorId{SensorType::RANGE, topic});
  }
  for (const std::string& topic : ComputeRepeatedTopicNames(
           topics.point_cloud2_topic, options.num_point_clouds)) {
    expected_topics.insert(SensorId{SensorType::RANGE, topic});
  }
  // For 2D SLAM, subscribe to the IMU if we expect it. For 3D SLAM, the IMU is
  // required.
  if (node_options_.map_builder_options.use_trajectory_builder_3d() ||
      (node_options_.map_builder_options.use_trajectory_builder_2d() &&
       options.trajectory_builder_options.trajectory_builder_2d_options()
           .use_imu_data())) {
    expected_topics.insert(SensorId{SensorType::IMU, topics.imu_topic});
  }
  // Odometry is optional.
  if (options.use_odometry) {
    expected_topics.insert(
        SensorId{SensorType::ODOMETRY, topics.odometry_topic});
  }
  // NavSatFix is optional.
  if (options.use_nav_sat) {
    expected_topics.insert(
        SensorId{SensorType::FIXED_FRAME_POSE, topics.nav_sat_fix_topic});
  }
  // Landmark is optional.
  if (options.use_landmarks) {
    expected_topics.insert(SensorId{SensorType::LANDMARK, kLandmarkTopic});
  }
  return expected_topics;
}

int Cartographer::AddTrajectory(const TrajectoryOptions& options,
                        const cartographer_ros_msgs::msg::SensorTopics& topics,
                        const bool global_search) {
  const std::set<cartographer::mapping::TrajectoryBuilderInterface::SensorId>
      expected_sensor_ids = ComputeExpectedSensorIds(options, topics);
  const int trajectory_id =
      map_builder_bridge_->AddTrajectory(expected_sensor_ids, options);
  if (global_search) {
    map_builder_bridge_->SetInitialRelocalizationGlobalSearch(trajectory_id);
  }
  AddExtrapolator(trajectory_id, options);
  AddSensorSamplers(trajectory_id, options);
  LaunchSubscribers(options, topics, trajectory_id);
  is_active_trajectory_[trajectory_id] = true;
  for (const auto& sensor_id : expected_sensor_ids) {
    subscribed_topics_.insert(sensor_id.id);
  }
  return trajectory_id;
}

void Cartographer::LaunchSubscribers(const TrajectoryOptions& options,
                             const cartographer_ros_msgs::msg::SensorTopics& topics,
                             const int trajectory_id) {
  for (const std::string& topic : ComputeRepeatedTopicNames(
           topics.laser_scan_topic, options.num_laser_scans)) {
    subscribers_[trajectory_id].push_back(
        {SubscribeWithHandler<sensor_msgs::msg::LaserScan>(
             &Cartographer::HandleLaserScanMessage, trajectory_id, topic, node_handle_,
             this),
         topic});
  }

  for (const std::string& topic :
       ComputeRepeatedTopicNames(topics.multi_echo_laser_scan_topic,
                                 options.num_multi_echo_laser_scans)) {
    subscribers_[trajectory_id].push_back(
        {SubscribeWithHandler<sensor_msgs::msg::MultiEchoLaserScan>(
             &Cartographer::HandleMultiEchoLaserScanMessage, trajectory_id, topic,
             node_handle_, this),
         topic});
  }

  for (const std::string& topic : ComputeRepeatedTopicNames(
           topics.point_cloud2_topic, options.num_point_clouds)) {
    subscribers_[trajectory_id].push_back(
        {SubscribeWithHandler<sensor_msgs::msg::PointCloud2>(
             &Cartographer::HandlePointCloud2Message, trajectory_id, topic,
             node_handle_, this),
         topic});
  }

  // For 2D SLAM, subscribe to the IMU if we expect it. For 3D SLAM, the IMU is
  // required.
  if (node_options_.map_builder_options.use_trajectory_builder_3d() ||
      (node_options_.map_builder_options.use_trajectory_builder_2d() &&
       options.trajectory_builder_options.trajectory_builder_2d_options()
           .use_imu_data())) {
    std::string topic = topics.imu_topic;
    subscribers_[trajectory_id].push_back(
        {SubscribeWithHandler<sensor_msgs::msg::Imu>(&Cartographer::HandleImuMessage,
                                                     trajectory_id, topic,
                                                     node_handle_, this),
         topic});
  }

  if (options.use_odometry) {
    std::string topic = topics.odometry_topic;
    subscribers_[trajectory_id].push_back(
        {SubscribeWithHandler<nav_msgs::msg::Odometry>(&Cartographer::HandleOdometryMessage,
                                                       trajectory_id, topic,
                                                       node_handle_, this),
         topic});
  }

  if (options.use_nav_sat) {
    std::string topic = topics.nav_sat_fix_topic;
    subscribers_[trajectory_id].push_back(
        {SubscribeWithHandler<sensor_msgs::msg::NavSatFix>(&Cartographer::HandleNavSatFixMessage,
                                                       trajectory_id, topic,
                                                       node_handle_, this),
         topic});
  }

  if (options.use_landmarks) {
    std::string topic = topics.landmark_topic;
    subscribers_[trajectory_id].push_back(
        {SubscribeWithHandler<cartographer_ros_msgs::msg::LandmarkList>(&Cartographer::HandleLandmarkMessage,
                                                       trajectory_id, topic,
                                                       node_handle_, this),
         topic});
  }
}

bool Cartographer::ValidateTrajectoryOptions(const TrajectoryOptions& options) {
  if (node_options_.map_builder_options.use_trajectory_builder_2d()) {
    return options.trajectory_builder_options
        .has_trajectory_builder_2d_options();
  }
  if (node_options_.map_builder_options.use_trajectory_builder_3d()) {
    return options.trajectory_builder_options
        .has_trajectory_builder_3d_options();
  }
  return false;
}

bool Cartographer::ValidateTopicNames(
    const ::cartographer_ros_msgs::msg::SensorTopics& topics,
    const TrajectoryOptions& options) {
  for (const auto& sensor_id : ComputeExpectedSensorIds(options, topics)) {
    const std::string& topic = sensor_id.id;
    if (subscribed_topics_.count(topic) > 0) {
      LOG(ERROR) << "Topic name [" << topic << "] is already used.";
      return false;
    }
  }
  return true;
}

cartographer_ros_msgs::msg::StatusResponse Cartographer::FinishTrajectoryUnderLock(
    const int trajectory_id) {
  cartographer_ros_msgs::msg::StatusResponse status_response;

  // First, check if we can actually finish the trajectory.
  if (map_builder_bridge_->GetFrozenTrajectoryIds().count(trajectory_id)) {
    const std::string error =
        "Trajectory " + std::to_string(trajectory_id) + " is frozen.";
    LOG(ERROR) << error;
    status_response.code = cartographer_ros_msgs::msg::StatusCode::INVALID_ARGUMENT;
    status_response.message = error;
    return status_response;
  }
  if (is_active_trajectory_.count(trajectory_id) == 0) {
    const std::string error =
        "Trajectory " + std::to_string(trajectory_id) + " is not created yet.";
    LOG(ERROR) << error;
    status_response.code = cartographer_ros_msgs::msg::StatusCode::NOT_FOUND;
    status_response.message = error;
    return status_response;
  }
  if (!is_active_trajectory_[trajectory_id]) {
    const std::string error = "Trajectory " + std::to_string(trajectory_id) +
                              " has already been finished.";
    LOG(ERROR) << error;
    status_response.code =
        cartographer_ros_msgs::msg::StatusCode::RESOURCE_EXHAUSTED;
    status_response.message = error;
    return status_response;
  }

  // Shutdown the subscribers of this trajectory.
  for (auto& entry : subscribers_[trajectory_id]) {
    subscribed_topics_.erase(entry.topic);
    LOG(INFO) << "Shutdown the subscriber of [" << entry.topic << "]";
  }
  CHECK_EQ(subscribers_.erase(trajectory_id), 1);
  CHECK(is_active_trajectory_.at(trajectory_id));
  map_builder_bridge_->FinishTrajectory(trajectory_id);
  is_active_trajectory_[trajectory_id] = false;
  const std::string message =
      "Finished trajectory " + std::to_string(trajectory_id) + ".";
  status_response.code = cartographer_ros_msgs::msg::StatusCode::OK;
  status_response.message = message;
  return status_response;
}

void Cartographer::HandleStartTrajectory(
    const std::shared_ptr<rmw_request_id_t> request_header,
    const std::shared_ptr<::cartographer_ros_msgs::srv::StartTrajectory::Request> request,
     std::shared_ptr<::cartographer_ros_msgs::srv::StartTrajectory::Response> response) {

  (void)request_header;
  carto::common::MutexLocker lock(&mutex_);
  TrajectoryOptions options;
  if (!FromRosMessage(request->options, &options) ||
      !ValidateTrajectoryOptions(options)) {
    const std::string error = "Invalid trajectory options.";
    LOG(ERROR) << error;
    response->status.code = cartographer_ros_msgs::msg::StatusCode::INVALID_ARGUMENT;
    response->status.message = error;
  }
  else if (!ValidateTopicNames(request->topics, options)) {
    const std::string error = "Invalid topics.";
    LOG(ERROR) << error;
    response->status.code = cartographer_ros_msgs::msg::StatusCode::INVALID_ARGUMENT;
    response->status.message = error;
  }
  else {
    response->trajectory_id = AddTrajectory(
        options, request->topics, false);
    response->status.code = cartographer_ros_msgs::msg::StatusCode::OK;
    response->status.message = "Success.";
  }
}

int Cartographer::StartTrajectoryWithDefaultTopics(
    const TrajectoryOptions& options, const bool global_search) {
  carto::common::MutexLocker lock(&mutex_);
  CHECK(ValidateTrajectoryOptions(options));
  return AddTrajectory(options, DefaultSensorTopics(), global_search);
}

void Cartographer::PublishInitialRelocalizationStarted(
    const int trajectory_id, const Rigid3d& requested_pose,
    const std::uint64_t request_id) {
  {
    carto::common::MutexLocker lock(&relocalization_status_mutex_);
    relocalization_request_ids_[trajectory_id] = request_id;
  }
  const auto requested = carto::transform::Project2D(requested_pose);
  std::ostringstream stream;
  stream << std::setprecision(9)
         << "{\"phase\":\"started\""
         << ",\"trajectory_id\":" << trajectory_id
         << ",\"request_id\":" << request_id
         << ",\"requested_pose\":{\"x\":"
         << requested.translation().x() << ",\"y\":"
         << requested.translation().y() << ",\"yaw\":"
         << requested.rotation().angle() << "}}";
  std_msgs::msg::String message;
  message.data = stream.str();
  relocalization_status_publisher_->publish(message);
}

std::vector<
    std::set<cartographer::mapping::TrajectoryBuilderInterface::SensorId>>
Cartographer::ComputeDefaultSensorIdsForMultipleBags(
    const std::vector<TrajectoryOptions>& bags_options) const {
  using SensorId = cartographer::mapping::TrajectoryBuilderInterface::SensorId;
  std::vector<std::set<SensorId>> bags_sensor_ids;
  for (size_t i = 0; i < bags_options.size(); ++i) {
    std::string prefix;
    if (bags_options.size() > 1) {
      prefix = "bag_" + std::to_string(i + 1) + "_";
    }
    std::set<SensorId> unique_sensor_ids;
    for (const auto& sensor_id :
         ComputeExpectedSensorIds(bags_options.at(i), DefaultSensorTopics())) {
      unique_sensor_ids.insert(SensorId{sensor_id.type, prefix + sensor_id.id});
    }
    bags_sensor_ids.push_back(unique_sensor_ids);
  }
  return bags_sensor_ids;
}

int Cartographer::AddOfflineTrajectory(
    const std::set<cartographer::mapping::TrajectoryBuilderInterface::SensorId>&
        expected_sensor_ids,
    const TrajectoryOptions& options) {
  carto::common::MutexLocker lock(&mutex_);
  const int trajectory_id =
      map_builder_bridge_->AddTrajectory(expected_sensor_ids, options);
  AddExtrapolator(trajectory_id, options);
  AddSensorSamplers(trajectory_id, options);
  is_active_trajectory_[trajectory_id] = true;
  return trajectory_id;
}

void Cartographer::HandleFinishTrajectory(
    const std::shared_ptr<rmw_request_id_t> request_header,
    const std::shared_ptr<::cartographer_ros_msgs::srv::FinishTrajectory::Request> request,
     std::shared_ptr<::cartographer_ros_msgs::srv::FinishTrajectory::Response> response) {

  (void)request_header;
  carto::common::MutexLocker lock(&mutex_);
  response->status = FinishTrajectoryUnderLock(request->trajectory_id);
}

void Cartographer::HandleWriteState(
    const std::shared_ptr<rmw_request_id_t> request_header,
    const std::shared_ptr<::cartographer_ros_msgs::srv::WriteState::Request> request,
     std::shared_ptr<::cartographer_ros_msgs::srv::WriteState::Response> response) {
  FinishAllTrajectories();
  RunFinalOptimization();
  (void)request_header;
  carto::common::MutexLocker lock(&mutex_);
  LOG(INFO) << "try save map: " << request->filename;

  std::string tmp_filename = request->filename + ".tmp";
  if (map_builder_bridge_->SerializeState(tmp_filename)) {
    LOG(INFO) << "save pbstream to tmp success";
    
    std::filesystem::path p(request->filename);
    std::string basename = (p.parent_path() / p.stem()).string();
    
    // 只有当 pbstream 和 ROS map (pgm/yaml) 都保存成功时，才进行重命名
    if (SaveRosMap(tmp_filename, basename, 0.05)) {
      std::error_code ec;
      std::filesystem::rename(tmp_filename, request->filename, ec);
      if (ec) {
        LOG(ERROR) << "Failed to rename " << tmp_filename << " to " << request->filename << ": " << ec.message();
        response->status.code = cartographer_ros_msgs::msg::StatusCode::INVALID_ARGUMENT;
        response->status.message = "Failed to rename temporary file: " + ec.message();
        std::filesystem::remove(tmp_filename, ec);
        return;
      }
      
      response->status.code = cartographer_ros_msgs::msg::StatusCode::OK;
      response->status.message = "State and ROS map written successfully.";
      LOG(INFO) << "save success";
    } else {
      LOG(ERROR) << "SaveRosMap failed";
      response->status.code = cartographer_ros_msgs::msg::StatusCode::INVALID_ARGUMENT;
      response->status.message = "Failed to generate ROS map from pbstream.";
      std::error_code ec;
      std::filesystem::remove(tmp_filename, ec);
    }
  } else {
    response->status.code = cartographer_ros_msgs::msg::StatusCode::INVALID_ARGUMENT;
    response->status.message = "Failed to write '" + request->filename + "'.";
    LOG(ERROR) << "save failed";
    std::error_code ec;
    std::filesystem::remove(tmp_filename, ec);
  }
}

void Cartographer::FinishAllTrajectories() {
  carto::common::MutexLocker lock(&mutex_);
  for (auto& entry : is_active_trajectory_) {
    const int trajectory_id = entry.first;
    if (entry.second) {
      CHECK_EQ(FinishTrajectoryUnderLock(trajectory_id).code,
               cartographer_ros_msgs::msg::StatusCode::OK);
    }
  }
}

bool Cartographer::FinishTrajectory(const int trajectory_id) {
  carto::common::MutexLocker lock(&mutex_);
  return FinishTrajectoryUnderLock(trajectory_id).code ==
         cartographer_ros_msgs::msg::StatusCode::OK;
}

void Cartographer::RunFinalOptimization() {
  {
    carto::common::MutexLocker lock(&mutex_);
    for (const auto& entry : is_active_trajectory_) {
      CHECK(!entry.second);
    }
  }
  // Assuming we are not adding new data anymore, the final optimization
  // can be performed without holding the mutex.
  map_builder_bridge_->RunFinalOptimization();
}

void Cartographer::HandleOdometryMessage(const int trajectory_id,
                                 const std::string& sensor_id,
                                 const nav_msgs::msg::Odometry::ConstSharedPtr msg) {
  carto::common::MutexLocker lock(&mutex_);
  if (!sensor_samplers_.at(trajectory_id).odometry_sampler.Pulse()) {
    return;
  }
  auto sensor_bridge_ptr = map_builder_bridge_->sensor_bridge(trajectory_id);
  auto odometry_data_ptr = sensor_bridge_ptr->ToOdometryData(msg);
  if (odometry_data_ptr != nullptr) {
    extrapolators_.at(trajectory_id).AddOdometryData(*odometry_data_ptr);
  }
  sensor_bridge_ptr->HandleOdometryMessage(sensor_id, msg);
}

void Cartographer::HandleNavSatFixMessage(const int trajectory_id,
                                  const std::string& sensor_id,
                                  const sensor_msgs::msg::NavSatFix::ConstSharedPtr msg) {
  carto::common::MutexLocker lock(&mutex_);
  if (!sensor_samplers_.at(trajectory_id).fixed_frame_pose_sampler.Pulse()) {
    return;
  }
  map_builder_bridge_->sensor_bridge(trajectory_id)
      ->HandleNavSatFixMessage(sensor_id, msg);
}

void Cartographer::HandleLandmarkMessage(
    const int trajectory_id, const std::string& sensor_id,
    const cartographer_ros_msgs::msg::LandmarkList::ConstSharedPtr msg) {
  carto::common::MutexLocker lock(&mutex_);
  if (!sensor_samplers_.at(trajectory_id).landmark_sampler.Pulse()) {
    return;
  }
  map_builder_bridge_->sensor_bridge(trajectory_id)
      ->HandleLandmarkMessage(sensor_id, msg);
}

void Cartographer::HandleImuMessage(const int trajectory_id,
                            const std::string& sensor_id,
                            const sensor_msgs::msg::Imu::ConstSharedPtr msg) {
  carto::common::MutexLocker lock(&mutex_);
  if (!sensor_samplers_.at(trajectory_id).imu_sampler.Pulse()) {
    return;
  }
  auto sensor_bridge_ptr = map_builder_bridge_->sensor_bridge(trajectory_id);
  auto imu_data_ptr = sensor_bridge_ptr->ToImuData(msg);
  if (imu_data_ptr != nullptr) {
    extrapolators_.at(trajectory_id).AddImuData(*imu_data_ptr);
  }
  sensor_bridge_ptr->HandleImuMessage(sensor_id, msg);
}

void Cartographer::HandleLaserScanMessage(const int trajectory_id,
                                  const std::string& sensor_id,
                                  const sensor_msgs::msg::LaserScan::ConstSharedPtr msg) {
  carto::common::MutexLocker lock(&mutex_);
  if (!sensor_samplers_.at(trajectory_id).rangefinder_sampler.Pulse()) {
    return;
  }
  map_builder_bridge_->sensor_bridge(trajectory_id)
      ->HandleLaserScanMessage(sensor_id, msg);
}

void Cartographer::HandleMultiEchoLaserScanMessage(
    int trajectory_id, const std::string& sensor_id,
    const sensor_msgs::msg::MultiEchoLaserScan::ConstSharedPtr msg) {
  carto::common::MutexLocker lock(&mutex_);
  if (!sensor_samplers_.at(trajectory_id).rangefinder_sampler.Pulse()) {
    return;
  }
  map_builder_bridge_->sensor_bridge(trajectory_id)
      ->HandleMultiEchoLaserScanMessage(sensor_id, msg);
}

void Cartographer::HandlePointCloud2Message(
    const int trajectory_id, const std::string& sensor_id,
    const sensor_msgs::msg::PointCloud2::ConstSharedPtr msg) {
  carto::common::MutexLocker lock(&mutex_);
  if (!sensor_samplers_.at(trajectory_id).rangefinder_sampler.Pulse()) {
    return;
  }
  map_builder_bridge_->sensor_bridge(trajectory_id)
      ->HandlePointCloud2Message(sensor_id, msg);
}

void Cartographer::SerializeState(const std::string& filename) {
  carto::common::MutexLocker lock(&mutex_);
  CHECK(map_builder_bridge_->SerializeState(filename))
      << "Could not write state.";
}

void Cartographer::LoadState(const std::string& state_filename,
                     const bool load_frozen_state) {
  carto::common::MutexLocker lock(&mutex_);
  map_builder_bridge_->LoadState(state_filename, load_frozen_state);
}


}  // namespace cartographer_ros
