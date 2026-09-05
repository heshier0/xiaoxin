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

#include "cartographer/mapping/map_builder.h"
#include "cartographer_ros/node.h"
#include "cartographer_ros/node_options.h"
#include "cartographer_ros/ros_log_sink.h"
#include "gflags/gflags.h"

#include <cstdint>
#include <rclcpp/rclcpp.hpp>

#include "geometry_msgs/msg/pose_with_covariance_stamped.hpp"
#include "cartographer_ros/msg_conversion.h"
#include <nav_msgs/msg/odometry.hpp>
#include <fstream>
#include <regex>
#include <filesystem>
#include <iomanip>
#include <iterator>

DEFINE_string(configuration_directory, "",
              "First directory in which configuration files are searched, "
              "second is always the Cartographer installation to allow "
              "including files from there.");
DEFINE_string(configuration_basename, "",
              "Basename, i.e. not containing any directory prefix, of the "
              "configuration file.");
DEFINE_string(load_state_filename, "",
              "If non-empty, filename of a .pbstream file to load, containing "
              "a saved SLAM state.");
DEFINE_bool(load_frozen_state, true,
            "Load the saved state as frozen (non-optimized) trajectories.");
DEFINE_bool(
    start_trajectory_with_default_topics, true,
    "Enable to immediately start the first trajectory with default topics.");
DEFINE_string(
    save_state_filename, "",
    "If non-empty, serialize state and write it to disk before shutting down.");
DEFINE_string(
  saved_pose_filename, "",
  "If non-empty, filename to save/load last SLAM pose for auto-initialization.");
DEFINE_bool(
    auto_load_saved_pose, false,
    "If true, load saved_slam_pose.json as the startup initial pose in localization mode.");



namespace cartographer_ros {
namespace {

std::shared_ptr<cartographer_ros::Cartographer> node;
cartographer_ros::TrajectoryOptions trajectory_options;
rclcpp::Subscription<geometry_msgs::msg::PoseWithCovarianceStamped>::ConstSharedPtr initial_pose_sub_;

// Load a simple JSON file written by the Python helper or this node. We use a
// lightweight regex extraction since the JSON is flat and small.
bool LoadSavedPoseFromFile(const std::string& path,
                          geometry_msgs::msg::PoseWithCovarianceStamped& out_msg) {
  try {
    std::ifstream ifs(path);
    if (!ifs.good()) return false;
    std::string content((std::istreambuf_iterator<char>(ifs)), std::istreambuf_iterator<char>());
    std::smatch m;
    auto extract = [&](const std::string& key, double& value)->bool {
      std::regex re("\"" + key + "\"\\s*:\\s*([-+]?[0-9]*\\.?[0-9]+([eE][-+]?[0-9]+)?)");
      if (std::regex_search(content, m, re) && m.size() >= 2) {
        value = std::stod(m[1].str());
        return true;
      }
      return false;
    };
    double x=0,y=0,z=0,qx=0,qy=0,qz=0,qw=1;
    bool got = false;
    got |= extract("x", x);
    got |= extract("y", y);
    got |= extract("z", z);
    got |= extract("qx", qx);
    got |= extract("qy", qy);
    got |= extract("qz", qz);
    got |= extract("qw", qw);
    if (!got) return false;
    out_msg.header.frame_id = "map";
    out_msg.pose.pose.position.x = x;
    out_msg.pose.pose.position.y = y;
    out_msg.pose.pose.position.z = z;
    out_msg.pose.pose.orientation.x = qx;
    out_msg.pose.pose.orientation.y = qy;
    out_msg.pose.pose.orientation.z = qz;
    out_msg.pose.pose.orientation.w = qw;
    LOG(INFO) << "Loaded saved pose: (" << x << ", " << y << ", " << z << ")";
    return true;
  } catch (...) {
    return false;
  }
}


void Reset_InitPose_callback(geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr msg) {
  RCLCPP_INFO(rclcpp::get_logger("cartographer_ros"), "Received initial pose message.");
  // If no load_state file was provided we are in mapping mode -> ignore
  // externally provided initial poses so mapping can start without a
  // fixed initial pose. If a load_state filename is provided we are
  // loading a saved SLAM state (localization) and should accept initial
  // pose messages.
  if (FLAGS_load_state_filename.empty()) {
    RCLCPP_INFO(rclcpp::get_logger("cartographer_ros"), "No load_state_filename provided; mapping mode - ignoring initial pose message.");
    return;
  }
  // 关闭当前运行的Trajectories
  node->FinishAllTrajectories();
  // 给轨迹设置起点 msg->pose.pose
  // start trajectory with initial pose
  const auto requested_pose = cartographer_ros::ToRigid3d(msg->pose.pose);
  const bool global_search = msg->header.frame_id == "map_global";
  *trajectory_options.trajectory_builder_options.mutable_initial_trajectory_pose()->mutable_relative_pose()
    = cartographer::transform::ToProto(requested_pose);
  // 重新开启Trajectory
  if (FLAGS_start_trajectory_with_default_topics)
  {
    const int trajectory_id =
        node->StartTrajectoryWithDefaultTopics(
            trajectory_options, global_search);
    const std::uint64_t request_id =
        static_cast<std::uint64_t>(msg->header.stamp.sec) * 1000000000ULL +
        static_cast<std::uint64_t>(msg->header.stamp.nanosec);
    node->PublishInitialRelocalizationStarted(
        trajectory_id, requested_pose, request_id);
  }
}

void Run() {
  NodeOptions node_options;
  // TrajectoryOptions trajectory_options;
  std::tie(node_options, trajectory_options) =
      LoadOptions(FLAGS_configuration_directory, FLAGS_configuration_basename);

  auto map_builder =
      cartographer::common::make_unique<cartographer::mapping::MapBuilder>(
          node_options.map_builder_options);

  node = std::make_shared<cartographer_ros::Cartographer>(node_options, std::move(map_builder));
  LOG(INFO) << "Cartographer node started.";

  // Determine mode from whether a state file is provided. If a state file
  // is provided we assume localization (loading existing SLAM state). If
  // it's empty we assume mapping mode (building a new map) and therefore
  // skip applying saved or incoming initial poses.
  const bool mapping_mode = FLAGS_load_state_filename.empty();

  // 订阅初始位姿话题, 保存node和trajectory_options的指针供回调函数使用
  if (!mapping_mode) {
    initial_pose_sub_ = node->create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>(
        "initialpose", rclcpp::SystemDefaultsQoS(), Reset_InitPose_callback);
  } else {
    LOG(INFO) << "No load_state_filename provided; mapping mode - not subscribing to initialpose topic.";
  }

  // 尝试从磁盘加载保存的位姿并赋予 trajectory_options，便于重启自动初始化
  if (FLAGS_auto_load_saved_pose && !FLAGS_saved_pose_filename.empty() && !mapping_mode) {
    geometry_msgs::msg::PoseWithCovarianceStamped loaded_pose;
    if (LoadSavedPoseFromFile(FLAGS_saved_pose_filename, loaded_pose)) {
      LOG(INFO) << "Loaded saved pose from " << FLAGS_saved_pose_filename;
      *trajectory_options.trajectory_builder_options.mutable_initial_trajectory_pose()->mutable_relative_pose()
        = cartographer::transform::ToProto(cartographer_ros::ToRigid3d(loaded_pose.pose.pose));
    } else {
      LOG(INFO) << "No saved pose file found at " << FLAGS_saved_pose_filename << " or failed to parse";
    }
  } else if (!FLAGS_auto_load_saved_pose && !FLAGS_saved_pose_filename.empty()) {
    LOG(INFO) << "Auto-loading saved pose disabled; waiting for explicit initial pose or relocalization";
  } else if (mapping_mode && !FLAGS_saved_pose_filename.empty()) {
    LOG(INFO) << "Mapping mode enabled; skipping loading saved pose from " << FLAGS_saved_pose_filename;
  }

  if (!FLAGS_load_state_filename.empty()) {
    node->LoadState(FLAGS_load_state_filename, FLAGS_load_frozen_state); // FLAGS_load_frozen_state默认是true
  }

  if (FLAGS_start_trajectory_with_default_topics) {
    node->StartTrajectoryWithDefaultTopics(trajectory_options, false);
  }

  rclcpp::spin(node);

  node->FinishAllTrajectories();
  node->RunFinalOptimization();

  if (!FLAGS_save_state_filename.empty()) {
    node->SerializeState(FLAGS_save_state_filename);
  }
}

}  // namespace
}  // namespace cartographer_ros

int main(int argc, char** argv) {
  // Init rclcpp first because gflags reorders command line flags in argv
  ::rclcpp::init(argc, argv);

  // Keep going if an unknown flag is encountered
  // https://github.com/gflags/gflags/issues/148#issuecomment-318826625
  google::AllowCommandLineReparsing();
  google::InitGoogleLogging(argv[0]);
  google::ParseCommandLineFlags(&argc, &argv, false);

  CHECK(!FLAGS_configuration_directory.empty())
      << "-configuration_directory is missing.";
  CHECK(!FLAGS_configuration_basename.empty())
      << "-configuration_basename is missing.";

  cartographer_ros::ScopedRosLogSink ros_log_sink;
  cartographer_ros::Run();
  ::rclcpp::shutdown();
}
