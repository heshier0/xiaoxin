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

#include "cartographer/mapping/internal/2d/local_trajectory_builder_2d.h"

#include <cmath>
#include <limits>
#include <memory>

#include "cartographer/common/make_unique.h"
#include "cartographer/metrics/family_factory.h"
#include "cartographer/sensor/range_data.h"
#include <fstream>
#include <iomanip>
#include <algorithm>
#include <vector>
#include <dirent.h>
#include <sys/stat.h>
#include <sys/types.h>
#include <unistd.h>
#include <errno.h>
#include <string.h>
#include "cartographer/common/math.h"
#include "cartographer/mapping/2d/xy_index.h"
#include "cartographer/transform/transform.h"

namespace cartographer {
namespace mapping {

static auto* kLocalSlamLatencyMetric = metrics::Gauge::Null();
static auto* kFastCorrelativeScanMatcherScoreMetric =
    metrics::Histogram::Null();
static auto* kCeresScanMatcherCostMetric = metrics::Histogram::Null();
static auto* kScanMatcherResidualDistanceMetric = metrics::Histogram::Null();
static auto* kScanMatcherResidualAngleMetric = metrics::Histogram::Null();

namespace {
constexpr double kMaxScanMatchCorrectionMeters = 0.08;
constexpr double kMaxScanMatchCorrectionRadians = 0.07;
constexpr double kMaxInitialLocalPoseMeters = 3.0;
constexpr double kMaxLocalPoseJumpMeters = 0.8;
constexpr double kMaxLocalPoseJumpRadians = 1.0;

bool IsFiniteRigid3d(const transform::Rigid3d& pose) {
  const Eigen::Vector3d& translation = pose.translation();
  const Eigen::Quaterniond& rotation = pose.rotation();
  return std::isfinite(translation.x()) && std::isfinite(translation.y()) &&
         std::isfinite(translation.z()) && std::isfinite(rotation.w()) &&
         std::isfinite(rotation.x()) && std::isfinite(rotation.y()) &&
         std::isfinite(rotation.z());
}
}  // namespace

LocalTrajectoryBuilder2D::LocalTrajectoryBuilder2D(
    const proto::LocalTrajectoryBuilderOptions2D& options,
    const std::vector<std::string>& expected_range_sensor_ids)
    : options_(options),
      active_submaps_(options.submaps_options()),
      motion_filter_(options_.motion_filter_options()),
      real_time_correlative_scan_matcher_(
          options_.real_time_correlative_scan_matcher_options()),
      ceres_scan_matcher_(options_.ceres_scan_matcher_options()),
      range_data_collator_(expected_range_sensor_ids) {}

LocalTrajectoryBuilder2D::~LocalTrajectoryBuilder2D() {}

sensor::RangeData
LocalTrajectoryBuilder2D::TransformToGravityAlignedFrameAndFilter(
    const transform::Rigid3f& transform_to_gravity_aligned_frame,
    const sensor::RangeData& range_data) const {
  const sensor::RangeData cropped =
      sensor::CropRangeData(sensor::TransformRangeData(
                                range_data, transform_to_gravity_aligned_frame),
                            options_.min_z(), options_.max_z());
  return sensor::RangeData{
      cropped.origin,
      sensor::VoxelFilter(options_.voxel_filter_size()).Filter(cropped.returns),
      sensor::VoxelFilter(options_.voxel_filter_size()).Filter(cropped.misses)};
}
void SaveDebugImage(
    const ProbabilityGrid& grid,
    const sensor::PointCloud& points,
    const transform::Rigid2d& predict,
    const transform::Rigid2d& csm,
    const transform::Rigid2d& ceres,
    const std::string& filename) {
    const size_t kMaxSavedPpmFiles = 10;  // adjust as needed
    // Get directory part of filename. If none, use current directory.
    std::string path_str = filename;
    std::string dir;
    size_t pos = path_str.find_last_of("/\\");
    if (pos == std::string::npos) {
      dir = ".";
    } else {
      dir = path_str.substr(0, pos);
      if (dir.empty()) dir = ".";
    }

    // Ensure directory exists (try to create if not).
    struct stat st;
    if (stat(dir.c_str(), &st) != 0) {
      // attempt to create directories iteratively
      std::string partial;
      for (size_t i = 0; i < dir.size(); ++i) {
        partial.push_back(dir[i]);
        if (dir[i] == '/' || i + 1 == dir.size()) {
          if (partial.empty()) continue;
          if (stat(partial.c_str(), &st) != 0) {
            if (mkdir(partial.c_str(), 0755) != 0 && errno != EEXIST) {
              // failed to create directory; give up on housekeeping but continue
              LOG(WARNING) << "Failed to create debug image directory '" << partial << "': " << strerror(errno);
              partial.clear();
              break;
            }
          }
        }
      }
    }

    // Collect files matching jump_*.ppm and their modification times.
    std::vector<std::pair<time_t, std::string>> ppm_files;
    DIR* dp = opendir(dir.c_str());
    if (dp != nullptr) {
      struct dirent* de;
      while ((de = readdir(dp)) != nullptr) {
        // skip . and ..
        if (de->d_name[0] == '.') continue;
        std::string fname(de->d_name);
        // check extension
        if (fname.size() < 5) continue; // at least a.ppm
        if (fname.substr(fname.size() - 4) != ".ppm") continue;
        // check prefix jump_
        if (fname.rfind("jump_", 0) != 0) continue;
        std::string full = dir + "/" + fname;
        struct stat fst;
        if (stat(full.c_str(), &fst) != 0) continue;
        ppm_files.emplace_back(fst.st_mtime, full);
      }
      closedir(dp);
    }

    if (ppm_files.size() >= kMaxSavedPpmFiles) {
      // Sort ascending by modification time (oldest first).
      std::sort(ppm_files.begin(), ppm_files.end(),
                [](const std::pair<time_t, std::string>& a,
                   const std::pair<time_t, std::string>& b) { return a.first < b.first; });
      size_t num_to_delete = ppm_files.size() + 1 - kMaxSavedPpmFiles;
      for (size_t i = 0; i < num_to_delete; ++i) {
        if (unlink(ppm_files[i].second.c_str()) == 0) {
          LOG(INFO) << "Removed old debug ppm: " << ppm_files[i].second;
        } else {
          LOG(WARNING) << "Failed to remove old debug ppm '" << ppm_files[i].second << "': " << strerror(errno);
        }
      }
    }

  Eigen::Array2i offset;
  CellLimits cropped_cell_limits;
  grid.ComputeCroppedLimits(&offset, &cropped_cell_limits);

  const MapLimits& limits = grid.limits();
  const int width = cropped_cell_limits.num_y_cells;
  const int height = cropped_cell_limits.num_x_cells;

  if (width <= 0 || height <= 0) return;

  std::vector<uint8_t> rgb(width * height * 3, 200); // Light gray background

  // 1. Draw Map (cropped)
  for (int x = 0; x < height; ++x) {
    for (int y = 0; y < width; ++y) {
      Eigen::Array2i xy_index(offset.x() + x, offset.y() + y);
      if (grid.IsKnown(xy_index)) {
          int idx = (x * width + y) * 3;
          float p = grid.GetProbability(xy_index);
          uint8_t color = static_cast<uint8_t>((1.0f - p) * 255.0f);
          rgb[idx] = rgb[idx+1] = rgb[idx+2] = color;
      }
    }
  }

  auto draw_points = [&](const transform::Rigid2d& pose, uint8_t r, uint8_t g, uint8_t b) {
      for (const auto& point : points) {
          Eigen::Vector2f world_point = pose.cast<float>() * point.head<2>();
          Eigen::Array2i xy = limits.GetCellIndex(world_point);
          // Check if the point is within our cropped region
          int local_x = xy.x() - offset.x();
          int local_y = xy.y() - offset.y();
          if (local_x >= 0 && local_x < height && local_y >= 0 && local_y < width) {
              int idx = (local_x * width + local_y) * 3;
              rgb[idx] = r; rgb[idx+1] = g; rgb[idx+2] = b;
          }
      }
  };

  // 2. Draw Candidate Point Clouds
  draw_points(predict, 255, 0, 0);   // Red: Predict
  draw_points(csm, 0, 255, 0);       // Green: CSM
  draw_points(ceres, 0, 0, 255);     // Blue: Ceres

  std::ofstream ofs(filename, std::ios::binary);
  if (ofs) {
      ofs << "P6\n" << width << " " << height << "\n255\n";
      ofs.write(reinterpret_cast<const char*>(rgb.data()), rgb.size());
      ofs.close();
      LOG(INFO) << "Saved cropped debug jump image to: " << filename;
  }
}

std::unique_ptr<transform::Rigid2d> LocalTrajectoryBuilder2D::ScanMatch(
    const common::Time time, const transform::Rigid2d& pose_prediction,
    const sensor::RangeData& gravity_aligned_range_data) {
  const ProbabilityGrid* matching_submap;
  if(global_grid_map_ != nullptr){
    // 尚不可用，会引入很多问题
    matching_submap = global_grid_map_;
  } else {
    matching_submap =
        static_cast<const ProbabilityGrid*>(active_submaps_.submaps().front()->grid());
  }
  // The online correlative scan matcher will refine the initial estimate for
  // the Ceres scan matcher.
  transform::Rigid2d initial_ceres_pose = pose_prediction;
  sensor::AdaptiveVoxelFilter adaptive_voxel_filter(
      options_.adaptive_voxel_filter_options());
  const sensor::PointCloud filtered_gravity_aligned_point_cloud =
      adaptive_voxel_filter.Filter(gravity_aligned_range_data.returns);
  if (filtered_gravity_aligned_point_cloud.empty()) {
    return nullptr;
  }
  // 暴力匹配
  double csm_score = 0.0;
  if (options_.use_online_correlative_scan_matching()) {
    CHECK_EQ(options_.submaps_options().grid_options_2d().grid_type(),
             proto::GridOptions2D_GridType_PROBABILITY_GRID);
    csm_score = real_time_correlative_scan_matcher_.Match(
        pose_prediction, filtered_gravity_aligned_point_cloud,
        *matching_submap,
        &initial_ceres_pose);
    kFastCorrelativeScanMatcherScoreMetric->Observe(csm_score);
    // LOG(INFO) << "online_correlative_scan_matching score: " << csm_score;
  }

  auto pose_observation = common::make_unique<transform::Rigid2d>();
  ceres::Solver::Summary summary;
  // pose_prediction 是位姿外推器预测的位姿， initial_ceres_pose 是经过实时相关扫描匹配器优化后的位姿
  ceres_scan_matcher_.Match(pose_prediction.translation(), initial_ceres_pose,
                            filtered_gravity_aligned_point_cloud,
                            *matching_submap, pose_observation.get(),
                            &summary);
  
    // 记录优化指标                    
    if (pose_observation) {
      // 1. 計算偏差量 (Residuals)
      double csm_delta = (initial_ceres_pose.translation() - pose_prediction.translation()).norm();
      double ceres_delta = (pose_observation->translation() - initial_ceres_pose.translation()).norm();
      double delta_dist = (pose_observation->translation() - pose_prediction.translation()).norm();
      double delta_angle = std::abs(common::NormalizeAngleDifference(
          pose_observation->rotation().angle() - pose_prediction.rotation().angle()));

      // 策略 A: 發生較大跳變時立即報警 (閾值可根據需求調整，如 10cm 或 5度)
      // 策略 A: 發生較大跳變時立即報警 (閾值可根據需求调整，如 10cm 或 5度)
      if (delta_dist > 0.1 || delta_angle > 0.087) {
        LOG(WARNING) << "⚠️  Jump Detected! Score: " << csm_score << ", Cost: " << summary.final_cost
                     << " | CSM Delta: " << csm_delta << "m"
                     << " | Ceres Delta: " << ceres_delta << "m"
                     << " | Total Dist Delta: " << delta_dist << "m"
                     << " | Angle Delta: " << delta_angle << "rad";

        static int jump_count = 0;
        std::string filename = "/tmp/cartographer_jump_" + std::to_string(common::ToUniversal(time)) + "_" + std::to_string(jump_count++) + ".ppm";
        // 保存会导致约6秒的延迟，注释
        // SaveDebugImage(*matching_submap, filtered_gravity_aligned_point_cloud, pose_prediction, initial_ceres_pose, *pose_observation, filename);
      }

      // Without wheel odometry, dynamic obstacles can pull one scan match several
      // centimeters toward a person or a nearby wall. Keep the map correction
      // local and let consecutive scans converge instead of accepting a jump.
      const Eigen::Vector2d raw_translation_delta =
          pose_observation->translation() - pose_prediction.translation();
      const double raw_translation_norm = raw_translation_delta.norm();
      const double raw_angle_delta = common::NormalizeAngleDifference(
          pose_observation->rotation().angle() - pose_prediction.rotation().angle());
      Eigen::Vector2d limited_translation_delta = raw_translation_delta;
      bool limited = false;
      if (raw_translation_norm > kMaxScanMatchCorrectionMeters) {
        limited_translation_delta *=
            kMaxScanMatchCorrectionMeters / raw_translation_norm;
        limited = true;
      }
      const double limited_angle_delta = common::Clamp(
          raw_angle_delta, -kMaxScanMatchCorrectionRadians,
          kMaxScanMatchCorrectionRadians);
      if (std::abs(limited_angle_delta - raw_angle_delta) > 1e-6) {
        limited = true;
      }
      if (limited) {
        *pose_observation = transform::Rigid2d(
            pose_prediction.translation() + limited_translation_delta,
            pose_prediction.rotation().angle() + limited_angle_delta);
        LOG(WARNING) << "Scan match correction limited."
                     << " Score: " << csm_score
                     << " | Cost: " << summary.final_cost
                     << " | Raw translation: " << raw_translation_norm
                     << "m -> " << limited_translation_delta.norm()
                     << "m | Raw angle: " << std::abs(raw_angle_delta)
                     << "rad -> " << std::abs(limited_angle_delta) << "rad";
      }

    // 策略 B: 每隔 20 幀定期打印一次，用於追蹤正常狀態
    // LOG_EVERY_N(INFO, 20) << "Normal Tracking: "
    //                       << "CSM Score: " << csm_score 
    //                       << " | CSM Pose: (" << initial_ceres_pose.translation().x() << ", "
    //                       << initial_ceres_pose.translation().y() << ", "
    //                       << initial_ceres_pose.rotation().angle() << ")"
    //                       << " | Ceres Cost: " << summary.final_cost   // 越小越好
    //                       << " | ceres Pose: (" << pose_observation->translation().x() << ", "
    //                       << pose_observation->translation().y() << ", "
    //                       << pose_observation->rotation().angle() << ")";

    kCeresScanMatcherCostMetric->Observe(summary.final_cost);
    double residual_distance =
        (pose_observation->translation() - pose_prediction.translation())
            .norm();
    kScanMatcherResidualDistanceMetric->Observe(residual_distance);
    double residual_angle = std::abs(pose_observation->rotation().angle() -
                                     pose_prediction.rotation().angle());
    kScanMatcherResidualAngleMetric->Observe(residual_angle);
  }
  return pose_observation;
}

std::unique_ptr<LocalTrajectoryBuilder2D::MatchingResult>
LocalTrajectoryBuilder2D::AddRangeData(
    const std::string& sensor_id,
    const sensor::TimedPointCloudData& unsynchronized_data) {
  sensor::TimedPointCloudOriginData synchronized_data =
      range_data_collator_.AddRangeData(sensor_id, unsynchronized_data);
  if (synchronized_data.ranges.empty()) {
    LOG(INFO) << "Range data collator filling buffer.";
    return nullptr;
  }

  const common::Time& time = synchronized_data.time;
  // Initialize extrapolator now if we do not ever use an IMU.
  if (!options_.use_imu_data()) {
    InitializeExtrapolator(time);
  }

  if (extrapolator_ == nullptr) {
    // Until we've initialized the extrapolator with our first IMU message, we
    // cannot compute the orientation of the rangefinder.
    LOG(INFO) << "Extrapolator not yet initialized.";
    return nullptr;
  }

  CHECK(!synchronized_data.ranges.empty());
  // TODO(gaschler): Check if this can strictly be 0.
  CHECK_LE(synchronized_data.ranges.back().point_time[3], 0.f);
  const common::Time time_first_point =
      time +
      common::FromSeconds(synchronized_data.ranges.front().point_time[3]);
  if (time_first_point < extrapolator_->GetLastPoseTime()) {
    LOG(INFO) << "Extrapolator is still initializing.";
    return nullptr;
  }

  if (num_accumulated_ == 0) {
    accumulation_started_ = std::chrono::steady_clock::now();
  }

  // 考虑运动中的点云畸变问题，对一帧激光每个点单独计算位姿
  std::vector<transform::Rigid3f> range_data_poses;
  range_data_poses.reserve(synchronized_data.ranges.size());
  bool warned = false;
  for (const auto& range : synchronized_data.ranges) {
    common::Time time_point = time + common::FromSeconds(range.point_time[3]);
    if (time_point < extrapolator_->GetLastExtrapolatedTime()) {
      if (!warned) {
        LOG(ERROR)
            << "Timestamp of individual range data point jumps backwards from "
            << extrapolator_->GetLastExtrapolatedTime() << " to " << time_point;
        warned = true;
      }
      time_point = extrapolator_->GetLastExtrapolatedTime();
    }
    transform::Rigid3f pose_result = extrapolator_->ExtrapolatePose(time_point).cast<float>();
    range_data_poses.push_back(pose_result);
  }

  if (num_accumulated_ == 0) {
    // 'accumulated_range_data_.origin' is uninitialized until the last
    // accumulation.
    accumulated_range_data_ = sensor::RangeData{{}, {}, {}};
  }

  // Drop any returns below the minimum range and convert returns beyond the
  // maximum range into misses.
  for (size_t i = 0; i < synchronized_data.ranges.size(); ++i) {
    const Eigen::Vector4f& hit = synchronized_data.ranges[i].point_time;
    const Eigen::Vector3f origin_in_local =
        range_data_poses[i] *
        synchronized_data.origins.at(synchronized_data.ranges[i].origin_index);
    const Eigen::Vector3f hit_in_local = range_data_poses[i] * hit.head<3>();
    const Eigen::Vector3f delta = hit_in_local - origin_in_local;
    const float range = delta.norm();
    if (range >= options_.min_range()) {
      if (range <= options_.max_range()) {
        accumulated_range_data_.returns.push_back(hit_in_local);
      } else {
        accumulated_range_data_.misses.push_back(
            origin_in_local +
            options_.missing_data_ray_length() / range * delta);
      }
    }
  }
  ++num_accumulated_;

  if (num_accumulated_ >= options_.num_accumulated_range_data()) {
    num_accumulated_ = 0;
    const transform::Rigid3d gravity_alignment = transform::Rigid3d::Rotation(
        extrapolator_->EstimateGravityOrientation(time));
    // TODO(gaschler): This assumes that 'range_data_poses.back()' is at time
    // 'time'.
    accumulated_range_data_.origin = range_data_poses.back().translation();
    return AddAccumulatedRangeData(
        time,
        TransformToGravityAlignedFrameAndFilter(
            gravity_alignment.cast<float>() * range_data_poses.back().inverse(),
            accumulated_range_data_),
        gravity_alignment);
  }
  return nullptr;
}

std::unique_ptr<LocalTrajectoryBuilder2D::MatchingResult>
LocalTrajectoryBuilder2D::AddAccumulatedRangeData(
    const common::Time time,
    const sensor::RangeData& gravity_aligned_range_data,
    const transform::Rigid3d& gravity_alignment) {
  if (gravity_aligned_range_data.returns.empty()) {
    LOG(WARNING) << "Dropped empty horizontal range data.";
    return nullptr;
  }

  // Computes a gravity aligned pose prediction.
  const transform::Rigid3d non_gravity_aligned_pose_prediction =
      extrapolator_->ExtrapolatePose(time);
  const transform::Rigid2d pose_prediction = transform::Project2D(
      non_gravity_aligned_pose_prediction * gravity_alignment.inverse());

  // local map frame <- gravity-aligned frame
  std::unique_ptr<transform::Rigid2d> pose_estimate_2d =
      ScanMatch(time, pose_prediction, gravity_aligned_range_data);
  if (pose_estimate_2d == nullptr) {
    LOG(WARNING) << "Scan matching failed.";
    return nullptr;
  }
  const transform::Rigid3d pose_estimate =
      transform::Embed3D(*pose_estimate_2d) * gravity_alignment;
  if (!IsFiniteRigid3d(pose_estimate)) {
    LOG(ERROR) << "Rejecting non-finite local SLAM pose estimate.";
    return nullptr;
  }
  const double pose_radius = pose_estimate.translation().head<2>().norm();
  if (!has_last_pose_estimate_ && pose_radius > kMaxInitialLocalPoseMeters) {
    LOG(ERROR) << "Rejecting initial local SLAM pose outside the local frame. "
               << "radius=" << pose_radius
               << "m pose=" << pose_estimate.translation().transpose();
    return nullptr;
  }
  if (has_last_pose_estimate_) {
    const double translation_jump =
        (pose_estimate.translation().head<2>() -
         last_pose_estimate_.translation().head<2>())
            .norm();
    const double rotation_jump = std::abs(common::NormalizeAngleDifference(
        transform::GetYaw(pose_estimate) -
        transform::GetYaw(last_pose_estimate_)));
    if (translation_jump > kMaxLocalPoseJumpMeters ||
        rotation_jump > kMaxLocalPoseJumpRadians) {
      LOG(ERROR) << "Rejecting local SLAM pose jump before submap insertion. "
                 << "translation=" << translation_jump
                 << "m rotation=" << rotation_jump
                 << "rad pose=" << pose_estimate.translation().transpose();
      return nullptr;
    }
  }
  // LOG(INFO) << "ScanMatch Result: time=" << common::ToUniversal(time)
  //           << " pos=" << pose_estimate.translation().transpose()
  //           << " yaw=" << pose_estimate_2d->rotation().angle();
  extrapolator_->AddPose(time, pose_estimate); // 将当前时刻的位姿加入外推器中，供下一次外推使用
  last_pose_estimate_ = pose_estimate;
  has_last_pose_estimate_ = true;

  // 将机器人坐标系下的激光数据转换到submap坐标系下
  sensor::RangeData range_data_in_local =
      TransformRangeData(gravity_aligned_range_data,
                         transform::Embed3D(pose_estimate_2d->cast<float>()));
  // 这里判断该帧位移变化量（小就丢弃），更新active_submaps，保存当前帧点云和位姿等信息
  std::unique_ptr<InsertionResult> insertion_result =
      InsertIntoSubmap(time, range_data_in_local, gravity_aligned_range_data,
                       pose_estimate, gravity_alignment.rotation());
  auto duration = std::chrono::steady_clock::now() - accumulation_started_;
  kLocalSlamLatencyMetric->Set(
      std::chrono::duration_cast<std::chrono::seconds>(duration).count());
  return common::make_unique<MatchingResult>(
      MatchingResult{time, pose_estimate, std::move(range_data_in_local),
                     std::move(insertion_result)});
}

std::unique_ptr<LocalTrajectoryBuilder2D::InsertionResult>
LocalTrajectoryBuilder2D::InsertIntoSubmap(
    const common::Time time, const sensor::RangeData& range_data_in_local,
    const sensor::RangeData& gravity_aligned_range_data,
    const transform::Rigid3d& pose_estimate,
    const Eigen::Quaterniond& gravity_alignment) {
  if (motion_filter_.IsSimilar(time, pose_estimate)) {
    return nullptr;
  }

  // Querying the active submaps must be done here before calling
  // InsertRangeData() since the queried values are valid for next insertion.
  std::vector<std::shared_ptr<const Submap2D>> insertion_submaps;
  for (const std::shared_ptr<Submap2D>& submap : active_submaps_.submaps()) {
    insertion_submaps.push_back(submap);
  }
  active_submaps_.InsertRangeData(range_data_in_local);

  sensor::AdaptiveVoxelFilter adaptive_voxel_filter(
      options_.loop_closure_adaptive_voxel_filter_options());
  const sensor::PointCloud filtered_gravity_aligned_point_cloud =
      adaptive_voxel_filter.Filter(gravity_aligned_range_data.returns);

  return common::make_unique<InsertionResult>(InsertionResult{
      std::make_shared<const TrajectoryNode::Data>(TrajectoryNode::Data{
          time,
          gravity_alignment,
          filtered_gravity_aligned_point_cloud,
          {},  // 'high_resolution_point_cloud' is only used in 3D.
          {},  // 'low_resolution_point_cloud' is only used in 3D.
          {},  // 'rotational_scan_matcher_histogram' is only used in 3D.
          pose_estimate}),
      std::move(insertion_submaps)});
}

void LocalTrajectoryBuilder2D::AddImuData(const sensor::ImuData& imu_data) {
  CHECK(options_.use_imu_data()) << "An unexpected IMU packet was added.";
  InitializeExtrapolator(imu_data.time);
  extrapolator_->AddImuData(imu_data);
}

void LocalTrajectoryBuilder2D::AddOdometryData(
    const sensor::OdometryData& odometry_data) {
  if (extrapolator_ == nullptr) {
    // Until we've initialized the extrapolator we cannot add odometry data.
    LOG(INFO) << "Extrapolator not yet initialized.";
    return;
  }
  extrapolator_->AddOdometryData(odometry_data);
}

void LocalTrajectoryBuilder2D::InitializeExtrapolator(const common::Time time) {
  if (extrapolator_ != nullptr) {
    return;
  }
  // We derive velocities from poses which are at least 1 ms apart for numerical
  // stability. Usually poses known to the extrapolator will be further apart
  // in time and thus the last two are used.
  constexpr double kExtrapolationEstimationTimeSec = 0.001;
  // TODO(gaschler): Consider using InitializeWithImu as 3D does.
  extrapolator_ = common::make_unique<PoseExtrapolator>(
      ::cartographer::common::FromSeconds(kExtrapolationEstimationTimeSec),
      options_.imu_gravity_time_constant());
  extrapolator_->AddPose(time, transform::Rigid3d::Identity()); // 设置初始pos（0,0,0）
}

void LocalTrajectoryBuilder2D::RegisterMetrics(
    metrics::FamilyFactory* family_factory) {
  auto* latency = family_factory->NewGaugeFamily(
      "mapping_internal_2d_local_trajectory_builder_latency",
      "Duration from first incoming point cloud in accumulation to local slam "
      "result");
  kLocalSlamLatencyMetric = latency->Add({});
  auto score_boundaries = metrics::Histogram::FixedWidth(0.05, 20);
  auto* scores = family_factory->NewHistogramFamily(
      "mapping_internal_2d_local_trajectory_builder_scores",
      "Local scan matcher scores", score_boundaries);
  kFastCorrelativeScanMatcherScoreMetric =
      scores->Add({{"scan_matcher", "fast_correlative"}});
  auto cost_boundaries = metrics::Histogram::ScaledPowersOf(2, 0.01, 100);
  auto* costs = family_factory->NewHistogramFamily(
      "mapping_internal_2d_local_trajectory_builder_costs",
      "Local scan matcher costs", cost_boundaries);
  kCeresScanMatcherCostMetric = costs->Add({{"scan_matcher", "ceres"}});
  auto distance_boundaries = metrics::Histogram::ScaledPowersOf(2, 0.01, 10);
  auto* residuals = family_factory->NewHistogramFamily(
      "mapping_internal_2d_local_trajectory_builder_residuals",
      "Local scan matcher residuals", distance_boundaries);
  kScanMatcherResidualDistanceMetric =
      residuals->Add({{"component", "distance"}});
  kScanMatcherResidualAngleMetric = residuals->Add({{"component", "angle"}});
}

}  // namespace mapping
}  // namespace cartographer
