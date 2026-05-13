/*
 * Copyright 2017 The Cartographer Authors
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

#include "cartographer/mapping/pose_extrapolator.h"

#include <algorithm>
#include <cmath>

#include "cartographer/common/make_unique.h"
#include "cartographer/transform/transform.h"
#include "glog/logging.h"

namespace cartographer {
namespace mapping {

namespace {
constexpr double kMaxTrustedOdometryLinearVelocity = 1.5;   // m/s
constexpr double kMaxTrustedOdometryAngularVelocity = 3.0;  // rad/s
constexpr double kMaxExtrapolatedTranslation = 0.5;         // m

bool IsFiniteVector(const Eigen::Vector3d& value) {
  return std::isfinite(value.x()) && std::isfinite(value.y()) &&
         std::isfinite(value.z());
}
}  // namespace

PoseExtrapolator::PoseExtrapolator(const common::Duration pose_queue_duration,
                                   double imu_gravity_time_constant)
    : pose_queue_duration_(pose_queue_duration),
      gravity_time_constant_(imu_gravity_time_constant),
      cached_extrapolated_pose_{common::Time::min(),
                                transform::Rigid3d::Identity()} {}

std::unique_ptr<PoseExtrapolator> PoseExtrapolator::InitializeWithImu(
    const common::Duration pose_queue_duration,
    const double imu_gravity_time_constant, const sensor::ImuData& imu_data) {
  auto extrapolator = common::make_unique<PoseExtrapolator>(
      pose_queue_duration, imu_gravity_time_constant);
  extrapolator->AddImuData(imu_data);
  extrapolator->imu_tracker_ =
      common::make_unique<ImuTracker>(imu_gravity_time_constant, imu_data.time);
  extrapolator->imu_tracker_->AddImuLinearAccelerationObservation(
      imu_data.linear_acceleration);
  extrapolator->imu_tracker_->AddImuAngularVelocityObservation(
      imu_data.angular_velocity);
  extrapolator->imu_tracker_->Advance(imu_data.time);
  extrapolator->AddPose(
      imu_data.time,
      transform::Rigid3d::Rotation(extrapolator->imu_tracker_->orientation()));
  return extrapolator;
}

common::Time PoseExtrapolator::GetLastPoseTime() const {
  if (timed_pose_queue_.empty()) {
    return common::Time::min();
  }
  return timed_pose_queue_.back().time;
}

common::Time PoseExtrapolator::GetLastExtrapolatedTime() const {
  if (!extrapolation_imu_tracker_) {
    return common::Time::min();
  }
  return extrapolation_imu_tracker_->time();
}

void PoseExtrapolator::AddPose(const common::Time time,
                               const transform::Rigid3d& pose) {
  if (imu_tracker_ == nullptr) {
    common::Time tracker_start = time;
    if (!imu_data_.empty()) {
      tracker_start = std::min(tracker_start, imu_data_.front().time);
    }
    imu_tracker_ =
        common::make_unique<ImuTracker>(gravity_time_constant_, tracker_start);
  }
  timed_pose_queue_.push_back(TimedPose{time, pose});
  while (timed_pose_queue_.size() > 2 &&
         timed_pose_queue_[1].time <= time - pose_queue_duration_) {
    timed_pose_queue_.pop_front();
  }
  UpdateVelocitiesFromPoses();
  AdvanceImuTracker(time, imu_tracker_.get());
  TrimImuData();
  TrimOdometryData();
  odometry_imu_tracker_ = common::make_unique<ImuTracker>(*imu_tracker_);
  extrapolation_imu_tracker_ = common::make_unique<ImuTracker>(*imu_tracker_);
}

void PoseExtrapolator::AddImuData(const sensor::ImuData& imu_data) {
  if (!timed_pose_queue_.empty() &&
      imu_data.time < timed_pose_queue_.back().time) {
    LOG(WARNING) << "Dropping stale IMU data. imu_time="
                 << common::ToUniversal(imu_data.time)
                 << " last_pose_time="
                 << common::ToUniversal(timed_pose_queue_.back().time);
    return;
  }
  imu_data_.push_back(imu_data);
  TrimImuData();
  LOG_EVERY_N(INFO, 1000) << "IMU Data: angular_vel=" << imu_data.angular_velocity.transpose()
                         << ", linear_acc=" << imu_data.linear_acceleration.transpose();
}

void PoseExtrapolator::AddOdometryData(
    const sensor::OdometryData& odometry_data) {
  if (!timed_pose_queue_.empty() &&
      odometry_data.time < timed_pose_queue_.back().time) {
    LOG(WARNING) << "Dropping stale odometry data. odom_time="
                 << common::ToUniversal(odometry_data.time)
                 << " last_pose_time="
                 << common::ToUniversal(timed_pose_queue_.back().time);
    return;
  }
  odometry_data_.push_back(odometry_data);
  TrimOdometryData();
  if (odometry_data_.size() < 2) {
    return;
  }
  // TODO(whess): Improve by using more than just the last two odometry poses.
  // Compute extrapolation in the tracking frame.
  const sensor::OdometryData& odometry_data_oldest = odometry_data_.front();
  const sensor::OdometryData& odometry_data_newest = odometry_data_.back();
  const double odometry_time_delta =
      common::ToSeconds(odometry_data_oldest.time - odometry_data_newest.time);
  if (std::abs(odometry_time_delta) < 1e-4) {
    LOG(WARNING) << "Dropping odometry velocity update with too small time "
                 << "delta: " << odometry_time_delta << " seconds.";
    odometry_data_.clear();
    odometry_data_.push_back(odometry_data_newest);
    return;
  }
  const transform::Rigid3d odometry_pose_delta =
      odometry_data_newest.pose.inverse() * odometry_data_oldest.pose;
  const Eigen::Vector3d angular_velocity =
      transform::RotationQuaternionToAngleAxisVector(
          odometry_pose_delta.rotation()) /
      odometry_time_delta;
  if (timed_pose_queue_.empty()) {
    if (!IsFiniteVector(angular_velocity) ||
        angular_velocity.norm() > kMaxTrustedOdometryAngularVelocity) {
      LOG(WARNING) << "Dropping odometry angular velocity spike before pose "
                   << "initialization: " << angular_velocity.transpose();
      odometry_data_.clear();
      odometry_data_.push_back(odometry_data_newest);
      return;
    }
    angular_velocity_from_odometry_ = angular_velocity;
    return;
  }
  const Eigen::Vector3d
      linear_velocity_in_tracking_frame_at_newest_odometry_time =
          odometry_pose_delta.translation() / odometry_time_delta;
  const Eigen::Quaterniond orientation_at_newest_odometry_time =
      timed_pose_queue_.back().pose.rotation() *
      ExtrapolateRotation(odometry_data_newest.time,
                          odometry_imu_tracker_.get());
  const Eigen::Vector3d linear_velocity =
      orientation_at_newest_odometry_time *
      linear_velocity_in_tracking_frame_at_newest_odometry_time;
  if (!IsFiniteVector(linear_velocity) || !IsFiniteVector(angular_velocity) ||
      linear_velocity.norm() > kMaxTrustedOdometryLinearVelocity ||
      angular_velocity.norm() > kMaxTrustedOdometryAngularVelocity) {
    LOG(WARNING) << "Dropping odometry velocity spike. linear="
                 << linear_velocity.transpose()
                 << " angular=" << angular_velocity.transpose()
                 << " dt=" << odometry_time_delta;
    odometry_data_.clear();
    odometry_data_.push_back(odometry_data_newest);
    linear_velocity_from_odometry_ = linear_velocity_from_poses_;
    angular_velocity_from_odometry_ = angular_velocity_from_poses_;
    return;
  }
  linear_velocity_from_odometry_ = linear_velocity;
  angular_velocity_from_odometry_ = angular_velocity;
}

transform::Rigid3d PoseExtrapolator::ExtrapolatePose(const common::Time time) {
  TimedPose& newest_timed_pose = timed_pose_queue_.back();
  
  // 如果没有 IMU 且没有足够的里程计数据，则不再基于历史位姿推算，直接返回最新观测到的位姿
  // if (imu_data_.empty() && odometry_data_.size() < 2) {
  //   return newest_timed_pose.pose;
  // }

  CHECK_GE(time, newest_timed_pose.time);
  if (cached_extrapolated_pose_.time != time) {
    const double delta_t = common::ToSeconds(time - newest_timed_pose.time);
    if(delta_t > 1.0) {
      LOG(ERROR) << "ExtrapolatePose: Large time delta for extrapolation: "
                 << delta_t
                 << " seconds. Holding latest observed pose without advancing "
                    "the observation queue time.";
      cached_extrapolated_pose_ = TimedPose{time, newest_timed_pose.pose};
      return cached_extrapolated_pose_.pose; // 限制外推，同时不要污染真实观测时间
    }
    const Eigen::Vector3d translation_delta = ExtrapolateTranslation(time); // 平移量：里程计或者激光位姿
    const Eigen::Quaterniond rotation_delta =
        ExtrapolateRotation(time, extrapolation_imu_tracker_.get());        // 旋转量：imu
    const Eigen::Vector3d translation =
        translation_delta + newest_timed_pose.pose.translation();
    const Eigen::Quaterniond rotation =
        newest_timed_pose.pose.rotation() * rotation_delta;
    cached_extrapolated_pose_ =
        TimedPose{time, transform::Rigid3d{translation, rotation}};
  }
  return cached_extrapolated_pose_.pose;
}

Eigen::Quaterniond PoseExtrapolator::EstimateGravityOrientation(
    const common::Time time) {
  ImuTracker imu_tracker = *imu_tracker_;
  AdvanceImuTracker(time, &imu_tracker);
  return imu_tracker.orientation();
}

void PoseExtrapolator::UpdateVelocitiesFromPoses() {
  if (timed_pose_queue_.size() < 2) {
    // We need two poses to estimate velocities.
    return;
  }
  CHECK(!timed_pose_queue_.empty());
  const TimedPose& newest_timed_pose = timed_pose_queue_.back();
  const auto newest_time = newest_timed_pose.time;
  const TimedPose& oldest_timed_pose = timed_pose_queue_.front();
  const auto oldest_time = oldest_timed_pose.time;
  const double queue_delta = common::ToSeconds(newest_time - oldest_time);
  if (queue_delta < 0.001) {  // 1 ms
    LOG(WARNING) << "Queue too short for velocity estimation. Queue duration: "
                 << queue_delta << " ms";
    return;
  }
  const transform::Rigid3d& newest_pose = newest_timed_pose.pose;
  const transform::Rigid3d& oldest_pose = oldest_timed_pose.pose;
  linear_velocity_from_poses_ =
      (newest_pose.translation() - oldest_pose.translation()) / queue_delta;
  angular_velocity_from_poses_ =
      transform::RotationQuaternionToAngleAxisVector(
          oldest_pose.rotation().inverse() * newest_pose.rotation()) /
      queue_delta;
  // LOG_EVERY_N(INFO, 100) << "Velocity from poses: "
  //                        << "linear=" << linear_velocity_from_poses_.norm()
  //                        << " m/s, angular=" << angular_velocity_from_poses_.z()
  //                        << " rad/s";
}

void PoseExtrapolator::TrimImuData() {
  while (imu_data_.size() > 1 && !timed_pose_queue_.empty() &&
         imu_data_[1].time <= timed_pose_queue_.back().time) {
    imu_data_.pop_front();
  }
}

void PoseExtrapolator::TrimOdometryData() {
  while (odometry_data_.size() > 2 && !timed_pose_queue_.empty() &&
         odometry_data_[1].time <= timed_pose_queue_.back().time) {
    odometry_data_.pop_front();
  }
}

void PoseExtrapolator::AdvanceImuTracker(const common::Time time,
                                         ImuTracker* const imu_tracker) const {
  CHECK_GE(time, imu_tracker->time());
  if (imu_data_.empty() || time < imu_data_.front().time) {
    // There is no IMU data until 'time', so we advance the ImuTracker and use
    // the angular velocities from poses and fake gravity to help 2D stability.
    imu_tracker->Advance(time);
    imu_tracker->AddImuLinearAccelerationObservation(Eigen::Vector3d::UnitZ());
    imu_tracker->AddImuAngularVelocityObservation(
        odometry_data_.size() < 2 ? angular_velocity_from_poses_
                                  : angular_velocity_from_odometry_);
    return;
  }
  if (imu_tracker->time() < imu_data_.front().time) {
    // Advance to the beginning of 'imu_data_'.
    imu_tracker->Advance(imu_data_.front().time);
  }
  auto it = std::lower_bound(
      imu_data_.begin(), imu_data_.end(), imu_tracker->time(),
      [](const sensor::ImuData& imu_data, const common::Time& time) {
        return imu_data.time < time;
      });
  while (it != imu_data_.end() && it->time < time) {
    imu_tracker->Advance(it->time);
    imu_tracker->AddImuLinearAccelerationObservation(it->linear_acceleration);
    imu_tracker->AddImuAngularVelocityObservation(it->angular_velocity);
    ++it;
  }
  imu_tracker->Advance(time);
}

Eigen::Quaterniond PoseExtrapolator::ExtrapolateRotation(
    const common::Time time, ImuTracker* const imu_tracker) const {
  CHECK_GE(time, imu_tracker->time());
  AdvanceImuTracker(time, imu_tracker);
  const Eigen::Quaterniond last_orientation = imu_tracker_->orientation();
  return last_orientation.inverse() * imu_tracker->orientation();
}

Eigen::Vector3d PoseExtrapolator::ExtrapolateTranslation(common::Time time) {
  const TimedPose& newest_timed_pose = timed_pose_queue_.back();
  const double extrapolation_delta =
      common::ToSeconds(time - newest_timed_pose.time);
  if (odometry_data_.size() < 2) {
    return extrapolation_delta * linear_velocity_from_poses_;
  }
  Eigen::Vector3d translation_delta =
      extrapolation_delta * linear_velocity_from_odometry_;
  const double translation_norm = translation_delta.norm();
  if (!IsFiniteVector(translation_delta)) {
    LOG(WARNING) << "Ignoring non-finite odometry extrapolation delta: "
                 << translation_delta.transpose();
    return Eigen::Vector3d::Zero();
  }
  if (translation_norm > kMaxExtrapolatedTranslation) {
    translation_delta *= kMaxExtrapolatedTranslation / translation_norm;
    LOG(WARNING) << "Clamped odometry extrapolation delta from "
                 << translation_norm << "m to "
                 << kMaxExtrapolatedTranslation << "m.";
  }
  return translation_delta;
}

}  // namespace mapping
}  // namespace cartographer
