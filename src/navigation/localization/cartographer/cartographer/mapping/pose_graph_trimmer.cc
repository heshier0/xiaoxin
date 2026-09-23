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

#include "cartographer/mapping/pose_graph_trimmer.h"

#include <set>

#include "glog/logging.h"
#include "cartographer/transform/transform.h"

namespace cartographer {
namespace mapping {

PureLocalizationTrimmer::PureLocalizationTrimmer(const int trajectory_id,
                                                 const int num_submaps_to_keep)
    : trajectory_id_(trajectory_id), num_submaps_to_keep_(num_submaps_to_keep) {
  CHECK_GE(num_submaps_to_keep, 3);
}

// Pure localization must not throw away the last reliable map anchors faster
// than new anchors are established.  The old implementation trimmed every
// excess submap in one optimization cycle.  On xiaoxin this could remove
// hundreds of constraints at once and was observed together with 0.6~0.7 m
// map-pose jumps.
void PureLocalizationTrimmer::Trim(Trimmable* const pose_graph) {
  auto submap_ids = pose_graph->GetSubmapIds(trajectory_id_);

  // A finished trajectory is no longer used for live localization, so keep
  // the original cleanup behavior and remove all of its remaining submaps.
  if (pose_graph->IsFinished(trajectory_id_)) {
    for (const auto& submap_id : submap_ids) {
      pose_graph->MarkSubmapAsTrimmed(submap_id);
    }
    finished_ = true;
    return;
  }

  if (submap_ids.size() <= static_cast<std::size_t>(num_submaps_to_keep_)) {
    return;
  }

  // Stability gate: compare the optimized global pose of the oldest submap
  // that would remain after trimming. If that retained window is still being
  // corrected appreciably, trimming now can remove historical constraints
  // while the graph has not settled yet. Require several consecutive stable
  // optimization cycles before retiring another old submap.
  const SubmapId stability_id =
      *(submap_ids.end() - num_submaps_to_keep_);
  const auto optimized_submaps = pose_graph->GetOptimizedSubmapData();
  if (!optimized_submaps.Contains(stability_id)) {
    stable_optimization_cycles_ = 0;
    has_stability_reference_ = false;
    LOG_EVERY_N(WARNING, 20)
        << "PureLocalizationTrimmer postponed for trajectory "
        << trajectory_id_ << ": no optimized pose for retained reference "
        << stability_id;
    return;
  }

  const transform::Rigid3d current_reference_pose =
      optimized_submaps.at(stability_id).pose;
  constexpr double kMaxStableTranslationMeters = 0.08;
  constexpr double kMaxStableRotationRadians = 0.04;
  constexpr int kRequiredStableOptimizationCycles = 3;

  double stability_translation = 0.;
  double stability_rotation = 0.;
  if (!has_stability_reference_ ||
      stability_reference_submap_ != stability_id) {
    stability_reference_submap_ = stability_id;
    stability_reference_pose_ = current_reference_pose;
    has_stability_reference_ = true;
    stable_optimization_cycles_ = 0;
  } else {
    const transform::Rigid3d correction =
        stability_reference_pose_.inverse() * current_reference_pose;
    stability_translation = correction.translation().norm();
    stability_rotation = transform::GetAngle(correction);
    stability_reference_pose_ = current_reference_pose;
    if (stability_translation <= kMaxStableTranslationMeters &&
        stability_rotation <= kMaxStableRotationRadians) {
      ++stable_optimization_cycles_;
    } else {
      stable_optimization_cycles_ = 0;
    }
  }

  if (stable_optimization_cycles_ < kRequiredStableOptimizationCycles) {
    LOG_EVERY_N(INFO, 10)
        << "PureLocalizationTrimmer stability gate postpones trajectory "
        << trajectory_id_ << ": reference=" << stability_id
        << " correction=" << stability_translation << "m/"
        << stability_rotation << "rad stable_cycles="
        << stable_optimization_cycles_ << "/"
        << kRequiredStableOptimizationCycles;
    return;
  }

  // Build the set of nodes that belong to the retained localization window.
  // Only nodes in this recent window are allowed to prove that the live
  // trajectory is still anchored to the frozen map.
  std::set<SubmapId> retained_submaps;
  for (auto it = submap_ids.end() - num_submaps_to_keep_;
       it != submap_ids.end(); ++it) {
    retained_submaps.insert(*it);
  }

  const auto& constraints = pose_graph->GetConstraints();
  std::set<NodeId> retained_nodes;
  for (const auto& constraint : constraints) {
    if (constraint.tag != PoseGraphInterface::Constraint::INTRA_SUBMAP) {
      continue;
    }
    if (constraint.node_id.trajectory_id != trajectory_id_ ||
        constraint.submap_id.trajectory_id != trajectory_id_) {
      continue;
    }
    if (retained_submaps.count(constraint.submap_id) != 0) {
      retained_nodes.insert(constraint.node_id);
    }
  }

  int frozen_anchor_constraints = 0;
  std::set<NodeId> anchored_nodes;
  std::set<SubmapId> frozen_anchor_submaps;
  for (const auto& constraint : constraints) {
    if (constraint.tag != PoseGraphInterface::Constraint::INTER_SUBMAP ||
        constraint.node_id.trajectory_id != trajectory_id_ ||
        retained_nodes.count(constraint.node_id) == 0 ||
        constraint.submap_id.trajectory_id == trajectory_id_ ||
        !pose_graph->IsFrozen(constraint.submap_id.trajectory_id)) {
      continue;
    }
    ++frozen_anchor_constraints;
    anchored_nodes.insert(constraint.node_id);
    frozen_anchor_submaps.insert(constraint.submap_id);
  }

  // Three independent recent nodes anchored to the frozen map is deliberately
  // conservative.  If the corridor is weakly constrained we prefer temporary
  // graph growth over deleting the only trustworthy global anchor.
  constexpr int kMinFrozenAnchorConstraints = 3;
  constexpr int kMinAnchoredNodes = 3;
  const bool anchors_ready =
      frozen_anchor_constraints >= kMinFrozenAnchorConstraints &&
      anchored_nodes.size() >= static_cast<std::size_t>(kMinAnchoredNodes);
  if (!anchors_ready) {
    LOG_EVERY_N(WARNING, 20)
        << "PureLocalizationTrimmer postponed for trajectory "
        << trajectory_id_ << ": submaps=" << submap_ids.size()
        << " keep=" << num_submaps_to_keep_
        << " recent_nodes=" << retained_nodes.size()
        << " frozen_anchor_constraints=" << frozen_anchor_constraints
        << " anchored_nodes=" << anchored_nodes.size()
        << " frozen_anchor_submaps=" << frozen_anchor_submaps.size();
    return;
  }

  // Trim at most one submap after each optimization.  This prevents a single
  // optimization cycle from deleting hundreds of constraints and gives the
  // graph a chance to settle before another anchor is retired.
  const SubmapId trim_id = submap_ids.front();
  LOG(INFO) << "PureLocalizationTrimmer trimming one submap " << trim_id
            << " for trajectory " << trajectory_id_
            << " (submaps=" << submap_ids.size()
            << ", keep=" << num_submaps_to_keep_
            << ", frozen_anchor_constraints=" << frozen_anchor_constraints
            << ", anchored_nodes=" << anchored_nodes.size()
            << ", frozen_anchor_submaps=" << frozen_anchor_submaps.size()
            << ")";
  pose_graph->MarkSubmapAsTrimmed(trim_id);
  stable_optimization_cycles_ = 0;
  has_stability_reference_ = false;
}

bool PureLocalizationTrimmer::IsFinished() { return finished_; }

}  // namespace mapping
}  // namespace cartographer
