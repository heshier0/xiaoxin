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

#include <vector>

#include "cartographer/mapping/id.h"
#include "cartographer/mapping/internal/testing/fake_trimmable.h"
#include "gtest/gtest.h"

namespace cartographer {
namespace mapping {
namespace {

TEST(PureLocalizationTrimmerTest, PostponesWithoutFrozenMapAnchors) {
  const int kTrajectoryId = 42;
  PureLocalizationTrimmer trimmer(kTrajectoryId, 15);
  testing::FakeTrimmable fake_pose_graph(kTrajectoryId, 17);
  trimmer.Trim(&fake_pose_graph);

  EXPECT_TRUE(fake_pose_graph.trimmed_submaps().empty());
}

TEST(PureLocalizationTrimmerTest, TrimsOneSubmapWhenRecentWindowIsAnchored) {
  const int kTrajectoryId = 42;
  const int kFrozenTrajectoryId = 0;
  PureLocalizationTrimmer trimmer(kTrajectoryId, 15);
  testing::FakeTrimmable fake_pose_graph(kTrajectoryId, 17);
  fake_pose_graph.set_frozen(kFrozenTrajectoryId);

  auto* constraints = fake_pose_graph.mutable_constraints();
  for (int node_index = 0; node_index < 3; ++node_index) {
    const NodeId node_id{kTrajectoryId, node_index};
    constraints->push_back(PoseGraphInterface::Constraint{
        SubmapId{kTrajectoryId, 16}, node_id,
        {transform::Rigid3d::Identity(), 1., 1.},
        PoseGraphInterface::Constraint::INTRA_SUBMAP});
    constraints->push_back(PoseGraphInterface::Constraint{
        SubmapId{kFrozenTrajectoryId, node_index}, node_id,
        {transform::Rigid3d::Identity(), 1., 1.},
        PoseGraphInterface::Constraint::INTER_SUBMAP});
  }

  // r3.2 requires the retained localization window to remain stable across
  // several pose-graph optimizations before an old anchor is retired.
  trimmer.Trim(&fake_pose_graph);
  trimmer.Trim(&fake_pose_graph);
  trimmer.Trim(&fake_pose_graph);
  EXPECT_TRUE(fake_pose_graph.trimmed_submaps().empty());
  trimmer.Trim(&fake_pose_graph);

  const auto trimmed_submaps = fake_pose_graph.trimmed_submaps();
  ASSERT_EQ(1, trimmed_submaps.size());
  EXPECT_EQ((SubmapId{kTrajectoryId, 0}), trimmed_submaps[0]);
}

}  // namespace
}  // namespace mapping
}  // namespace cartographer
