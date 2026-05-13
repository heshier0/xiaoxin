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

#include <map>
#include <string>

#include "cartographer/io/proto_stream.h"
#include "cartographer/io/proto_stream_deserializer.h"
#include "cartographer/io/submap_painter.h"
#include "cartographer/mapping/2d/probability_grid.h"
#include "cartographer/mapping/2d/submap_2d.h"
#include "cartographer/mapping/3d/submap_3d.h"
#include "cartographer/mapping/proto/pose_graph.pb.h"
#include "cartographer/mapping/proto/serialization.pb.h"
#include "cartographer/mapping/proto/submap.pb.h"
#include "cartographer/mapping/proto/trajectory_builder_options.pb.h"
#include "cartographer_ros/ros_map.h"
#include "cartographer_ros/submap.h"
#include "gflags/gflags.h"
#include "glog/logging.h"

#include "cartographer_ros/pbstream_to_ros_map.h"


namespace cartographer_ros {


bool SaveRosMap(const std::string& pbstream_filename, const std::string& map_filestem,
                const double resolution) {
  try {
    LOG(INFO) << "Opening pbstream file: " << pbstream_filename;
    ::cartographer::io::ProtoStreamReader reader(pbstream_filename);
    ::cartographer::io::ProtoStreamDeserializer deserializer(&reader);

    const auto& pose_graph = deserializer.pose_graph();
    LOG(INFO) << "Pose graph loaded. Trajectories: " << pose_graph.trajectory_size();

    LOG(INFO) << "Loading submap slices from serialized data.";
    std::map<::cartographer::mapping::SubmapId, ::cartographer::io::SubmapSlice>
        submap_slices;
    ::cartographer::mapping::proto::SerializedData proto;
    int submap_count = 0;
    while (deserializer.ReadNextSerializedData(&proto)) {
      if (proto.has_submap()) {
        const auto& submap = proto.submap();
        const ::cartographer::mapping::SubmapId id{
            submap.submap_id().trajectory_id(),
            submap.submap_id().submap_index()};
        
        // Ensure the trajectory exists in the pose graph
        if (id.trajectory_id >= pose_graph.trajectory_size()) {
          LOG(WARNING) << "Submap trajectory_id " << id.trajectory_id 
                       << " out of bounds for pose_graph trajectories " << pose_graph.trajectory_size();
          continue;
        }
        
        // Ensure the submap exists in the trajectory
        if (id.submap_index >= pose_graph.trajectory(id.trajectory_id).submap_size()) {
          LOG(WARNING) << "Submap index " << id.submap_index 
                       << " out of bounds for trajectory " << id.trajectory_id;
          continue;
        }

        const ::cartographer::transform::Rigid3d global_submap_pose =
            ::cartographer::transform::ToRigid3(
                pose_graph.trajectory(id.trajectory_id)
                    .submap(id.submap_index)
                    .pose());
        FillSubmapSlice(global_submap_pose, submap, &submap_slices[id]);
        submap_count++;
      }
    }
    
    LOG(INFO) << "Found " << submap_count << " submaps in pbstream.";
    if (submap_count == 0) {
      LOG(ERROR) << "No submaps found in pbstream. Cannot generate map.";
      return false;
    }

    if (!reader.eof()) {
      LOG(ERROR) << "Failed to read all data from " << pbstream_filename;
      return false;
    }

    LOG(INFO) << "Generating combined map image from submap slices at resolution " << resolution;
    auto result =
        ::cartographer::io::PaintSubmapSlices(submap_slices, resolution);

    if (result.surface == nullptr) {
      LOG(ERROR) << "Failed to paint submap slices (null surface).";
      return false;
    }

    std::string pgm_path = map_filestem + ".pgm";
    LOG(INFO) << "Writing PGM to: " << pgm_path;
    ::cartographer::io::StreamFileWriter pgm_writer(pgm_path);

    ::cartographer::io::Image image(std::move(result.surface));
    LOG(INFO) << "Image dimensions: " << image.width() << "x" << image.height();
    
    if (image.width() == 0 || image.height() == 0) {
      LOG(ERROR) << "Generated image has zero dimensions.";
      return false;
    }

    WritePgm(image, resolution, &pgm_writer);
    LOG(INFO) << "write pgm finish.";

    const Eigen::Vector2d origin(
        -result.origin.x() * resolution,
        (result.origin.y() - image.height()) * resolution);

    std::string yaml_path = map_filestem + ".yaml";
    LOG(INFO) << "Writing YAML to: " << yaml_path;
    ::cartographer::io::StreamFileWriter yaml_writer(yaml_path);
    
    // Extract filename from pgm_path to use a relative path in YAML
    std::string pgm_filename = pgm_path;
    size_t last_slash = pgm_path.find_last_of('/');
    if (last_slash != std::string::npos) {
      pgm_filename = pgm_path.substr(last_slash + 1);
    }

    WriteYaml(resolution, origin, pgm_filename, &yaml_writer);
    LOG(INFO) << "write yaml finish.";
    return true;
  } catch (const std::exception& e) {
    LOG(ERROR) << "Exception in SaveRosMap: " << e.what();
    return false;
  } catch (...) {
    LOG(ERROR) << "Unknown exception in SaveRosMap";
    return false;
  }
}


}  // namespace cartographer_ros

// int main(int argc, char** argv) {
//   FLAGS_alsologtostderr = true;
//   google::InitGoogleLogging(argv[0]);
//   google::ParseCommandLineFlags(&argc, &argv, true);

//   CHECK(!FLAGS_pbstream_filename.empty()) << "-pbstream_filename is missing.";
//   CHECK(!FLAGS_map_filestem.empty()) << "-map_filestem is missing.";

//   ::cartographer_ros::SaveRosMap(FLAGS_pbstream_filename, FLAGS_map_filestem,
//                           FLAGS_resolution);
// }
