#pragma once

#include "prove/grid_builder.hpp"

#include <cstdint>
#include <limits>
#include <string>
#include <utility>
#include <vector>

namespace prove::planning {

// These transport-independent types mirror the relevant ROS Detection3D fields.
// All timestamps must use the same clock (including simulation time).
struct DetectionTime { std::int32_t sec = 0; std::uint32_t nanosec = 0; };
struct DetectionHeader { std::string frame_id; DetectionTime stamp; };
struct Vector3 { double x = 0, y = 0, z = 0; };
struct Quaternion { double x = 0, y = 0, z = 0, w = 0; };
struct DetectionHypothesis { std::string class_id; double score = 0; };
struct DetectionBox3D {
    DetectionHeader header;
    Vector3 center;
    Quaternion orientation;
    Vector3 size; // Full dimensions in meters, in the box's local axes.
    std::string id;
    std::vector<DetectionHypothesis> hypotheses;
};
struct DetectionBatch {
    DetectionHeader header;
    std::vector<DetectionBox3D> detections;
};

struct DetectionTiming {
    DetectionTime now;
    // Set these explicitly for the system and clock; no update rate is assumed.
    double max_age_seconds = std::numeric_limits<double>::quiet_NaN();
    double max_future_seconds = std::numeric_limits<double>::quiet_NaN();
    double max_snapshot_skew_seconds = std::numeric_limits<double>::quiet_NaN();
};

// Overlay projected, oriented 3D boxes onto a separately supplied base grid.
// snapshot_header identifies the common ground-aligned grid/pose frame and
// time. All box and array headers must already be in that frame; no coordinate
// transforms or tracking are performed. The input base must represent verified
// boundaries and known/unknown space; detections cannot establish free space.
// Invalid, stale, unsynchronized or mismatched input fails with an empty grid.
GridBuildResult overlayDetections3D(const OccupancyGrid& base,
                                    const DetectionHeader& snapshot_header,
                                    const DetectionBatch& batch,
                                    const DetectionTiming& timing);

// This template copies the matching fields directly from a ROS 2
// vision_msgs::msg::Detection3DArray without making the core depend on ROS.
// It does not transform frames, validate freshness, or subscribe to a topic.
template<class VisionDetectionArray>
DetectionBatch fromVisionDetection3DArray(const VisionDetectionArray& message) {
    DetectionBatch batch;
    batch.header = {message.header.frame_id, {message.header.stamp.sec, message.header.stamp.nanosec}};
    batch.detections.reserve(message.detections.size());
    for (const auto& detection : message.detections) {
        DetectionBox3D box;
        box.header = {detection.header.frame_id, {detection.header.stamp.sec, detection.header.stamp.nanosec}};
        const auto& pose = detection.bbox.center;
        box.center = {pose.position.x, pose.position.y, pose.position.z};
        box.orientation = {pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w};
        box.size = {detection.bbox.size.x, detection.bbox.size.y, detection.bbox.size.z};
        box.id = detection.id;
        box.hypotheses.reserve(detection.results.size());
        for (const auto& result : detection.results)
            box.hypotheses.push_back({result.hypothesis.class_id, result.hypothesis.score});
        batch.detections.push_back(std::move(box));
    }
    return batch;
}

}  // namespace prove::planning
