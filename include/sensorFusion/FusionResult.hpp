#pragma once

#include "Projection.hpp"
#include "types.hpp"

#include <cstdint>
#include <memory>
#include <vector>

// Everything the fusion thread produced from one LiDAR frame.
struct FusionResult {
    uint64_t lidar_timestamp_ns = 0;

    // Camera frame paired with this scan, nullptr if none was close enough in time.
    std::shared_ptr<const DetectionFrame> detections;
    int64_t camera_offset_ns = 0; // Camera timestamp minus LiDAR timestamp, 0 if unpaired

    std::vector<ProjectedPoint> projected; // LiDAR points that land on the camera image

    // Pipeline health, for logging
    uint64_t skipped_lidar_frames = 0; // Arrived while fusion was busy and were never processed
    size_t input_points = 0;
    double camera_wait_ms = 0;  // Time spent waiting for a camera frame from after the scan
    double processing_ms = 0;   // Time spent on the frame itself
};
