#pragma once

#include "FusionBuffers.hpp"
#include "Projection.hpp"

#include <chrono>

// Placeholder until calibrated: lidar x forward / y left / z up, camera x right / y down / z forward,
// camera 0.6 m behind and 0.2 m above the lidar. Translation = -rotation * camera position in lidar frame.
inline RigidTransform placeholderLidarToCamera() {
    RigidTransform transform;
    transform.rotation << 0, -1,  0,
                          0,  0, -1,
                          1,  0,  0;
    transform.translation = -transform.rotation * Eigen::Vector3d(-0.6, 0, 0.2);
    return transform;
}

struct FusionConfig {
    CameraCalibration camera{960, 960, 960, 540, 1920, 1080}; // Placeholder until calibrated
    RigidTransform lidarToCamera = placeholderLidarToCamera();

    // Pair a scan with a camera frame only if their timestamps are this close
    std::chrono::milliseconds maxCameraGap{50};
    // Camera frames arrive late; wait up to this long for one captured after the scan,
    // so the closest frame isn't missed just because it hasn't been delivered yet
    std::chrono::milliseconds maxCameraWait{20};
    // Points closer than this are empty returns (Ouster reports them near the origin) or the car itself
    float minRange = 0.5f;

    // Test hook: extra time per frame, to simulate slow processing
    std::chrono::milliseconds extraProcessingDelay{0};
};

// Fusion thread: waits for each new scan, pairs it with the closest camera frame,
// projects it (projectCloud) and pushes the result to buffers.results until stopped.
void runFusionThread(FusionBuffers& buffers, const FusionConfig& config);
