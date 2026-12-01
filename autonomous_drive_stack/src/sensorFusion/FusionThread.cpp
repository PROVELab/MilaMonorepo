#include "sensorFusion/FusionThread.hpp"

#include <cstdlib>
#include <memory>

static double millisecondsSince(std::chrono::steady_clock::time_point start) {
    return std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - start).count();
}

void runFusionThread(FusionBuffers& buffers, const FusionConfig& config) {
    std::uint64_t lastLidar = 0;
    while (true) {
        std::uint64_t skipped = 0;
        // Newest scan only: if fusion fell behind, older scans are skipped, not queued
        const auto frame = buffers.lidarFrames.waitForNewer(lastLidar, buffers.stop, &skipped);
        if (!frame) {
            break; // Stop requested
        }
        auto result = std::make_shared<FusionResult>();
        result->lidar_timestamp_ns = frame->timestamp_ns;
        result->skipped_lidar_frames = skipped;
        result->input_points = frame->points.size();

        // Pair with the closest camera frame. The newest one may have been captured before the scan
        // even though a closer one is still on its way, so give it a moment to arrive.
        const auto waitStart = std::chrono::steady_clock::now();
        buffers.cameraFrames.waitForTimestamp(frame->timestamp_ns, config.maxCameraWait, buffers.stop);
        result->camera_wait_ms = millisecondsSince(waitStart);
        if (auto camera = buffers.cameraFrames.closestTo(frame->timestamp_ns)) {
            const int64_t offset = static_cast<int64_t>(camera->timestamp_ns) - static_cast<int64_t>(frame->timestamp_ns);
            if (std::llabs(offset) <= std::chrono::nanoseconds(config.maxCameraGap).count()) {
                result->detections = std::move(camera);
                result->camera_offset_ns = offset;
            }
        }

        const auto processStart = std::chrono::steady_clock::now();
        // Drop empty returns, otherwise they all project onto one pixel as a fake object at the camera
        std::vector<Point3D> points;
        points.reserve(frame->points.size());
        const float minRangeSquared = config.minRange * config.minRange;
        for (const auto& p : frame->points) {
            if (p.x * p.x + p.y * p.y + p.z * p.z > minRangeSquared) {
                points.push_back(p);
            }
        }
        result->projected = projectCloud(points, config.camera, config.lidarToCamera);

        // Later: mask, segmentation and classification using result->detections

        if (config.extraProcessingDelay.count() > 0) {
            buffers.stop.sleepFor(config.extraProcessingDelay);
        }
        result->processing_ms = millisecondsSince(processStart);
        buffers.results.push(std::move(result));
    }
}
