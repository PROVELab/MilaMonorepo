#include "sensorFusion/FakeSources.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>

uint64_t nowNs() {
    return std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::steady_clock::now().time_since_epoch()
    ).count();
}

static std::chrono::steady_clock::duration periodOf(double rateHz) {
    return std::chrono::duration_cast<std::chrono::steady_clock::duration>(
        std::chrono::duration<double>(1.0 / rateHz));
}

FakeLidarSource::FakeLidarSource(FakeLidarConfig config)
    : config(config), nextTick(std::chrono::steady_clock::now()) {
    const double pi = std::acos(-1.0);
    const double verticalFov = 45.0 * pi / 180.0;
    scan.reserve(static_cast<size_t>(config.rows) * config.cols);
    for (uint32_t row = 0; row < config.rows; ++row) {
        const double elevation = verticalFov / 2 - verticalFov * row / std::max(config.rows - 1, 1u);
        for (uint32_t col = 0; col < config.cols; ++col) {
            if (row % 16 == 0 && col % 64 == 0) {
                scan.push_back({0, 0, 0}); // No return
                continue;
            }
            const double azimuth = pi - 2 * pi * (col + 0.5) / config.cols;
            const double range = 10.0;
            scan.push_back({static_cast<float>(range * std::cos(elevation) * std::cos(azimuth)),
                            static_cast<float>(range * std::cos(elevation) * std::sin(azimuth)),
                            static_cast<float>(range * std::sin(elevation))});
        }
    }
}

std::shared_ptr<const LidarFrame> FakeLidarSource::next(const StopSignal& stop) {
    nextTick += periodOf(config.rateHz);
    if (!stop.sleepUntil(nextTick)) {
        return nullptr;
    }
    auto frame = std::make_shared<LidarFrame>();
    frame->timestamp_ns = nowNs();
    frame->points = scan; // Scan order: points[row * cols + col], row 0 = top beam
    return frame;
}

FakeCameraSource::FakeCameraSource(FakeCameraConfig config)
    : config(config), rng(config.seed), start(std::chrono::steady_clock::now()), nextTick(start) {}

std::shared_ptr<const DetectionFrame> FakeCameraSource::next(const StopSignal& stop) {
    nextTick += periodOf(config.rateHz);
    if (!stop.sleepUntil(nextTick)) {
        return nullptr;
    }
    if (config.stopAfter.count() > 0 && std::chrono::steady_clock::now() - start > config.stopAfter) {
        return nullptr; // Camera has died, keep returning nothing
    }
    std::uniform_int_distribution<int64_t> jitter(
        -std::chrono::nanoseconds(config.jitter).count(), std::chrono::nanoseconds(config.jitter).count());
    auto frame = std::make_shared<DetectionFrame>();
    frame->timestamp_ns = nowNs() - std::chrono::nanoseconds(config.latency).count() + jitter(rng);
    frame->camera_id = 0;
    frame->detections.push_back({0, 0.8f, 900, 500, 1000, 600});
    return frame;
}

void LoggingSink::publish(const FusionResult& result) {
    ++results;
    skipped += result.skipped_lidar_frames;
    processingTotal += result.processing_ms;
    processingMax = std::max(processingMax, result.processing_ms);
    cameraWaitTotal += result.camera_wait_ms;
    projectedTotal += result.projected.size();
    if (result.detections) {
        ++paired;
        offsetTotal += std::abs(result.camera_offset_ns) / 1e6;
    }

    const auto now = std::chrono::steady_clock::now();
    const double seconds = std::chrono::duration<double>(now - windowStart).count();
    if (seconds < 1.0) {
        return;
    }
    std::printf("fusion: %.1f Hz | processing mean %.1f ms, max %.1f ms | camera wait mean %.1f ms | "
                "paired %d/%d, mean |offset| %.1f ms | skipped lidar frames %llu | %zu projected points/frame\n",
                results / seconds, processingTotal / results, processingMax, cameraWaitTotal / results,
                paired, results, paired ? offsetTotal / paired : 0.0,
                static_cast<unsigned long long>(skipped), projectedTotal / results);
    std::fflush(stdout);
    *this = LoggingSink();
}
