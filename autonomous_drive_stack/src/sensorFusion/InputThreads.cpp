#include "sensorFusion/InputThreads.hpp"

#include <chrono>

void runLidarInput(FusionBuffers& buffers, LidarSource& source) {
    while (!buffers.stop.stopRequested()) {
        // Blocks until the next scan, returns nullptr on timeout or stop
        if (auto frame = source.next(buffers.stop)) {
            buffers.lidarFrames.push(std::move(frame));
        }
    }
}

void runCameraInput(FusionBuffers& buffers, CameraSource& source) {
    while (!buffers.stop.stopRequested()) {
        // Blocks until the next frame, returns nullptr on timeout or stop
        if (auto frame = source.next(buffers.stop)) {
            buffers.cameraFrames.push(std::move(frame));
        }
    }
}

bool SharedMemoryCameraSource::initialize() {
    return memory.initialize();
}

std::shared_ptr<const DetectionFrame> SharedMemoryCameraSource::next(const StopSignal& stop) {
    using namespace std::chrono_literals;
    const auto giveUp = std::chrono::steady_clock::now() + 100ms;
    while (std::chrono::steady_clock::now() < giveUp) {
        if (auto frame = memory.readLatest(); frame && frame->timestamp_ns != lastTimestampNs) {
            lastTimestampNs = frame->timestamp_ns;
            return std::make_shared<const DetectionFrame>(std::move(*frame));
        }
        if (!stop.sleepFor(2ms)) { // Poll interval, well under a 33 ms camera frame
            return nullptr;
        }
    }
    return nullptr; // Timeout, lets the caller re-check stop
}
