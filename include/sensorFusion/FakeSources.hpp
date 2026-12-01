#pragma once

#include "Sources.hpp"

#include <chrono>
#include <cstdint>
#include <random>

// Stand-ins for the real sensors, at real rates, until the ROS2 bridge and the camera
// shared memory land. Timestamps come from the local steady clock; real sources must
// stamp with sensor (PTP) time instead.

uint64_t nowNs();

struct FakeLidarConfig {
    double rateHz = 10;
    uint32_t rows = 128;
    uint32_t cols = 2048;
};

// A 360 degree scan of a wall 10 m away, with some empty returns (0, 0, 0).
class FakeLidarSource : public LidarSource {
public:
    explicit FakeLidarSource(FakeLidarConfig config = {});
    std::shared_ptr<const LidarFrame> next(const StopSignal& stop) override;

private:
    FakeLidarConfig config;
    std::vector<Point3D> scan;
    std::chrono::steady_clock::time_point nextTick;
};

struct FakeCameraConfig {
    double rateHz = 30;
    std::chrono::milliseconds latency{15}; // Capture to delivery delay
    std::chrono::milliseconds jitter{3};   // Random timestamp error, +-
    std::chrono::milliseconds stopAfter{0}; // Simulates the camera dying, 0 = never
    unsigned seed = 1;
};

// One cone-sized box per frame, stamped with its capture time (before the delivery delay).
class FakeCameraSource : public CameraSource {
public:
    explicit FakeCameraSource(FakeCameraConfig config = {});
    std::shared_ptr<const DetectionFrame> next(const StopSignal& stop) override;

private:
    FakeCameraConfig config;
    std::mt19937 rng;
    std::chrono::steady_clock::time_point start;
    std::chrono::steady_clock::time_point nextTick;
};

// Prints a pipeline health summary about once a second.
class LoggingSink : public ResultSink {
public:
    void publish(const FusionResult& result) override;

private:
    std::chrono::steady_clock::time_point windowStart = std::chrono::steady_clock::now();
    int results = 0;
    int paired = 0;
    uint64_t skipped = 0;
    double processingTotal = 0;
    double processingMax = 0;
    double cameraWaitTotal = 0;
    double offsetTotal = 0;
    size_t projectedTotal = 0;
};
