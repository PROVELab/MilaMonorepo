#include "sensorFusion/FakeSources.hpp"
#include "sensorFusion/Pipeline.hpp"

#include <gtest/gtest.h>

#include <chrono>
#include <cstdlib>
#include <mutex>
#include <thread>
#include <vector>

using namespace std::chrono_literals;

namespace {

struct Received {
    FusionResult result;
    uint64_t receivedNs;
};

class CollectingSink : public ResultSink {
public:
    void publish(const FusionResult& result) override {
        std::lock_guard<std::mutex> lock(mutex);
        received.push_back({result, nowNs()});
    }
    std::vector<Received> snapshot() {
        std::lock_guard<std::mutex> lock(mutex);
        return received;
    }

private:
    std::mutex mutex;
    std::vector<Received> received;
};

// Small scans keep the tests fast, also under ThreadSanitizer
FakeLidarConfig smallLidar() {
    FakeLidarConfig config;
    config.rows = 16;
    config.cols = 256;
    return config;
}

double millisecondsOf(int64_t ns) {
    return ns / 1e6;
}

} // namespace

TEST(Pipeline, RunsAtLidarRateAndPairsCamera) {
    FakeLidarSource lidar(smallLidar());
    FakeCameraSource camera;
    CollectingSink sink;
    {
        Pipeline pipeline(lidar, camera, sink);
        pipeline.start();
        std::this_thread::sleep_for(1050ms);
    }
    const auto results = sink.snapshot();
    EXPECT_GE(results.size(), 8u);
    EXPECT_LE(results.size(), 12u);
    for (size_t i = 1; i < results.size(); ++i) { // The first scan can arrive before any camera frame
        const auto& r = results[i].result;
        ASSERT_TRUE(r.detections) << "result " << i << " unpaired";
        // 30 Hz camera: the closest frame is at most half a period (17 ms) away, plus 3 ms jitter
        EXPECT_LE(std::abs(millisecondsOf(r.camera_offset_ns)), 25.0) << "result " << i;
        EXPECT_EQ(r.skipped_lidar_frames, 0u);
    }
}

TEST(Pipeline, EmptyReturnsAreDropped) {
    FakeLidarSource lidar(smallLidar()); // Contains (0, 0, 0) no-returns
    FakeCameraSource camera;
    CollectingSink sink;
    {
        Pipeline pipeline(lidar, camera, sink);
        pipeline.start();
        std::this_thread::sleep_for(250ms);
    }
    const auto results = sink.snapshot();
    ASSERT_FALSE(results.empty());
    for (const auto& received : results) {
        EXPECT_FALSE(received.result.projected.empty());
        for (const auto& p : received.result.projected) {
            ASSERT_GT(p.lidar_range, 0.5f);
        }
    }
}

TEST(Pipeline, CameraDiesFusionContinues) {
    FakeLidarSource lidar(smallLidar());
    FakeCameraConfig cameraConfig;
    cameraConfig.stopAfter = 300ms;
    FakeCameraSource camera(cameraConfig);
    CollectingSink sink;
    {
        Pipeline pipeline(lidar, camera, sink);
        pipeline.start();
        std::this_thread::sleep_for(1250ms);
    }
    const auto results = sink.snapshot();
    ASSERT_GE(results.size(), 10u); // Still running at 10 Hz
    EXPECT_TRUE(results[1].result.detections);  // Paired while the camera was alive
    for (size_t i = results.size() - 5; i < results.size(); ++i) {
        EXPECT_FALSE(results[i].result.detections) << "old camera frames must not be paired with new scans";
    }
}

TEST(Pipeline, SlowFusionSkipsFramesInsteadOfFallingBehind) {
    FakeLidarSource lidar(smallLidar());
    FakeCameraSource camera;
    CollectingSink sink;
    FusionConfig config;
    config.extraProcessingDelay = 250ms;
    {
        Pipeline pipeline(lidar, camera, sink, config);
        pipeline.start();
        std::this_thread::sleep_for(1600ms);
    }
    const auto results = sink.snapshot();
    ASSERT_GE(results.size(), 4u);
    uint64_t skipped = 0;
    for (const auto& received : results) {
        skipped += received.result.skipped_lidar_frames;
        // Each result is about a fresh scan: at most one LiDAR period old when picked up,
        // plus the camera wait and the processing. A queue would make this grow every frame.
        const double age = millisecondsOf(received.receivedNs - received.result.lidar_timestamp_ns);
        EXPECT_LT(age, 100 + 20 + 250 + 50) << "result is " << age << " ms old";
    }
    EXPECT_GE(skipped, 6u);
}

TEST(Pipeline, StopsQuickly) {
    FakeLidarSource lidar(smallLidar());
    FakeCameraSource camera;
    CollectingSink sink;
    Pipeline pipeline(lidar, camera, sink);
    pipeline.start();
    std::this_thread::sleep_for(300ms);
    const auto start = std::chrono::steady_clock::now();
    pipeline.stop();
    EXPECT_LT(std::chrono::steady_clock::now() - start, 200ms);
}

TEST(Pipeline, StopsQuicklyEvenMidFrame) {
    FakeLidarSource lidar(smallLidar());
    FakeCameraSource camera;
    CollectingSink sink;
    FusionConfig config;
    config.extraProcessingDelay = 5s; // Fusion is busy when stop arrives
    Pipeline pipeline(lidar, camera, sink, config);
    pipeline.start();
    std::this_thread::sleep_for(300ms);
    const auto start = std::chrono::steady_clock::now();
    pipeline.stop();
    EXPECT_LT(std::chrono::steady_clock::now() - start, 200ms);
}

TEST(Pipeline, RepeatedStartStopDoesNotDeadlock) {
    for (int i = 0; i < 20; ++i) {
        FakeLidarSource lidar(smallLidar());
        FakeCameraSource camera;
        CollectingSink sink;
        Pipeline pipeline(lidar, camera, sink);
        pipeline.start();
        std::this_thread::sleep_for(std::chrono::milliseconds(i % 4 * 15)); // Stop at different points
        pipeline.stop();
    }
}
