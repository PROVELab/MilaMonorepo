#pragma once

#include "FusionBuffers.hpp"
#include "FusionThread.hpp"
#include "Sources.hpp"

#include <thread>

// Owns the four fusion threads: LiDAR input, camera input, fusion, output.
// The sources and sink must outlive the pipeline.
class Pipeline {
public:
    Pipeline(LidarSource& lidar, CameraSource& camera, ResultSink& sink, FusionConfig config = {});
    ~Pipeline(); // Stops and joins if still running

    Pipeline(const Pipeline&) = delete;
    Pipeline& operator=(const Pipeline&) = delete;

    void start();
    // Asks every thread to stop and waits for them to exit. Safe to call more than once.
    void stop();

    FusionBuffers& buffers() { return shared; }

private:
    LidarSource& lidar;
    CameraSource& camera;
    ResultSink& sink;
    const FusionConfig config;
    FusionBuffers shared;
    std::thread lidarThread, cameraThread, fusionThread, outputThread;
};
