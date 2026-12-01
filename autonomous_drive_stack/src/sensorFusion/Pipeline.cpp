#include "sensorFusion/Pipeline.hpp"

#include "sensorFusion/InputThreads.hpp"
#include "sensorFusion/OutputThread.hpp"

Pipeline::Pipeline(LidarSource& lidar, CameraSource& camera, ResultSink& sink, FusionConfig config)
    : lidar(lidar), camera(camera), sink(sink), config(std::move(config)) {}

Pipeline::~Pipeline() {
    stop();
}

void Pipeline::start() {
    lidarThread = std::thread(runLidarInput, std::ref(shared), std::ref(lidar));
    cameraThread = std::thread(runCameraInput, std::ref(shared), std::ref(camera));
    fusionThread = std::thread(runFusionThread, std::ref(shared), std::cref(config));
    outputThread = std::thread(runOutputThread, std::ref(shared), std::ref(sink));
}

void Pipeline::stop() {
    shared.shutdown();
    for (auto* thread : {&lidarThread, &cameraThread, &fusionThread, &outputThread}) {
        if (thread->joinable()) {
            thread->join();
        }
    }
}
