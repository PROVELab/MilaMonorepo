#pragma once

#include "CameraSharedMemory.hpp"
#include "FusionBuffers.hpp"
#include "Sources.hpp"

#include <cstdint>

// LiDAR input thread: reads scans from the source into buffers.lidarFrames until stopped.
void runLidarInput(FusionBuffers& buffers, LidarSource& source);

// Camera input thread: reads detection frames from the source into buffers.cameraFrames until stopped.
void runCameraInput(FusionBuffers& buffers, CameraSource& source);

// Adapts the camera shared memory (CameraSharedMemory) to CameraSource.
// ASSUMPTION until the IPC lands: readLatest() doesn't block and returns the most recent
// frame (possibly the same one again), so this polls and skips frames it has already seen.
class SharedMemoryCameraSource : public CameraSource {
public:
    bool initialize();
    std::shared_ptr<const DetectionFrame> next(const StopSignal& stop) override;

private:
    CameraSharedMemory memory;
    uint64_t lastTimestampNs = 0;
};
