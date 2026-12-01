#pragma once

#include "FrameBuffer.hpp"
#include "FusionResult.hpp"
#include "StopSignal.hpp"
#include "types.hpp"

// Everything the fusion threads share. Each stream has its own buffer, mutex and
// condition variable, so a slow reader of one stream never blocks the others.
struct FusionBuffers {
    StopSignal stop;

    FrameBuffer<LidarFrame> lidarFrames{1};       // Fusion only wants the newest scan
    FrameBuffer<DetectionFrame> cameraFrames{10}; // ~0.3 s at 30 Hz, to find the one closest to a scan
    FrameBuffer<FusionResult> results{1};

    // Stops every thread: sets the flag, then wakes anything waiting on a buffer.
    void shutdown() {
        stop.requestStop();
        lidarFrames.wakeAll();
        cameraFrames.wakeAll();
        results.wakeAll();
    }
};
