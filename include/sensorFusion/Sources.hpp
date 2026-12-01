#pragma once

#include "FusionResult.hpp"
#include "StopSignal.hpp"
#include "types.hpp"

#include <memory>

// Where frames come from and where results go. The threads only see these interfaces,
// so fake sources, recordings, the ROS2 bridge or shared memory can be swapped in main.

class LidarSource {
public:
    virtual ~LidarSource() = default;

    // Blocks until the next scan. Returns nullptr on a timeout or once a stop is requested,
    // so the caller can re-check the stop flag. Must not block forever.
    virtual std::shared_ptr<const LidarFrame> next(const StopSignal& stop) = 0;
};

class CameraSource {
public:
    virtual ~CameraSource() = default;

    // Same contract as LidarSource::next.
    virtual std::shared_ptr<const DetectionFrame> next(const StopSignal& stop) = 0;
};

class ResultSink {
public:
    virtual ~ResultSink() = default;

    // Called from the output thread for every result.
    virtual void publish(const FusionResult& result) = 0;
};
