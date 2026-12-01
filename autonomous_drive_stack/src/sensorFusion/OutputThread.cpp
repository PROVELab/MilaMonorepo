#include "sensorFusion/OutputThread.hpp"

void runOutputThread(FusionBuffers& buffers, ResultSink& sink) {
    std::uint64_t lastResult = 0;
    while (auto result = buffers.results.waitForNewer(lastResult, buffers.stop)) {
        sink.publish(*result);
    }
}
