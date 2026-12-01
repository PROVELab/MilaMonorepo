#pragma once

#include "StopSignal.hpp"

#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <deque>
#include <memory>
#include <mutex>

// Thread-safe buffer of the most recent frames from one stream.
// Writers push, readers wait for something newer. Frames are shared_ptr<const Frame>, so
// handing one over is a pointer copy under the lock and all real work happens outside it.
// Frame must have a uint64_t timestamp_ns member.
template <typename Frame>
class FrameBuffer {
public:
    // capacity: how many recent frames to keep. Older frames are dropped.
    explicit FrameBuffer(std::size_t capacity) : capacity(capacity) {}

    // Adds a frame, dropping the oldest beyond capacity, and wakes waiting readers.
    void push(std::shared_ptr<const Frame> frame) {
        {
            std::lock_guard<std::mutex> lock(mutex);
            frames.push_back(std::move(frame));
            if (frames.size() > capacity) {
                frames.pop_front();
            }
            ++sequence;
        }
        cv.notify_all();
    }

    // Waits for a frame newer than the last one this reader took, then returns the newest.
    // lastSequence: the reader's own counter, start it at 0. Updated on return.
    // skipped: if given, set to how many frames arrived in between and were never read.
    // Returns nullptr once a stop is requested.
    std::shared_ptr<const Frame> waitForNewer(std::uint64_t& lastSequence, const StopSignal& stop,
                                              std::uint64_t* skipped = nullptr) {
        std::unique_lock<std::mutex> lock(mutex);
        cv.wait(lock, [&] { return sequence > lastSequence || stop.stopRequested(); });
        if (stop.stopRequested()) {
            return nullptr;
        }
        if (skipped) {
            *skipped = sequence - lastSequence - 1;
        }
        lastSequence = sequence;
        return frames.back();
    }

    // Waits up to timeout for a frame with timestamp at or after timestampNs.
    // Returns true if one is in the buffer.
    template <class Rep, class Period>
    bool waitForTimestamp(std::uint64_t timestampNs, std::chrono::duration<Rep, Period> timeout,
                          const StopSignal& stop) {
        std::unique_lock<std::mutex> lock(mutex);
        cv.wait_for(lock, timeout, [&] {
            return (!frames.empty() && frames.back()->timestamp_ns >= timestampNs)
                || stop.stopRequested();
        });
        return !frames.empty() && frames.back()->timestamp_ns >= timestampNs;
    }

    // The frame whose timestamp is closest to timestampNs, nullptr if the buffer is empty.
    std::shared_ptr<const Frame> closestTo(std::uint64_t timestampNs) const {
        std::lock_guard<std::mutex> lock(mutex);
        std::shared_ptr<const Frame> best;
        std::uint64_t bestGap = UINT64_MAX;
        for (const auto& frame : frames) {
            const std::uint64_t gap = frame->timestamp_ns > timestampNs
                ? frame->timestamp_ns - timestampNs
                : timestampNs - frame->timestamp_ns;
            if (gap < bestGap) {
                best = frame;
                bestGap = gap;
            }
        }
        return best;
    }

    // Wakes every waiting reader so it can see a stop request.
    // Taking the lock first means a reader can't miss it between checking and waiting.
    void wakeAll() {
        {
            std::lock_guard<std::mutex> lock(mutex);
        }
        cv.notify_all();
    }

    // Total frames ever pushed.
    std::uint64_t pushed() const {
        std::lock_guard<std::mutex> lock(mutex);
        return sequence;
    }

private:
    const std::size_t capacity;
    mutable std::mutex mutex;
    std::condition_variable cv;
    std::deque<std::shared_ptr<const Frame>> frames;
    std::uint64_t sequence = 0;
};
