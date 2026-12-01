#pragma once

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <mutex>

// Shared "keep running" flag. Unlike a plain atomic<bool>, threads can sleep on it
// and wake as soon as a stop is requested, so shutdown never waits out a sleep.
class StopSignal {
public:
    void requestStop() {
        {
            std::lock_guard<std::mutex> lock(mutex);
            stopped = true;
        }
        cv.notify_all();
    }

    bool stopRequested() const {
        return stopped;
    }

    // Sleeps until the given time or until a stop is requested.
    // Returns true if still running.
    template <class Clock, class Duration>
    bool sleepUntil(const std::chrono::time_point<Clock, Duration>& time) const {
        std::unique_lock<std::mutex> lock(mutex);
        return !cv.wait_until(lock, time, [&] { return stopped.load(); });
    }

    template <class Rep, class Period>
    bool sleepFor(const std::chrono::duration<Rep, Period>& duration) const {
        return sleepUntil(std::chrono::steady_clock::now() + duration);
    }

private:
    mutable std::mutex mutex;
    mutable std::condition_variable cv;
    std::atomic<bool> stopped{false};
};
