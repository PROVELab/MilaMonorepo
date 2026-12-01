#include "sensorFusion/FrameBuffer.hpp"

#include <gtest/gtest.h>

#include <atomic>
#include <chrono>
#include <thread>
#include <vector>

using namespace std::chrono_literals;

namespace {

struct TestFrame {
    uint64_t timestamp_ns;
};

std::shared_ptr<const TestFrame> frameAt(uint64_t timestampNs) {
    return std::make_shared<const TestFrame>(TestFrame{timestampNs});
}

} // namespace

TEST(FrameBuffer, KeepsNewestAndCountsSkipped) {
    FrameBuffer<TestFrame> buffer(1);
    StopSignal stop;
    buffer.push(frameAt(1));
    buffer.push(frameAt(2));
    buffer.push(frameAt(3));

    uint64_t last = 0, skipped = 0;
    auto frame = buffer.waitForNewer(last, stop, &skipped);
    ASSERT_TRUE(frame);
    EXPECT_EQ(frame->timestamp_ns, 3u);
    EXPECT_EQ(skipped, 2u);
    EXPECT_EQ(buffer.pushed(), 3u);
}

TEST(FrameBuffer, WaitBlocksUntilPush) {
    FrameBuffer<TestFrame> buffer(1);
    StopSignal stop;
    std::thread writer([&] {
        std::this_thread::sleep_for(50ms);
        buffer.push(frameAt(7));
    });
    uint64_t last = 0;
    const auto start = std::chrono::steady_clock::now();
    auto frame = buffer.waitForNewer(last, stop);
    const auto waited = std::chrono::steady_clock::now() - start;
    writer.join();

    ASSERT_TRUE(frame);
    EXPECT_EQ(frame->timestamp_ns, 7u);
    EXPECT_GE(waited, 40ms);
}

TEST(FrameBuffer, DoesNotReturnTheSameFrameTwice) {
    FrameBuffer<TestFrame> buffer(1);
    StopSignal stop;
    buffer.push(frameAt(1));
    uint64_t last = 0;
    ASSERT_TRUE(buffer.waitForNewer(last, stop));

    // Nothing new: the reader must block until stopped, not get frame 1 again
    std::thread stopper([&] {
        std::this_thread::sleep_for(50ms);
        stop.requestStop();
        buffer.wakeAll();
    });
    EXPECT_EQ(buffer.waitForNewer(last, stop), nullptr);
    stopper.join();
}

TEST(FrameBuffer, ShutdownWakesWaiter) {
    FrameBuffer<TestFrame> buffer(1);
    StopSignal stop;
    std::atomic<bool> returned{false};
    std::thread reader([&] {
        uint64_t last = 0;
        EXPECT_EQ(buffer.waitForNewer(last, stop), nullptr);
        returned = true;
    });
    std::this_thread::sleep_for(50ms);
    EXPECT_FALSE(returned);

    const auto start = std::chrono::steady_clock::now();
    stop.requestStop();
    buffer.wakeAll();
    reader.join();
    EXPECT_TRUE(returned);
    EXPECT_LT(std::chrono::steady_clock::now() - start, 100ms);
}

TEST(FrameBuffer, ClosestToPicksNearestTimestamp) {
    FrameBuffer<TestFrame> buffer(3);
    EXPECT_EQ(buffer.closestTo(100), nullptr);
    for (uint64_t t : {100u, 133u, 166u, 200u}) { // 100 drops out, capacity 3
        buffer.push(frameAt(t));
    }
    EXPECT_EQ(buffer.closestTo(140)->timestamp_ns, 133u);
    EXPECT_EQ(buffer.closestTo(160)->timestamp_ns, 166u);
    EXPECT_EQ(buffer.closestTo(0)->timestamp_ns, 133u);   // 100 is gone
    EXPECT_EQ(buffer.closestTo(999)->timestamp_ns, 200u);
}

TEST(FrameBuffer, WaitForTimestamp) {
    FrameBuffer<TestFrame> buffer(5);
    StopSignal stop;
    buffer.push(frameAt(100));
    EXPECT_TRUE(buffer.waitForTimestamp(100, 0ms, stop));

    const auto start = std::chrono::steady_clock::now();
    EXPECT_FALSE(buffer.waitForTimestamp(200, 30ms, stop)); // Times out
    EXPECT_GE(std::chrono::steady_clock::now() - start, 25ms);

    std::thread writer([&] {
        std::this_thread::sleep_for(20ms);
        buffer.push(frameAt(250));
    });
    EXPECT_TRUE(buffer.waitForTimestamp(200, 1s, stop)); // Returns as soon as it arrives
    writer.join();
}

// Mainly for ThreadSanitizer: many writers and readers at once, nothing lost or corrupted.
TEST(FrameBuffer, ManyWritersAndReaders) {
    FrameBuffer<TestFrame> buffer(4);
    StopSignal stop;
    constexpr int writers = 4, framesEach = 5000;

    std::atomic<int> reads{0};
    std::vector<std::thread> readers;
    for (int r = 0; r < 2; ++r) {
        readers.emplace_back([&] {
            uint64_t last = 0;
            while (auto frame = buffer.waitForNewer(last, stop)) {
                buffer.closestTo(frame->timestamp_ns);
                ++reads;
            }
        });
    }
    std::vector<std::thread> pushers;
    for (int w = 0; w < writers; ++w) {
        pushers.emplace_back([&, w] {
            for (int i = 0; i < framesEach; ++i) {
                buffer.push(frameAt(static_cast<uint64_t>(w) * framesEach + i));
            }
        });
    }
    for (auto& t : pushers) t.join();
    std::this_thread::sleep_for(20ms);
    stop.requestStop();
    buffer.wakeAll();
    for (auto& t : readers) t.join();

    EXPECT_EQ(buffer.pushed(), static_cast<uint64_t>(writers * framesEach));
    EXPECT_GT(reads, 0);
}
