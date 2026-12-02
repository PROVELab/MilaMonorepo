#pragma once

#include "ouster/core/frame.h"
#include <condition_variable>
#include <deque>
#include <mutex>
#include <optional>
namespace mila::lidar {
template <typename T>
class LidarQueue {
    public: 
        explicit LidarQueue(std::size_t cap) : cap_(cap){}
        void push (T item) {
            {
                std::lock_guard lk(m_);
                if (q_.size() >= cap_) q_.pop_front();
                q_.push_back(std::move(item));
            }
            cv_.notify_one();
        }

        std::optional<T> pop() {
            std::unique_lock lk(m_);
            cv_.wait(lk, [&] { return closed_ || !q_.empty();});
            if (q_.empty()) return std::nullopt;
            T item = std::move(q_.front());
            q_.pop_front();
            return item;
        }

        void close() {
            {std::lock_guard lk(m_); closed_ = true; }
            cv_.notify_all();
        }
    private:
        std::size_t cap_;
        std::deque<T> q_;
        std::mutex m_;
        std::condition_variable cv_;
        bool closed_ = false; 

};

    using Queue = mila::lidar::LidarQueue<std::shared_ptr<ouster::sdk::core::Frame>>;
} 
