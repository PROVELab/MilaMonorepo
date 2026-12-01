#pragma once
#include <functional>
#include <ouster/core/lidar_config.h>
#include "FrameQueue.hpp"
#include "ouster/core/open_source.h"
#include "ouster/core/sensor_info.h"
#include <ouster/core/lidar_frame.h>
#include <thread>
namespace mila::lidar {
    namespace sdk = ouster::sdk;
    class  Reader {
        private:
            using Source = decltype(sdk::open_source(std::string{}, std::function<void(sdk::FrameSetSourceOptions &)>{}, false, 0));
            auto run() -> void;

            Source source_;
            Queue &queue_; 
            std::atomic<bool> running_{false};
            std::thread thread_;
        public:
            Reader(const std::string& hostname,
                   const sdk::core::LidarConfig& config,
                   Queue &queue);
            ~Reader();
            auto sensor_info() const -> const sdk::core::SensorInfo &;
            auto start() -> void;
            auto stop() -> void;
    };
}
