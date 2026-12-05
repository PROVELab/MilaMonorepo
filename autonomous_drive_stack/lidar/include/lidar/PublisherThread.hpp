#pragma once
#include "lidar/FrameQueue.hpp"
#include <memory>
#include <thread>
#include <ouster/core/lidar_frame.h>
#include "Publisher.hpp"
#include "ouster/core/sensor_info.h"
#include <ouster/core/xyzlut.h>
namespace mila::lidar {
    class PublisherThread {
        private:
            std::string frame_id_; 
            Queue &queue_;
            ouster::sdk::core::XYZLut xyzlut_;
            std::shared_ptr<lidar::LidarNode> publisher_;
            std::thread worker_;
            auto convert() -> void;
        public:
          PublisherThread(std::string &frame_id, Queue &queue, std::shared_ptr<lidar::LidarNode> publisher, ouster::sdk::core::SensorInfo& sensorInfo);
          ~PublisherThread() {
              queue_.close();
              if (worker_.joinable()) worker_.join();
          }
          // Disbale copy-constructor and copy assignment constructor
          PublisherThread(const PublisherThread & ) = delete;
          PublisherThread &operator=(const PublisherThread &) = delete;
          auto rebuild_cache() -> void;
    };
}

