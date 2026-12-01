#include "ouster/core/lidar_config.h"
#include "ouster/core/open_source.h"
#include "ouster/core/sensor_info.h"
#include <lidar/SensorReader.hpp>
#include <rclcpp/rclcpp.hpp>
#include <thread>

namespace mila::lidar {
    Reader::Reader(const std::string &hostname, const sdk::core::LidarConfig &config, Queue &queue):
        source_(sdk::open_source(hostname, [&](sdk::FrameSetSourceOptions &options){options.sensor_config = {config};}, false, 0)),
        queue_(queue){}
    Reader::~Reader() { stop();}
    auto Reader::sensor_info() const -> const sdk::core::SensorInfo & {
        return *source_.sensor_info().at(0);
    }
    auto Reader::start() -> void {
        running_ = true;
        thread_ = std::thread(&Reader::run, this);
    }

    auto Reader::stop() -> void {
        running_ = false;
        if (thread_.joinable()) thread_.join();
    }


    auto Reader::run() -> void {
        for (const auto &frame_set : source_) {
            if (!running_ || !rclcpp::ok()) break;
            for (const auto &frame : frame_set.valid_frames()) {
                queue_.push(frame);
            }
        }
        queue_.close();
    }

}

