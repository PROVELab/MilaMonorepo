#include "lidar/PublisherThread.hpp"
#include "lidar/FrameQueue.hpp"
#include "lidar/Publisher.hpp"
#include "ouster/core/chanfield.h"
#include "ouster/core/sensor_info.h"
#include <Eigen/src/Core/util/Meta.h>
#include <ouster/core/xyzlut.h>
#include <rclcpp/time.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>

namespace mila::lidar {
    PublisherThread::PublisherThread(std::string &frame_id, Queue& queue, std::shared_ptr<lidar::LidarNode> publisher, ouster::sdk::core::SensorInfo &sensorInfo)
              : frame_id_(frame_id),xyzlut_(ouster::sdk::core::XYZLutT<double>(sensorInfo)), queue_(queue), publisher_(std::move(publisher)), worker_(&PublisherThread::convert, this){
                  
              }

    auto PublisherThread::convert() -> void {
        while (auto frame = queue_.pop()) {
            auto range = frame->get()->field(ouster::sdk::core::ChanField::RANGE);
            auto cloud = xyzlut_(range);

            sensor_msgs::msg::PointCloud2 msg;
            msg.header.frame_id = frame_id_;
            msg.header.stamp = rclcpp::Time(frame->get()->get_first_valid_receive_timestamp());
            sensor_msgs::PointCloud2Modifier mod(msg);
            mod.setPointCloud2Fields(1, "xyz");
            mod.resize(cloud.rows());

            sensor_msgs::PointCloud2Iterator<float> x(msg, "x"), y(msg, "y"), z(msg, "z");
            std::size_t n = 0;
            for (Eigen::Index i = 0; i < cloud.rows(); ++i) {
                if (cloud(i, 0) == 0 && cloud(i, 1) == 0 && cloud(i, 2) == 0) continue;
                *x = static_cast<float>(cloud(i, 0));
                *y = static_cast<float>(cloud(i, 1));
                *z = static_cast<float>(cloud(i, 2));
                ++x; ++y; ++z; ++n;
            }
            mod.resize(n);
            msg.is_dense = true;

            publisher_->publish(std::move(msg));

       }
    }
}
