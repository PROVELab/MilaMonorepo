#pragma once

#include "sensorFusion/Association.hpp"

#include <array>
#include <string>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <vision_msgs/msg/detection2_d_array.hpp>
#include <vision_msgs/msg/detection3_d_array.hpp>

namespace mila::sensor_fusion {

// Uses a single-threaded executor: callbacks own the latest detection messages.
class RosFusionNode : public rclcpp::Node {
public:
    explicit RosFusionNode(const rclcpp::NodeOptions& options = rclcpp::NodeOptions());

private:
    struct CameraCtx {
        CameraCalibration intrinsics{};
        bool calibrated = false;
        std::string detection_frame;
        RigidTransform extrinsics;
        vision_msgs::msg::Detection2DArray::ConstSharedPtr detections;
        // Samples along each raw lane polyline. They use this camera's exact
        // same calibrated LiDAR-to-image projection as regular detector boxes.
        vision_msgs::msg::Detection2DArray::ConstSharedPtr lane_detections;
        rclcpp::Subscription<vision_msgs::msg::Detection2DArray>::SharedPtr subscription;
        rclcpp::Subscription<vision_msgs::msg::Detection2DArray>::SharedPtr lane_subscription;
        rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr camera_info;
    };

    // Keep image/detection callbacks responsive while the expensive point-cloud
    // projection runs.  The next processing tick takes only the newest cloud,
    // intentionally dropping stale scans instead of accumulating latency.
    void onPointCloud(sensor_msgs::msg::PointCloud2::ConstSharedPtr cloud);
    void fusePointCloud(const sensor_msgs::msg::PointCloud2& cloud);

    std::array<CameraCtx, 3> cameras_;
    double max_time_difference_;
    AssociationOptions association_options_;
    std::string lidar_frame_;
    double lane_object_dimension_;
    rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr point_cloud_;
    rclcpp::TimerBase::SharedPtr cloud_timer_;
    sensor_msgs::msg::PointCloud2::ConstSharedPtr latest_cloud_;
    rclcpp::Publisher<vision_msgs::msg::Detection3DArray>::SharedPtr fusion_publisher_;
};

} // namespace mila::sensor_fusion
