#pragma once

#include <Eigen/Eigen>
#include <nav_msgs/msg/detail/path__struct.hpp>
#include <rclcpp/node.hpp>
#include <rclcpp/publisher.hpp>
#include <rclcpp/subscription.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <span>
#include <unordered_map>
#include <vision_msgs/msg/detection2_d_array.hpp>
#include "SharedState.hpp"
#include "sensorFusion/Projection.hpp"
#include <nav_msgs/msg/path.hpp>
namespace mila::sensor_fusion {

typedef struct CameraCtx_ {
        std::string topic;
        int camera_id;
        CameraCalibration intrinsics; // fx, fy, cx, cy, width, height
        RigidTransform extrinsics;    // lidar -> camera optical
        rclcpp::Subscription<vision_msgs::msg::Detection2DArray>::SharedPtr camera;
} CameraCtx;

class RosFusionNode : public rclcpp::Node {
    private:
        rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr fusion_publisher_;
        rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr point_cloud_;
        std::unordered_map<std::basic_string<char>, CameraCtx> cameras_;
        SharedState &state_;
        auto run() -> void;
        auto publish() -> void;

    public:
        RosFusionNode(
            SharedState &state, const std::string lidar_topic, const std::span<std::string_view> camera_topics
        );
        auto start() -> void;
        auto stop() -> void;
};

inline RigidTransform cameraExtrinsic(int camera_id);
inline CameraCalibration cameraIntrinsic(int camera_id);
}; // namespace mila::sensor_fusion
