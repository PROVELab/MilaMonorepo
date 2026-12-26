#pragma once

#include "sensorFusion/Association.hpp"

#include <array>
#include <chrono>
#include <cstddef>
#include <deque>
#include <string>
#include <utility>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <vision_msgs/msg/detection2_d_array.hpp>
#include <vision_msgs/msg/detection3_d_array.hpp>
#include <visualization_msgs/msg/marker_array.hpp>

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
        double min_detection_confidence = 0.0;
        RigidTransform extrinsics;
        vision_msgs::msg::Detection2DArray::ConstSharedPtr detections;
        rclcpp::Subscription<vision_msgs::msg::Detection2DArray>::SharedPtr subscription;
        rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr camera_info;
    };

    struct MapGround {
        RigidTransform root_from_lidar;
        Eigen::Vector3d min;
        Eigen::Vector3d max;
        double floor_z;
    };

    void enableMapUnknownBounds(const std::string& filename, const std::string& output_topic);
    std::optional<RigidTransform> mapLidarPose(double stamp_s) const;
    bool onPointCloud(const sensor_msgs::msg::PointCloud2& cloud);
    void onPointCloudWithDiagnostics(const sensor_msgs::msg::PointCloud2& cloud);
    void reportCloudDiagnostics();

    std::array<CameraCtx, 3> cameras_;
    double max_time_difference_;
    AssociationOptions association_options_;
    bool map_cone_sparse_bounds_ = false;
    std::optional<MapGround> map_ground_;
    std::deque<std::pair<double, RigidTransform>> map_lidar_poses_;
    rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr map_pose_sub_;
    rclcpp::Publisher<vision_msgs::msg::Detection3DArray>::SharedPtr unknown_size_pub_;
    rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr footprints_pub_;
    std::string lidar_frame_;
    rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr point_cloud_;
    rclcpp::Publisher<vision_msgs::msg::Detection3DArray>::SharedPtr fusion_publisher_;
    rclcpp::TimerBase::SharedPtr cloud_diagnostics_timer_;
    std::size_t clouds_received_ = 0;
    std::size_t arrays_published_ = 0;
    std::chrono::steady_clock::time_point last_cloud_received_;
    double last_cloud_stamp_s_ = 0.0;
    double max_receive_gap_ms_ = 0.0;
    double max_stamp_gap_ms_ = 0.0;
    double max_callback_ms_ = 0.0;
};

} // namespace mila::sensor_fusion
