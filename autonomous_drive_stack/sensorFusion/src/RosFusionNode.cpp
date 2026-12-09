#include "sensorFusion/RosFusionNode.hpp"
#include "sensorFusion/Association.hpp"
#include "sensorFusion/IsaacSimCalibration.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <stdexcept>
#include <string>
#include <utility>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <vision_msgs/msg/detection3_d.hpp>

namespace mila::sensor_fusion {
namespace {
// Use the message's time domain, rather than the host wall clock.
double stampSeconds(const builtin_interfaces::msg::Time& stamp) {
    return double(stamp.sec) + double(stamp.nanosec) * 1e-9;
}
} // namespace

RosFusionNode::RosFusionNode(const rclcpp::NodeOptions& options)
    : Node("fusion_node", options) {
    const auto lidar_topic = declare_parameter<std::string>("lidar_topic", "/point_cloud");
    lidar_frame_ = declare_parameter<std::string>("lidar_frame", "Ouster");
    const auto output_topic = declare_parameter<std::string>("output_topic", "/fusion/detections");
    max_time_difference_ = declare_parameter<double>("max_time_difference", 0.5);
    if (!std::isfinite(max_time_difference_) || max_time_difference_ < 0) {
        throw std::invalid_argument("max_time_difference must be finite and nonnegative");
    }
    association_options_.depth_tolerance = declare_parameter<double>("dimension_depth_tolerance", 0.5);
    const auto min_points = declare_parameter<int64_t>("min_dimension_points", 3);
    if (!std::isfinite(association_options_.depth_tolerance) ||
        association_options_.depth_tolerance < 0 || min_points < 3) {
        throw std::invalid_argument("dimension_depth_tolerance must be finite and nonnegative; min_dimension_points must be >= 3");
    }
    association_options_.min_dimension_points = static_cast<std::size_t>(min_points);
    lane_object_dimension_ = declare_parameter<double>("lane_object_dimension", 0.25);
    if (!std::isfinite(lane_object_dimension_) || lane_object_dimension_ <= 0) {
        throw std::invalid_argument("lane_object_dimension must be finite and positive");
    }
    fusion_publisher_ = create_publisher<vision_msgs::msg::Detection3DArray>(output_topic, 10);

    const std::array<std::string, 3> names{"front", "left", "right"};
    for (std::size_t i = 0; i < cameras_.size(); ++i) {
        auto& camera = cameras_[i];
        const auto& name = names[i];
        camera.extrinsics = isaacSimCameraExtrinsic(i);
        camera.detection_frame = declare_parameter<std::string>(
            name + ".detection_frame", std::string(isaacSimCameraFrames[i]));
        const auto detection_topic = declare_parameter<std::string>(
            name + ".detections_topic", "/detections/" + name);
        const auto info_topic = declare_parameter<std::string>(
            name + ".camera_info_topic", "/camera/" + name + "/camera_info");
        camera.subscription = create_subscription<vision_msgs::msg::Detection2DArray>(
            detection_topic, rclcpp::SensorDataQoS(),
            [this, i](vision_msgs::msg::Detection2DArray::ConstSharedPtr message) {
                if (message->header.frame_id != cameras_[i].detection_frame) {
                    RCLCPP_WARN(get_logger(), "Detection frame '%s' does not match calibrated frame '%s'",
                        message->header.frame_id.c_str(), cameras_[i].detection_frame.c_str());
                    cameras_[i].detections.reset();
                    return;
                }
                cameras_[i].detections = std::move(message);
            });
        if (i == 0) {
            const auto lane_topic = declare_parameter<std::string>(
                name + ".lane_detections_topic", "/front/lane_clr/detections");
            camera.lane_subscription = create_subscription<vision_msgs::msg::Detection2DArray>(
                lane_topic, rclcpp::SensorDataQoS(),
                [this, i](vision_msgs::msg::Detection2DArray::ConstSharedPtr message) {
                    if (message->header.frame_id != cameras_[i].detection_frame) {
                        RCLCPP_WARN(get_logger(), "Lane detection frame '%s' does not match calibrated frame '%s'",
                            message->header.frame_id.c_str(), cameras_[i].detection_frame.c_str());
                        cameras_[i].lane_detections.reset();
                        return;
                    }
                    cameras_[i].lane_detections = std::move(message);
                });
        }
        camera.camera_info = create_subscription<sensor_msgs::msg::CameraInfo>(
            info_topic, rclcpp::SensorDataQoS(),
            [this, i](const sensor_msgs::msg::CameraInfo& message) {
                if (message.width == 0 || message.height == 0 ||
                    !std::isfinite(message.k[0]) || message.k[0] <= 0 ||
                    !std::isfinite(message.k[4]) || message.k[4] <= 0 ||
                    !std::isfinite(message.k[2]) || !std::isfinite(message.k[5])) {
                    return;
                }
                cameras_[i].intrinsics = {message.k[0], message.k[4], message.k[2],
                    message.k[5], static_cast<int>(message.width), static_cast<int>(message.height)};
                cameras_[i].calibrated = true;
            });
    }
    // Projection is expensive enough that processing every received RTX scan
    // adds seconds of latency.  Preserve just the most recent unread scan.
    point_cloud_ = create_subscription<sensor_msgs::msg::PointCloud2>(
        lidar_topic, rclcpp::SensorDataQoS().keep_last(1),
        [this](sensor_msgs::msg::PointCloud2::ConstSharedPtr cloud) { onPointCloud(std::move(cloud)); });
    cloud_timer_ = create_wall_timer(std::chrono::milliseconds(10), [this] {
        if (!latest_cloud_) return;
        auto cloud = std::move(latest_cloud_);
        fusePointCloud(*cloud);
    });
    RCLCPP_INFO(get_logger(), "Fusion: %s + camera detections -> %s",
        lidar_topic.c_str(), output_topic.c_str());
}

void RosFusionNode::onPointCloud(sensor_msgs::msg::PointCloud2::ConstSharedPtr cloud) {
    latest_cloud_ = std::move(cloud);
}

void RosFusionNode::fusePointCloud(const sensor_msgs::msg::PointCloud2& cloud) {
    // Output positions remain in this frame; no map/base_link transform is applied.
    if (cloud.header.frame_id != lidar_frame_) {
        RCLCPP_WARN(get_logger(), "Cloud frame '%s' does not match calibrated LiDAR frame '%s'",
            cloud.header.frame_id.c_str(), lidar_frame_.c_str());
        return;
    }
    if (cloud.data.empty()) {
        vision_msgs::msg::Detection3DArray empty;
        empty.header = cloud.header;
        fusion_publisher_->publish(empty);
        return;
    }
    for (const auto* name : {"x", "y", "z"}) {
        const bool valid = std::any_of(cloud.fields.begin(), cloud.fields.end(),
            [&](const auto& field) {
                return field.name == name &&
                    field.datatype == sensor_msgs::msg::PointField::FLOAT32 &&
                    field.count == 1 &&
                    static_cast<std::size_t>(field.offset) + sizeof(float) <= cloud.point_step;
            });
        if (!valid) {
            RCLCPP_WARN(get_logger(), "Cloud needs FLOAT32 x/y/z fields");
            return;
        }
    }
    std::vector<Point3D> points;
    try {
        sensor_msgs::PointCloud2ConstIterator<float> x(cloud, "x"), y(cloud, "y"), z(cloud, "z");
        points.reserve(static_cast<std::size_t>(cloud.width) * cloud.height);
        for (; x != x.end(); ++x, ++y, ++z) {
            if (std::isfinite(*x) && std::isfinite(*y) && std::isfinite(*z)) {
                points.push_back({*x, *y, *z});
            }
        }
    } catch (const std::runtime_error& error) {
        RCLCPP_WARN(get_logger(), "Cannot read cloud XYZ: %s", error.what());
        return;
    }

    vision_msgs::msg::Detection3DArray output;
    output.header = cloud.header;
    for (const auto& camera : cameras_) {
        if (!camera.calibrated) {
            continue;
        }
        const std::array<vision_msgs::msg::Detection2DArray::ConstSharedPtr, 2> sources{
            camera.detections, camera.lane_detections};
        if (!sources[0] && !sources[1]) {
            continue;
        }
        const auto projected = projectCloud(points, camera.intrinsics, camera.extrinsics);
        for (const auto& source : sources) {
            if (!source || std::abs(stampSeconds(cloud.header.stamp) -
                    stampSeconds(source->header.stamp)) > max_time_difference_) {
                continue;
            }
            for (const auto& detection : source->detections) {
                if (detection.results.empty()) continue;
                Detection2D box{};
                box.xmin = detection.bbox.center.position.x - detection.bbox.size_x / 2;
                box.xmax = detection.bbox.center.position.x + detection.bbox.size_x / 2;
                box.ymin = detection.bbox.center.position.y - detection.bbox.size_y / 2;
                box.ymax = detection.bbox.center.position.y + detection.bbox.size_y / 2;
                const auto association = associateDetection(box, projected, association_options_);
                if (!association) continue;

                vision_msgs::msg::Detection3D fused;
                fused.header = cloud.header;
                fused.bbox.center.position.x = association->position.x;
                fused.bbox.center.position.y = association->position.y;
                fused.bbox.center.position.z = association->position.z;
                fused.bbox.center.orientation.w = 1.0;
                const bool is_lane = std::any_of(detection.results.begin(), detection.results.end(),
                    [](const auto& result) { return result.hypothesis.class_id == "lane_point"; });
                if (is_lane) {
                    // Sparse LiDAR does not provide a useful physical lane width.
                    // Keep each associated lane point as a small obstacle sample.
                    fused.bbox.size.x = lane_object_dimension_;
                    fused.bbox.size.y = lane_object_dimension_;
                    fused.bbox.size.z = lane_object_dimension_;
                } else if (association->bounds) {
                    fused.bbox.size.x = association->bounds->size.x;
                    fused.bbox.size.y = association->bounds->size.y;
                    fused.bbox.size.z = association->bounds->size.z;
                }
                // Insufficient points: retain the seed position and zero (unknown) size.
                fused.results = detection.results;
                for (auto& result : fused.results) {
                    result.pose.pose = fused.bbox.center;
                }
                output.detections.push_back(std::move(fused));
            }
        }
    }
    // Empty arrays clear the previous frame; this stream contains no persistent tracks.
    fusion_publisher_->publish(output);
}
} // namespace mila::sensor_fusion
