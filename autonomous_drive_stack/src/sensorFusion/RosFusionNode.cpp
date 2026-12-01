#include "sensorFusion/RosFusionNode.hpp"
#include "sensorFusion/Projection.hpp"
#include "sensorFusion/types.hpp"
#include <algorithm>
#include <cstdlib>
#include <memory>
#include <mutex>
#include <rclcpp/qos.hpp>
#include <rclcpp/time.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <string>
#include <sys/stat.h>
#include <cmath>
#include <sensorFusion/Projection.hpp>
namespace mila::sensor_fusion {
RosFusionNode::RosFusionNode(
    SharedState &state, const std::string lidar_topic, const std::span<std::string_view> camera_topics
)
    : Node("fusion_node"),
      state_(state) {
    point_cloud_ = create_subscription<sensor_msgs::msg::PointCloud2>(
        lidar_topic, rclcpp::SensorDataQoS(), [&](const sensor_msgs::msg::PointCloud2 &msg) {
            std::shared_ptr<LidarFrame> frame;
            frame->timestamp_ns = rclcpp::Time(msg.header.stamp).nanoseconds();

            sensor_msgs::PointCloud2ConstIterator<float> iter_x(msg, "x");
            sensor_msgs::PointCloud2ConstIterator<float> iter_y(msg, "y");
            sensor_msgs::PointCloud2ConstIterator<float> iter_z(msg, "z");
            for (; iter_x != iter_x.end(); ++iter_x, ++iter_y, ++iter_z) {
                Point3D p;
                p.x = *iter_x;
                p.y = *iter_y;
                p.z = *iter_z;
            }

            {
                std::lock_guard l(state_.lidarMutex);
                state_.lidarFrames.push_back(frame);
            }
        }
    );

    int32_t id = 0;
    for (auto topic : camera_topics) {
        CameraCtx &cam = cameras_[std::string(topic)];
        cam.topic = std::string(topic);
        cam.camera_id = id++;
        cam.extrinsics = cameraExtrinsic(id);
        cam.intrinsics = cameraIntrinsic(id);

        cam.camera = create_subscription<vision_msgs::msg::Detection2DArray>(
            cam.topic, rclcpp::SensorDataQoS(),
            [this, cid = cam.camera_id](vision_msgs::msg::Detection2DArray::ConstSharedPtr msg) {
                auto frame = std::make_shared<DetectionFrame>();
                frame->timestamp_ns = rclcpp::Time(msg->header.stamp).nanoseconds();
                frame->camera_id = cid;

                for (const auto &det : msg->detections) {
                    double cx = det.bbox.center.position.x;
                    double cy = det.bbox.center.position.y;
                    double w = det.bbox.size_x;
                    double h = det.bbox.size_y;

                    Detection2D d;
                    d.xmin = cx - w / 2;
                    d.xmax = cx + w / 2;
                    d.ymin = cy - h / 2;
                    d.ymax = cy + h / 2;
                    if (!det.results.empty()) {
                        d.class_id = det.results[0].hypothesis.class_id;
                        d.confidence = det.results[0].hypothesis.score;
                    }
                    frame->detections.push_back(d);
                }

                {
                    std::lock_guard l(state_.cameraMutex);
                    state_.detectionFrames.push_back(frame);
                }
            }
        );
    }
}

auto RosFusionNode::publish() -> void {
}

auto RosFusionNode::run() -> void {
    while (true) {
        std::shared_ptr<const LidarFrame> cloud;
        std::shared_ptr<const DetectionFrame> bbox;

        {
            std::unique_lock camera_lock(state_.cameraMutex);
            state_.cameraCv.wait(camera_lock, [&]() { return !state_.detectionFrames.empty(); });
            bbox = std::move(state_.detectionFrames.front());
            state_.detectionFrames.pop_front();
        }

        {
            std::unique_lock lidar_lock(state_.lidarMutex);
            state_.lidarCv.wait(lidar_lock, [&]() { return !state_.lidarFrames.empty(); });

            auto dt = [&](const auto &f) {
                return std::llabs(static_cast<int64_t>(f->timestamp_ns) - static_cast<int64_t>(bbox->timestamp_ns));
            };

            auto it =
                std::min_element(state_.lidarFrames.begin(), state_.lidarFrames.end(), [&](const auto a, const auto b) {
                    return dt(a) < dt(b);
                });

            if (it == state_.lidarFrames.end()) {
                continue;
            }

            if (dt(*it) < 50'000'000) {
                continue;
            }
            cloud = *it;
            state_.lidarFrames.erase(state_.lidarFrames.begin(), it);
        }
        auto &cam = cameras_[bbox->camera_id];
        auto intrinsics = cam.intrinsics;
        auto extrinsics = cam.extrinsics;
        auto projected = projectCloud(cloud->points, intrinsics, extrinsics);
    }
}

auto RosFusionNode::start() -> void {
}
auto RosFusionNode::stop() -> void {
}

// Placeholder until real calibration.
// LiDAR (Ouster): +X forward, +Y left, +Z up
// Camera optical: +X right, +Y down, +Z forward (matches Projection.hpp)
// Assumes cameras sit at the LiDAR origin (translation = 0).
inline RigidTransform cameraExtrinsic(int camera_id) {
    RigidTransform T;
    switch (camera_id) {
    case 0: // front, looks along LiDAR +X
        T.rotation << 0, -1, 0, 0, 0, -1, 1, 0, 0;

        break;
    case 1: // left, looks along LiDAR +Y
        T.rotation << 1, 0, 0, 0, 0, -1, 0, 1, 0;
        break;
    case 2: // right, looks along LiDAR -Y
        T.rotation << -1, 0, 0, 0, 0, -1, 0, -1, 0;
        break;
    default:
        throw std::out_of_range("cameraExtrinsic: unknown camera_id");
    }
    return T;
}

inline CameraCalibration cameraIntrinsic(int camera_id) {
    constexpr int IMAGE_W = 1920;
    constexpr int IMAGE_H = 1080;
    constexpr double HFOV_DEG = 120.0;

    CameraCalibration c;
    c.width = IMAGE_W;
    c.height = IMAGE_H;
    c.fx = (IMAGE_W / 2.0) / std::tan(HFOV_DEG * M_PI / 360.0); // /360 = half-angle in rad
    c.fy = c.fx;
    c.cx = IMAGE_W / 2.0;
    c.cy = IMAGE_H / 2.0;

    switch (camera_id) {
    case 0:    // front
    case 1:    // left
    case 2:    // right
        break; // identical guesses for now; override per camera once calibrated
    default:
        throw std::out_of_range("cameraIntrinsic: unknown camera_id");
    }
    return c;
}
} // namespace mila::sensor_fusion
