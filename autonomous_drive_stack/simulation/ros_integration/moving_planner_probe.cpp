#include "prove/detections.hpp"

#include <Eigen/Geometry>
#include <builtin_interfaces/msg/time.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <nav_msgs/msg/path.hpp>
#include <rclcpp/rclcpp.hpp>
#include <vision_msgs/msg/detection3_d_array.hpp>
#include <visualization_msgs/msg/marker_array.hpp>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <deque>
#include <fstream>
#include <iterator>
#include <map>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>

namespace {
namespace planning = prove::planning;
using Stamp = builtin_interfaces::msg::Time;
using PoseMsg = geometry_msgs::msg::PoseStamped;
using Detections = vision_msgs::msg::Detection3DArray;
using GridMsg = nav_msgs::msg::OccupancyGrid;
using PathMsg = nav_msgs::msg::Path;
using Marker = visualization_msgs::msg::Marker;
using Footprints = visualization_msgs::msg::MarkerArray;

constexpr double kPoseWindowS = 2.0;
constexpr double kMaxPoseGapS = 0.10;
constexpr double kMaxDetectionAgeS = 0.25;

std::int64_t nanoseconds(const Stamp& stamp) {
    return std::int64_t{stamp.sec} * 1000000000LL + stamp.nanosec;
}

double secondsBetween(std::int64_t newer, std::int64_t older) {
    return static_cast<double>(newer - older) * 1e-9;
}

std::optional<std::vector<planning::Polygon>> decodeFootprints(
    const Footprints& batch, std::int64_t stamp) {
    const auto& markers = batch.markers;
    if (markers.empty() || markers.front().action != Marker::DELETEALL) {
        return std::nullopt;
    }
    std::vector<planning::Polygon> polygons;
    for (std::size_t i = 0; i < markers.size(); ++i) {
        const auto& marker = markers[i];
        if (marker.header.frame_id != "world" || nanoseconds(marker.header.stamp) != stamp) {
            return std::nullopt;
        }
        if (i == 0) continue;
        const auto& position = marker.pose.position;
        const auto& orientation = marker.pose.orientation;
        if (marker.action != Marker::ADD || marker.type != Marker::LINE_STRIP ||
            marker.points.size() < 4 || position.x != 0 || position.y != 0 || position.z != 0 ||
            orientation.x != 0 || orientation.y != 0 || orientation.z != 0 || orientation.w != 1) {
            return std::nullopt;
        }
        planning::Polygon polygon;
        for (const auto& point : marker.points) {
            if (!std::isfinite(point.x) || !std::isfinite(point.y) || !std::isfinite(point.z)) {
                return std::nullopt;
            }
            polygon.push_back({point.x, point.y});
        }
        if (polygon.front().x != polygon.back().x || polygon.front().y != polygon.back().y) {
            return std::nullopt;
        }
        polygons.push_back(std::move(polygon));
    }
    return polygons;
}

struct StageMap {
    planning::OccupancyGrid base;
    double meters_per_unit;
    double floor_z;
    Eigen::Quaterniond root_from_lidar;
    Eigen::Vector3d lidar_in_root;
    Eigen::Vector3d rear_in_root;
};

StageMap loadStageMap(const std::string& filename) {
    std::ifstream in(filename);
    std::string magic;
    planning::GridGeometry geometry;
    StageMap map;
    if (!(in >> magic) || magic != "MILA_WORLD_V1" ||
        !(in >> geometry.width >> geometry.height >> geometry.resolution
             >> geometry.origin_x >> geometry.origin_y >> map.meters_per_unit >> map.floor_z)) {
        throw std::runtime_error("Invalid world map header: " + filename);
    }

    planning::Polygon polygon(5);
    for (auto& point : polygon) {
        if (!(in >> point.x >> point.y)) {
            throw std::runtime_error("Invalid floor polygon: " + filename);
        }
    }
    Eigen::Matrix3d rotation;
    for (Eigen::Index row = 0; row < 3; ++row) {
        for (Eigen::Index col = 0; col < 3; ++col) {
            if (!(in >> rotation(row, col))) {
                throw std::runtime_error("Invalid LiDAR rotation: " + filename);
            }
        }
    }
    if (!(in >> map.lidar_in_root.x() >> map.lidar_in_root.y() >> map.lidar_in_root.z()
             >> map.rear_in_root.x() >> map.rear_in_root.y() >> map.rear_in_root.z()) ||
        !std::isfinite(map.meters_per_unit) || map.meters_per_unit <= 0.0 ||
        !std::isfinite(map.floor_z) || !map.lidar_in_root.allFinite() ||
        !map.rear_in_root.allFinite() || !rotation.allFinite() ||
        !(rotation.transpose() * rotation).isApprox(Eigen::Matrix3d::Identity(), 1e-6) ||
        std::abs(rotation.determinant() - 1.0) > 1e-6) {
        throw std::runtime_error("Invalid extrinsics or units: " + filename);
    }
    map.root_from_lidar = Eigen::Quaterniond(rotation).normalized();
    auto built = planning::buildOccupancyGrid(geometry, polygon);
    if (!built.success) {
        throw std::runtime_error("World floor grid: " + built.reason);
    }
    map.base = std::move(built.grid);
    return map;
}

struct RootPose {
    std::int64_t stamp;
    Eigen::Vector3d position;
    Eigen::Quaterniond orientation;
};

std::optional<RootPose> interpolatePose(const std::deque<RootPose>& poses, std::int64_t stamp) {
    const auto upper = std::lower_bound(poses.begin(), poses.end(), stamp,
        [](const RootPose& pose, auto time) { return pose.stamp < time; });
    if (upper == poses.end()) {
        return std::nullopt;
    }
    if (upper->stamp == stamp) {
        return *upper;
    }
    if (upper == poses.begin()) {
        return std::nullopt;
    }
    const auto& lower = *(upper - 1);
    const double span = secondsBetween(upper->stamp, lower.stamp);
    if (span > kMaxPoseGapS) {
        return std::nullopt;
    }
    const double ratio = secondsBetween(stamp, lower.stamp) / span;
    return RootPose{stamp, (1.0 - ratio) * lower.position + ratio * upper->position,
                    lower.orientation.slerp(ratio, upper->orientation).normalized()};
}

class MovingPlanner : public rclcpp::Node {
public:
    MovingPlanner()
        : Node("moving_planner_probe"),
          map_(loadStageMap(declare_parameter<std::string>("map_file", ""))),
          goal_forward_(declare_parameter<double>("goal_forward_m", 8.0)),
          goal_left_(declare_parameter<double>("goal_left_m", -2.5)) {
        if (!std::isfinite(goal_forward_) || !std::isfinite(goal_left_)) {
            throw std::runtime_error("Goal offsets must be finite");
        }
        grid_pub_ = create_publisher<GridMsg>("/planner/world_occupancy", 1);
        path_pub_ = create_publisher<PathMsg>("/planner/moving_path", 1);

        const auto qos = rclcpp::SensorDataQoS().keep_last(32);
        pose_sub_ = create_subscription<PoseMsg>(
            "/ground_truth/pose", qos, [this](PoseMsg::ConstSharedPtr msg) { onPose(*msg); });
        detections_sub_ = create_subscription<Detections>(
            "/fusion/detections", qos, [this](Detections::ConstSharedPtr msg) {
                const auto stamp = nanoseconds(msg->header.stamp);
                if (last_detection_stamp_ && stamp < *last_detection_stamp_) {
                    detections_.clear();
                    poses_.clear();
                    footprints_.clear();
                }
                last_detection_stamp_ = stamp;
                detections_.push_back(std::move(msg));
                if (detections_.size() > 32) {
                    detections_.pop_front();
                }
            });
        const auto footprint_topic = declare_parameter<std::string>("uncertainty_footprints_topic", "");
        if (!footprint_topic.empty()) {
            footprint_sub_ = create_subscription<Footprints>(
                footprint_topic, rclcpp::QoS(32).reliable(), [this](Footprints::ConstSharedPtr msg) {
                    if (msg->markers.empty()) return;
                    const auto stamp = nanoseconds(msg->markers.front().header.stamp);
                    footprints_[stamp] = std::move(msg);
                    if (footprints_.size() > 32) footprints_.erase(footprints_.begin());
                });
            RCLCPP_INFO(get_logger(), "Requiring matching world footprints on %s", footprint_topic.c_str());
        }
        timer_ = create_wall_timer(std::chrono::milliseconds(500), [this] { planNewest(); });
        RCLCPP_INFO(get_logger(), "Loaded world grid: %zu x %zu at %.2f m",
                    map_.base.width, map_.base.height, map_.base.resolution);
    }

private:
    void onPose(const PoseMsg& message) {
        if (message.header.frame_id != "world") {
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                                 "Expected /ground_truth/pose in world");
            return;
        }
        const auto& p = message.pose.position;
        const auto& q = message.pose.orientation;
        const Eigen::Vector3d position = map_.meters_per_unit * Eigen::Vector3d(p.x, p.y, p.z);
        const Eigen::Quaterniond orientation(q.w, q.x, q.y, q.z);
        const double norm = orientation.norm();
        if (!position.allFinite() || !std::isfinite(norm) || norm < 1e-9) {
            return;
        }

        const auto stamp = nanoseconds(message.header.stamp);
        if (!poses_.empty() && stamp < poses_.back().stamp) {
            poses_.clear();
            detections_.clear();
            footprints_.clear();
            last_detection_stamp_.reset();
        }
        if (!poses_.empty() && stamp == poses_.back().stamp) {
            poses_.pop_back();
        }
        poses_.push_back({stamp, position, orientation.normalized()});
        while (secondsBetween(stamp, poses_.front().stamp) > kPoseWindowS) {
            poses_.pop_front();
        }
    }

    void planNewest() {
        if (poses_.empty() || detections_.empty()) {
            return;
        }
        const auto latest_pose = poses_.back().stamp;
        const auto candidate = std::find_if(detections_.rbegin(), detections_.rend(),
            [latest_pose](const auto& msg) { return nanoseconds(msg->header.stamp) <= latest_pose; });
        if (candidate == detections_.rend()) {
            return;
        }
        const auto message = *candidate;
        const auto stamp = nanoseconds(message->header.stamp);
        Footprints::ConstSharedPtr footprint_batch;
        if (footprint_sub_) {
            const auto matched = footprints_.find(stamp);
            if (matched == footprints_.end()) {
                RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                                     "Waiting for a same-stamp fusion footprint batch");
                return;
            }
            footprint_batch = matched->second;
            footprints_.erase(footprints_.begin(), std::next(matched));
        }
        detections_.erase(detections_.begin(), candidate.base());

        const auto root = interpolatePose(poses_, stamp);
        if (!root || secondsBetween(latest_pose, stamp) > kMaxDetectionAgeS) {
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                                 "Skipping fusion batch without a recent bracketed world pose");
            return;
        }

        auto batch = planning::fromVisionDetection3DArray(*message);
        if (batch.header.frame_id != "Ouster" ||
            std::any_of(batch.detections.begin(), batch.detections.end(),
                        [](const auto& box) { return box.header.frame_id != "Ouster"; })) {
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                                 "Skipping fusion batch with an unexpected frame");
            return;
        }

        const Eigen::Quaterniond world_from_lidar = root->orientation * map_.root_from_lidar;
        const Eigen::Vector3d lidar_origin = root->position + root->orientation * map_.lidar_in_root;
        batch.header.frame_id = "world";
        for (auto& box : batch.detections) {
            const auto [x, y, z] = box.center;
            const auto [qx, qy, qz, qw] = box.orientation;
            const Eigen::Vector3d center = lidar_origin + world_from_lidar * Eigen::Vector3d(x, y, z);
            const Eigen::Quaterniond orientation = world_from_lidar * Eigen::Quaterniond(qw, qx, qy, qz);
            box.center = {center.x(), center.y(), center.z()};
            box.orientation = {orientation.x(), orientation.y(), orientation.z(), orientation.w()};
            box.header.frame_id = "world";
        }

        PathMsg path;
        path.header = message->header;
        path.header.frame_id = "world";
        const planning::DetectionTiming timing{batch.header.stamp, 0.0, 0.0, 0.0};
        auto overlay = planning::overlayDetections3D(map_.base, batch.header, batch, timing);
        if (overlay.success && footprint_batch) {
            const auto polygons = decodeFootprints(*footprint_batch, stamp);
            if (!polygons) {
                overlay.success = false;
                overlay.reason = "invalid world footprint batch";
            } else if (!polygons->empty()) {
                overlay = planning::overlayOccupiedPolygons(overlay.grid, *polygons);
            }
        }
        if (!overlay.success) {
            path_pub_->publish(path);
            RCLCPP_WARN(get_logger(), "World occupancy overlay: %s", overlay.reason.c_str());
            return;
        }

        GridMsg grid;
        grid.header = path.header;
        grid.info.width = static_cast<std::uint32_t>(overlay.grid.width);
        grid.info.height = static_cast<std::uint32_t>(overlay.grid.height);
        grid.info.resolution = static_cast<float>(overlay.grid.resolution);
        grid.info.origin.position.x = overlay.grid.origin_x;
        grid.info.origin.position.y = overlay.grid.origin_y;
        grid.info.origin.position.z = map_.floor_z;
        grid.info.origin.orientation.w = 1.0;

        const Eigen::Vector3d rear = root->position + root->orientation * map_.rear_in_root;
        const Eigen::Vector3d forward = root->orientation * Eigen::Vector3d::UnitX();
        const planning::Pose start{rear.x(), rear.y(), std::atan2(forward.y(), forward.x())};
        if (!goal_) {
            const double c = std::cos(start.yaw);
            const double s = std::sin(start.yaw);
            goal_ = planning::Pose{start.x + c * goal_forward_ - s * goal_left_,
                                   start.y + s * goal_forward_ + c * goal_left_, start.yaw};
            RCLCPP_INFO(get_logger(), "Fixed world goal: (%.3f, %.3f)", goal_->x, goal_->y);
        }
        const auto result = planning::plan(overlay.grid, start, *goal_);
        grid.data = std::move(overlay.grid.cells);
        grid_pub_->publish(grid);

        if (result.success) {
            path.poses.reserve(result.path.size());
            for (const auto& point : result.path) {
                PoseMsg pose;
                pose.header = path.header;
                pose.pose.position.x = point.pose.x;
                pose.pose.position.y = point.pose.y;
                pose.pose.position.z = map_.floor_z;
                pose.pose.orientation.z = std::sin(point.pose.yaw / 2.0);
                pose.pose.orientation.w = std::cos(point.pose.yaw / 2.0);
                path.poses.push_back(pose);
            }
            RCLCPP_INFO(get_logger(), "World start (%.3f, %.3f), %zu path poses",
                        start.x, start.y, path.poses.size());
        } else {
            RCLCPP_WARN(get_logger(), "World start (%.3f, %.3f): %s",
                        start.x, start.y, result.reason.c_str());
        }
        path_pub_->publish(path);
    }

    StageMap map_;
    double goal_forward_;
    double goal_left_;
    std::optional<planning::Pose> goal_;
    std::deque<RootPose> poses_;
    std::deque<Detections::ConstSharedPtr> detections_;
    std::map<std::int64_t, Footprints::ConstSharedPtr> footprints_;
    std::optional<std::int64_t> last_detection_stamp_;
    rclcpp::Publisher<GridMsg>::SharedPtr grid_pub_;
    rclcpp::Publisher<PathMsg>::SharedPtr path_pub_;
    rclcpp::Subscription<PoseMsg>::SharedPtr pose_sub_;
    rclcpp::Subscription<Detections>::SharedPtr detections_sub_;
    rclcpp::Subscription<Footprints>::SharedPtr footprint_sub_;
    rclcpp::TimerBase::SharedPtr timer_;
};
}  // namespace

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<MovingPlanner>());
    rclcpp::shutdown();
    return 0;
}
