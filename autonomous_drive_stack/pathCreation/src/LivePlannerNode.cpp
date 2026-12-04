#include "prove/planner.hpp"

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <nav_msgs/msg/path.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/header.hpp>
#include <std_msgs/msg/string.hpp>

#include <cmath>
#include <memory>
#include <optional>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

namespace {

double seconds(const builtin_interfaces::msg::Time& stamp) {
    return static_cast<double>(stamp.sec) + static_cast<double>(stamp.nanosec) * 1e-9;
}

double yaw(const geometry_msgs::msg::Quaternion& q) {
    const double norm = std::hypot(std::hypot(q.x, q.y), std::hypot(q.z, q.w));
    if (!std::isfinite(norm) || norm < 1e-12) throw std::invalid_argument("invalid goal quaternion");
    const double x = q.x / norm, y = q.y / norm, z = q.z / norm, w = q.w / norm;
    return std::atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z));
}

geometry_msgs::msg::Quaternion quaternion(double heading) {
    geometry_msgs::msg::Quaternion q;
    q.z = std::sin(heading / 2.0);
    q.w = std::cos(heading / 2.0);
    return q;
}

class LivePlannerNode final : public rclcpp::Node {
public:
    LivePlannerNode() : Node("path_creation_live_planner") {
        const auto grid_topic = declare_parameter<std::string>("grid_topic", "/path_creation/object_grid");
        const auto goal_topic = declare_parameter<std::string>("goal_topic", "/path_creation/goal_ouster");
        const auto path_topic = declare_parameter<std::string>("path_topic", "/path_creation/path");
        const auto status_topic = declare_parameter<std::string>("status_topic", "/path_creation/planning_status");
        frame_id_ = declare_parameter<std::string>("frame_id", "Ouster");
        max_skew_s_ = declare_parameter<double>("max_goal_grid_skew_s", 0.5);
        horizon_m_ = declare_parameter<double>("planning_horizon_m", 8.0);
        start_.x = declare_parameter<double>("rear_axle_x_ouster_m", 0.0);
        start_.y = declare_parameter<double>("rear_axle_y_ouster_m", 0.0);
        start_.yaw = declare_parameter<double>("rear_axle_yaw_ouster_rad", std::acos(-1.0));
        if (frame_id_.empty() || !std::isfinite(max_skew_s_) || max_skew_s_ < 0 ||
            !std::isfinite(horizon_m_) || horizon_m_ <= 0) {
            throw std::invalid_argument("invalid live planner parameters");
        }
        path_publisher_ = create_publisher<nav_msgs::msg::Path>(path_topic, rclcpp::QoS(1));
        status_publisher_ = create_publisher<std_msgs::msg::String>(status_topic, rclcpp::QoS(1));
        grid_subscription_ = create_subscription<nav_msgs::msg::OccupancyGrid>(
            grid_topic, rclcpp::QoS(10),
            [this](nav_msgs::msg::OccupancyGrid::ConstSharedPtr message) { onGrid(*message); });
        goal_subscription_ = create_subscription<geometry_msgs::msg::PoseStamped>(
            goal_topic, rclcpp::QoS(1).reliable().transient_local(),
            [this](geometry_msgs::msg::PoseStamped::ConstSharedPtr message) { onGoal(*message); });
        RCLCPP_INFO(get_logger(), "Live planner: %s + %s -> %s in %s", grid_topic.c_str(),
            goal_topic.c_str(), path_topic.c_str(), frame_id_.c_str());
    }

private:
    struct Goal { prove::planning::Pose pose; std_msgs::msg::Header header; };

    void onGoal(const geometry_msgs::msg::PoseStamped& message) {
        if (message.header.frame_id != frame_id_) return;
        try {
            goal_ = Goal{{message.pose.position.x, message.pose.position.y, yaw(message.pose.orientation)},
                         message.header};
        } catch (const std::exception& error) {
            publishStatus(std::string("invalid goal: ") + error.what());
        }
    }

    void onGrid(const nav_msgs::msg::OccupancyGrid& message) {
        if (message.header.frame_id != frame_id_ || message.info.width == 0 || message.info.height == 0 ||
            message.data.size() != static_cast<std::size_t>(message.info.width) * message.info.height ||
            !std::isfinite(message.info.resolution) || message.info.resolution <= 0) {
            publishStatus("invalid or wrong-frame object grid");
            return;
        }
        grid_ = message;
        plan();
    }

    void plan() {
        if (!grid_ || !goal_) return;
        if (std::abs(seconds(grid_->header.stamp) - seconds(goal_->header.stamp)) > max_skew_s_) {
            publishStatus("waiting for time-aligned grid and goal");
            return;
        }
        prove::planning::OccupancyGrid grid;
        grid.width = grid_->info.width;
        grid.height = grid_->info.height;
        grid.resolution = grid_->info.resolution;
        grid.origin_x = grid_->info.origin.position.x;
        grid.origin_y = grid_->info.origin.position.y;
        grid.cells.assign(grid_->data.begin(), grid_->data.end());
        const auto result = prove::planning::planToDestination(grid, start_, goal_->pose, horizon_m_);
        nav_msgs::msg::Path path;
        path.header = grid_->header;
        if (result.path.success) {
            path.poses.reserve(result.path.path.size());
            for (const auto& point : result.path.path) {
                geometry_msgs::msg::PoseStamped pose;
                pose.header = path.header;
                pose.pose.position.x = point.pose.x;
                pose.pose.position.y = point.pose.y;
                pose.pose.orientation = quaternion(point.pose.yaw);
                path.poses.push_back(std::move(pose));
            }
            publishStatus(result.status == prove::planning::DestinationStatus::destination_reached
                ? "destination reached" : "path ready");
        } else {
            publishStatus("no path: " + result.path.reason);
        }
        path_publisher_->publish(path);  // empty paths explicitly invalidate stale output.
    }

    void publishStatus(const std::string& text) {
        std_msgs::msg::String status;
        status.data = text;
        status_publisher_->publish(status);
    }

    std::string frame_id_;
    double max_skew_s_ = 0.5, horizon_m_ = 8.0;
    prove::planning::Pose start_;
    std::optional<nav_msgs::msg::OccupancyGrid> grid_;
    std::optional<Goal> goal_;
    rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr grid_subscription_;
    rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr goal_subscription_;
    rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr path_publisher_;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_publisher_;
};

}  // namespace

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    try { rclcpp::spin(std::make_shared<LivePlannerNode>()); }
    catch (const std::exception& error) {
        RCLCPP_FATAL(rclcpp::get_logger("path_creation_live_planner"), "%s", error.what());
        rclcpp::shutdown(); return 1;
    }
    rclcpp::shutdown();
    return 0;
}
