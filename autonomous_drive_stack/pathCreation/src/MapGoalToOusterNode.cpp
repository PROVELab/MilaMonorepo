#include "prove/local_goal_transform.hpp"

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/header.hpp>

#include <cmath>
#include <deque>
#include <limits>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>

namespace {

double yaw(const geometry_msgs::msg::Quaternion& q) {
    const double norm = std::hypot(std::hypot(q.x, q.y), std::hypot(q.z, q.w));
    if (!std::isfinite(norm) || norm < 1e-12) throw std::invalid_argument("invalid goal quaternion");
    const double x = q.x / norm, y = q.y / norm, z = q.z / norm, w = q.w / norm;
    return std::atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z));
}

double seconds(const builtin_interfaces::msg::Time& stamp) {
    return static_cast<double>(stamp.sec) + static_cast<double>(stamp.nanosec) * 1e-9;
}

geometry_msgs::msg::Quaternion quaternion(double heading) {
    geometry_msgs::msg::Quaternion q;
    q.z = std::sin(heading / 2.0);
    q.w = std::cos(heading / 2.0);
    return q;
}

class MapGoalToOusterNode final : public rclcpp::Node {
public:
    MapGoalToOusterNode() : Node("path_creation_map_goal_to_ouster") {
        const auto pose_topic = declare_parameter<std::string>("localization_topic", "/localization/pose");
        const auto goal_topic = declare_parameter<std::string>("map_goal_topic", "/path_creation/goal");
        const auto output_topic = declare_parameter<std::string>("ouster_goal_topic", "/path_creation/goal_ouster");
        const auto grid_topic = declare_parameter<std::string>("grid_topic", "/path_creation/object_grid");
        map_frame_ = declare_parameter<std::string>("map_frame", "map");
        ouster_frame_ = declare_parameter<std::string>("ouster_frame", "Ouster");
        sensor_in_body_.x = declare_parameter<double>("lidar_x_body_m", 0.0);
        sensor_in_body_.y = declare_parameter<double>("lidar_y_body_m", 0.0);
        sensor_in_body_.yaw = declare_parameter<double>("body_to_ouster_yaw_rad", std::acos(-1.0));
        pose_history_seconds_ = declare_parameter<double>("pose_history_seconds", 5.0);
        max_pose_grid_skew_s_ = declare_parameter<double>("max_pose_grid_skew_s", 0.15);
        if (map_frame_.empty() || ouster_frame_.empty() || !std::isfinite(pose_history_seconds_) ||
            pose_history_seconds_ <= 0.0 || !std::isfinite(max_pose_grid_skew_s_) ||
            max_pose_grid_skew_s_ < 0.0) {
            throw std::invalid_argument("invalid frame or timestamp-alignment parameters");
        }

        publisher_ = create_publisher<geometry_msgs::msg::PoseStamped>(
            output_topic, rclcpp::QoS(1).reliable().transient_local());
        pose_subscription_ = create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>(
            pose_topic, rclcpp::QoS(10),
            [this](geometry_msgs::msg::PoseWithCovarianceStamped::ConstSharedPtr message) {
                onPose(*message);
            });
        goal_subscription_ = create_subscription<geometry_msgs::msg::PoseStamped>(
            goal_topic, rclcpp::QoS(1).reliable().transient_local(),
            [this](geometry_msgs::msg::PoseStamped::ConstSharedPtr message) {
                onGoal(*message);
            });
        grid_subscription_ = create_subscription<nav_msgs::msg::OccupancyGrid>(
            grid_topic, rclcpp::QoS(10),
            [this](nav_msgs::msg::OccupancyGrid::ConstSharedPtr message) { onGrid(*message); });
        RCLCPP_INFO(get_logger(),
            "Transforming %s goals to %s with localization history aligned to %s (max skew %.3f s)",
            map_frame_.c_str(), ouster_frame_.c_str(), grid_topic.c_str(), max_pose_grid_skew_s_);
    }

private:
    void onPose(const geometry_msgs::msg::PoseWithCovarianceStamped& message) {
        if (message.header.frame_id != map_frame_) return;
        try {
            const double stamp = seconds(message.header.stamp);
            if (!std::isfinite(stamp) || stamp < 0.0) throw std::invalid_argument("invalid localization timestamp");
            if (!body_history_.empty() && stamp + 1e-6 < seconds(body_history_.back().header.stamp)) {
                // Isaac Play/Stop can reset simulated time.  Never match a new
                // grid to an old run's pose history.
                body_history_.clear();
            }
            body_history_.push_back({
                {message.pose.pose.position.x, message.pose.pose.position.y, yaw(message.pose.pose.orientation)},
                message.header});
            while (!body_history_.empty() &&
                   stamp - seconds(body_history_.front().header.stamp) > pose_history_seconds_) {
                body_history_.pop_front();
            }
        } catch (const std::exception& error) {
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "Ignoring localization: %s", error.what());
        }
    }

    void onGoal(const geometry_msgs::msg::PoseStamped& message) {
        if (message.header.frame_id != map_frame_) {
            RCLCPP_WARN(get_logger(), "Ignoring goal in frame '%s'; expected '%s'",
                message.header.frame_id.c_str(), map_frame_.c_str());
            return;
        }
        try {
            goal_in_map_ = prove::planning::Pose{message.pose.position.x, message.pose.position.y,
                                                  yaw(message.pose.orientation)};
        } catch (const std::exception& error) {
            RCLCPP_WARN(get_logger(), "Ignoring goal: %s", error.what());
        }
    }

    void onGrid(const nav_msgs::msg::OccupancyGrid& grid_message) {
        if (grid_message.header.frame_id != ouster_frame_) return;
        if (!goal_in_map_ || body_history_.empty()) return;
        const double grid_stamp = seconds(grid_message.header.stamp);
        std::size_t best = 0;
        double best_skew = std::numeric_limits<double>::infinity();
        for (std::size_t i = 0; i < body_history_.size(); ++i) {
            const double skew = std::abs(seconds(body_history_[i].header.stamp) - grid_stamp);
            if (skew < best_skew) {
                best = i;
                best_skew = skew;
            }
        }
        if (best_skew > max_pose_grid_skew_s_) {
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                "No localization pose within %.3f s of grid stamp (nearest %.3f s); withholding local goal",
                max_pose_grid_skew_s_, best_skew);
            return;
        }
        try {
            const auto local_goal = prove::planning::mapGoalToSensor(
                body_history_[best].pose, *goal_in_map_, sensor_in_body_);
            geometry_msgs::msg::PoseStamped goal_message;
            // This goal and the grid are now two measurements of the same
            // vehicle-local frame snapshot.  The planner can safely compare
            // their timestamps rather than accepting delayed coordinates.
            goal_message.header = grid_message.header;
            goal_message.header.frame_id = ouster_frame_;
            goal_message.pose.position.x = local_goal.x;
            goal_message.pose.position.y = local_goal.y;
            goal_message.pose.orientation = quaternion(local_goal.yaw);
            publisher_->publish(goal_message);
        } catch (const std::exception& error) {
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "Cannot transform goal: %s", error.what());
        }
    }

    struct StampedBody {
        prove::planning::Pose pose;
        std_msgs::msg::Header header;
    };

    std::string map_frame_, ouster_frame_;
    prove::planning::Pose sensor_in_body_;
    double pose_history_seconds_ = 5.0, max_pose_grid_skew_s_ = 0.15;
    std::optional<prove::planning::Pose> goal_in_map_;
    std::deque<StampedBody> body_history_;
    rclcpp::Subscription<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr pose_subscription_;
    rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr goal_subscription_;
    rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr grid_subscription_;
    rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr publisher_;
};

}  // namespace

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    try { rclcpp::spin(std::make_shared<MapGoalToOusterNode>()); }
    catch (const std::exception& error) {
        RCLCPP_FATAL(rclcpp::get_logger("path_creation_map_goal_to_ouster"), "%s", error.what());
        rclcpp::shutdown(); return 1;
    }
    rclcpp::shutdown();
    return 0;
}
