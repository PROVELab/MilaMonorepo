#include "prove/local_goal_transform.hpp"

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/header.hpp>

#include <cmath>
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
        map_frame_ = declare_parameter<std::string>("map_frame", "map");
        ouster_frame_ = declare_parameter<std::string>("ouster_frame", "Ouster");
        sensor_in_body_.x = declare_parameter<double>("lidar_x_body_m", 0.0);
        sensor_in_body_.y = declare_parameter<double>("lidar_y_body_m", 0.0);
        sensor_in_body_.yaw = declare_parameter<double>("body_to_ouster_yaw_rad", std::acos(-1.0));
        if (map_frame_.empty() || ouster_frame_.empty()) throw std::invalid_argument("frame names must not be empty");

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
        RCLCPP_INFO(get_logger(), "Transforming %s goals to %s using body-to-Ouster yaw %.3f rad",
            map_frame_.c_str(), ouster_frame_.c_str(), sensor_in_body_.yaw);
    }

private:
    void onPose(const geometry_msgs::msg::PoseWithCovarianceStamped& message) {
        if (message.header.frame_id != map_frame_) return;
        try {
            body_in_map_ = prove::planning::Pose{message.pose.pose.position.x, message.pose.pose.position.y,
                                                 yaw(message.pose.pose.orientation)};
            pose_header_ = message.header;
            publish();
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
            publish();
        } catch (const std::exception& error) {
            RCLCPP_WARN(get_logger(), "Ignoring goal: %s", error.what());
        }
    }

    void publish() {
        if (!body_in_map_ || !goal_in_map_ || !pose_header_) return;
        try {
            const auto local_goal = prove::planning::mapGoalToSensor(
                *body_in_map_, *goal_in_map_, sensor_in_body_);
            geometry_msgs::msg::PoseStamped message;
            message.header = *pose_header_;  // current vehicle-local frame snapshot
            message.header.frame_id = ouster_frame_;
            message.pose.position.x = local_goal.x;
            message.pose.position.y = local_goal.y;
            message.pose.orientation = quaternion(local_goal.yaw);
            publisher_->publish(message);
        } catch (const std::exception& error) {
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "Cannot transform goal: %s", error.what());
        }
    }

    std::string map_frame_, ouster_frame_;
    prove::planning::Pose sensor_in_body_;
    std::optional<prove::planning::Pose> body_in_map_, goal_in_map_;
    std::optional<std_msgs::msg::Header> pose_header_;
    rclcpp::Subscription<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr pose_subscription_;
    rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr goal_subscription_;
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
