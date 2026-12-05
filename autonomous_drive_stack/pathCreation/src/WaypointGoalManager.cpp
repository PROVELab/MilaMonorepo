#include "prove/waypoint_goal.hpp"

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/string.hpp>

#include <cmath>
#include <memory>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

namespace {

geometry_msgs::msg::Quaternion yawQuaternion(double yaw) {
    geometry_msgs::msg::Quaternion q;
    q.z = std::sin(yaw / 2.0);
    q.w = std::cos(yaw / 2.0);
    return q;
}

class WaypointGoalManager final : public rclcpp::Node {
public:
    WaypointGoalManager() : Node("path_creation_waypoint_goal_manager") {
        const auto pose_topic = declare_parameter<std::string>(
            "localization_topic", "/localization/pose");
        const auto goal_topic = declare_parameter<std::string>("goal_topic", "/path_creation/goal");
        const auto status_topic = declare_parameter<std::string>(
            "status_topic", "/path_creation/waypoint_status");
        frame_id_ = declare_parameter<std::string>("frame_id", "map");
        const auto arrival_radius = declare_parameter<double>("arrival_radius_m", 3.0);
        const auto values = declare_parameter<std::vector<double>>("waypoints", std::vector<double>{});
        if (frame_id_.empty()) throw std::invalid_argument("frame_id must not be empty");
        if (values.size() % 3 != 0) {
            throw std::invalid_argument("waypoints must be a flat [x, y, yaw, ...] array");
        }

        std::vector<prove::planning::Pose> waypoints;
        waypoints.reserve(values.size() / 3);
        for (std::size_t i = 0; i < values.size(); i += 3) {
            waypoints.push_back({values[i], values[i + 1], values[i + 2]});
        }
        goals_ = std::make_unique<prove::planning::WaypointGoalState>(
            std::move(waypoints), arrival_radius);

        // Transient-local makes a just-started planner receive the active
        // waypoint immediately, without waiting for another localization tick.
        goal_publisher_ = create_publisher<geometry_msgs::msg::PoseStamped>(
            goal_topic, rclcpp::QoS(1).reliable().transient_local());
        status_publisher_ = create_publisher<std_msgs::msg::String>(
            status_topic, rclcpp::QoS(1).reliable().transient_local());
        complete_publisher_ = create_publisher<std_msgs::msg::Bool>(
            status_topic + "/complete", rclcpp::QoS(1).reliable().transient_local());
        pose_subscription_ = create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>(
            pose_topic, rclcpp::QoS(10),
            [this](geometry_msgs::msg::PoseWithCovarianceStamped::ConstSharedPtr message) {
                onPose(*message);
            });

        RCLCPP_INFO(get_logger(),
            "Waypoint manager: %zu map-frame waypoints; advancing within %.2f m; %s -> %s",
            goals_->size(), arrival_radius, pose_topic.c_str(), goal_topic.c_str());
        publishStatus("waiting for localized pose");
    }

private:
    void onPose(const geometry_msgs::msg::PoseWithCovarianceStamped& pose) {
        if (pose.header.frame_id != frame_id_) {
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
                "Ignoring localization in frame '%s'; expected '%s'",
                pose.header.frame_id.c_str(), frame_id_.c_str());
            return;
        }
        const auto& position = pose.pose.pose.position;
        if (!std::isfinite(position.x) || !std::isfinite(position.y)) {
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
                "Ignoring non-finite localized position");
            return;
        }
        const bool advanced = goals_->update(position.x, position.y);
        if (advanced || !published_) publishActiveGoal(pose.header);
    }

    void publishActiveGoal(const std_msgs::msg::Header& source_header) {
        published_ = true;
        if (const auto* waypoint = goals_->active()) {
            geometry_msgs::msg::PoseStamped goal;
            goal.header = source_header;
            goal.header.frame_id = frame_id_;
            goal.pose.position.x = waypoint->x;
            goal.pose.position.y = waypoint->y;
            goal.pose.orientation = yawQuaternion(waypoint->yaw);
            goal_publisher_->publish(goal);

            std::ostringstream status;
            status << "active waypoint " << (goals_->next_index() + 1) << '/' << goals_->size()
                   << " at (" << waypoint->x << ", " << waypoint->y << ')';
            publishStatus(status.str());
            publishComplete(false);
        } else {
            publishStatus("waypoint sequence complete");
            publishComplete(true);
            RCLCPP_INFO(get_logger(), "Waypoint sequence complete");
        }
    }

    void publishStatus(const std::string& text) {
        std_msgs::msg::String status;
        status.data = text;
        status_publisher_->publish(status);
    }

    void publishComplete(bool complete) {
        std_msgs::msg::Bool message;
        message.data = complete;
        complete_publisher_->publish(message);
    }

    std::string frame_id_;
    bool published_ = false;
    std::unique_ptr<prove::planning::WaypointGoalState> goals_;
    rclcpp::Subscription<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr pose_subscription_;
    rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr goal_publisher_;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_publisher_;
    rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr complete_publisher_;
};

}  // namespace

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    try {
        rclcpp::spin(std::make_shared<WaypointGoalManager>());
    } catch (const std::exception& error) {
        RCLCPP_FATAL(rclcpp::get_logger("path_creation_waypoint_goal_manager"), "%s", error.what());
        rclcpp::shutdown();
        return 1;
    }
    rclcpp::shutdown();
    return 0;
}
