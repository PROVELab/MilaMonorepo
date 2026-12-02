#pragma once
#include <rclcpp/create_publisher.hpp>
#include <rclcpp/node.hpp>
#include <rclcpp/node_options.hpp>
#include <rclcpp/publisher.hpp>
#include <rclcpp/qos.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
namespace mila::lidar {
    class LidarNode : rclcpp::Node {
        public:
            LidarNode(const std::string topic, const rclcpp::NodeOptions &options = rclcpp::NodeOptions()) : 
                rclcpp::Node("lidar_node", options), 
                p_(create_publisher<sensor_msgs::msg::PointCloud2>(topic, rclcpp::SensorDataQoS())){
            }

            auto publish(sensor_msgs::msg::PointCloud2 msg) -> void  {
                p_->publish(std::move(msg));
            }
        private:
            rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr p_;
    };
};
