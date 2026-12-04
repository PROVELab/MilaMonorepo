#include "prove/detections.hpp"

#include <nav_msgs/msg/occupancy_grid.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <std_msgs/msg/header.hpp>
#include <vision_msgs/msg/detection3_d_array.hpp>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <stdexcept>
#include <string>
#include <utility>

namespace {

using prove::planning::DetectionBatch;
using prove::planning::DetectionBox3D;
using prove::planning::DetectionHeader;
using prove::planning::DetectionTime;
using prove::planning::DetectionTiming;
using prove::planning::GridBuildResult;
using prove::planning::OccupancyGrid;

bool finite(double value) {
    return std::isfinite(value);
}

bool finite(const prove::planning::Vector3& value) {
    return finite(value.x) && finite(value.y) && finite(value.z);
}

bool finite(const prove::planning::Quaternion& value) {
    return finite(value.x) && finite(value.y) && finite(value.z) && finite(value.w);
}

bool sameTime(const DetectionTime& lhs, const DetectionTime& rhs) {
    return lhs.sec == rhs.sec && lhs.nanosec == rhs.nanosec;
}

class ObjectGridNode final : public rclcpp::Node {
public:
    ObjectGridNode()
        : Node("path_creation_object_grid") {
        const auto input_topic = declare_parameter<std::string>("input_topic", "/fusion/detections");
        const auto grid_topic = declare_parameter<std::string>("grid_topic", "/path_creation/object_grid");
        const auto image_topic = declare_parameter<std::string>("image_topic", "/path_creation/object_grid_image");

        grid_.width = positiveSize("grid_width", 120);
        grid_.height = positiveSize("grid_height", 80);
        grid_.resolution = declare_parameter<double>("resolution", 0.25);
        grid_.origin_x = declare_parameter<double>("origin_x", -20.0);
        grid_.origin_y = declare_parameter<double>("origin_y", -10.0);
        minimum_dimension_ = declare_parameter<double>("minimum_object_dimension", 1.0);
        lane_dimension_ = declare_parameter<double>("lane_object_dimension", 0.25);
        if (!finite(grid_.resolution) || grid_.resolution <= 0 || !finite(grid_.origin_x) ||
            !finite(grid_.origin_y) || !finite(minimum_dimension_) || minimum_dimension_ <= 0 ||
            !finite(lane_dimension_) || lane_dimension_ <= 0) {
            throw std::invalid_argument("grid geometry and minimum_object_dimension must be finite and positive");
        }
        grid_.cells.assign(grid_.width * grid_.height, 0); // Known free, until an object overlays it.

        grid_publisher_ = create_publisher<nav_msgs::msg::OccupancyGrid>(grid_topic, 10);
        image_publisher_ = create_publisher<sensor_msgs::msg::Image>(image_topic, 10);
        subscription_ = create_subscription<vision_msgs::msg::Detection3DArray>(
            input_topic, 10,
            [this](vision_msgs::msg::Detection3DArray::ConstSharedPtr message) { onDetections(*message); });

        RCLCPP_INFO(get_logger(),
            "Object grid: %s -> %s, %zux%zu at %.2f m/cell; minimum object dimension %.2f m",
            input_topic.c_str(), grid_topic.c_str(), grid_.width, grid_.height, grid_.resolution,
            minimum_dimension_);
    }

private:
    std::size_t positiveSize(const char* parameter, std::int64_t default_value) {
        const auto value = declare_parameter<std::int64_t>(parameter, default_value);
        if (value <= 0) {
            throw std::invalid_argument(std::string(parameter) + " must be positive");
        }
        return static_cast<std::size_t>(value);
    }

    DetectionBatch normalise(const vision_msgs::msg::Detection3DArray& message, std::size_t& clamped,
                             std::size_t& discarded) const {
        const auto converted = prove::planning::fromVisionDetection3DArray(message);
        DetectionBatch output;
        output.header = converted.header;
        output.detections.reserve(converted.detections.size());

        for (auto box : converted.detections) {
            if (box.header.frame_id != output.header.frame_id ||
                !sameTime(box.header.stamp, output.header.stamp) || !finite(box.center)) {
                ++discarded;
                continue;
            }

            // Fusion emits identity orientation, but make a malformed/zero quaternion a safe
            // top-down box rather than rejecting the whole incoming object frame.
            const auto norm = std::hypot(std::hypot(box.orientation.x, box.orientation.y),
                std::hypot(box.orientation.z, box.orientation.w));
            if (!finite(box.orientation) || !finite(norm) || norm < 1e-12) {
                box.orientation = {0.0, 0.0, 0.0, 1.0};
            }

            const bool is_lane = std::any_of(box.hypotheses.begin(), box.hypotheses.end(),
                [](const auto& hypothesis) { return hypothesis.class_id == "lane_point"; });
            const double minimum_dimension = is_lane ? lane_dimension_ : minimum_dimension_;
            auto clamp = [minimum_dimension, &clamped](double& dimension) {
                if (!finite(dimension)) return false;
                if (dimension < minimum_dimension) {
                    dimension = minimum_dimension;
                    ++clamped;
                }
                return true;
            };
            if (!clamp(box.size.x) || !clamp(box.size.y) || !clamp(box.size.z)) {
                ++discarded;
                continue;
            }
            output.detections.push_back(std::move(box));
        }
        return output;
    }

    void onDetections(const vision_msgs::msg::Detection3DArray& message) {
        std::size_t clamped = 0;
        std::size_t discarded = 0;
        const auto detections = normalise(message, clamped, discarded);
        const DetectionHeader snapshot = detections.header;
        const DetectionTiming timing{snapshot.stamp, 0.0, 0.0, 0.0};
        const GridBuildResult result = prove::planning::overlayDetections3D(grid_, snapshot, detections, timing);
        if (!result.success) {
            RCLCPP_WARN(get_logger(), "Object-grid update rejected: %s", result.reason.c_str());
            return;
        }

        publishGrid(result.grid, message.header);
        const auto lane_count = std::count_if(detections.detections.begin(), detections.detections.end(),
            [](const auto& box) {
                return std::any_of(box.hypotheses.begin(), box.hypotheses.end(),
                    [](const auto& hypothesis) { return hypothesis.class_id == "lane_point"; });
            });
        RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 3000,
            "Object grid: %zu objects (%zu lane samples, %zu dimensions clamped, %zu objects discarded)",
            detections.detections.size(), lane_count, clamped, discarded);
    }

    void publishGrid(const OccupancyGrid& grid, const std_msgs::msg::Header& header) {
        nav_msgs::msg::OccupancyGrid occupancy;
        occupancy.header = header;
        occupancy.info.resolution = static_cast<float>(grid.resolution);
        occupancy.info.width = static_cast<std::uint32_t>(grid.width);
        occupancy.info.height = static_cast<std::uint32_t>(grid.height);
        occupancy.info.origin.position.x = grid.origin_x;
        occupancy.info.origin.position.y = grid.origin_y;
        occupancy.info.origin.orientation.w = 1.0;
        occupancy.data = grid.cells;
        grid_publisher_->publish(occupancy);

        sensor_msgs::msg::Image image;
        image.header = header;
        image.height = static_cast<std::uint32_t>(grid.height);
        image.width = static_cast<std::uint32_t>(grid.width);
        image.encoding = "bgr8";
        image.is_bigendian = false;
        image.step = static_cast<std::uint32_t>(grid.width * 3);
        image.data.resize(grid.width * grid.height * 3);
        for (std::size_t row = 0; row < grid.height; ++row) {
            // ROS grids are indexed from the lower-left; image rows are top-down.
            const auto source_row = grid.height - 1 - row;
            for (std::size_t column = 0; column < grid.width; ++column) {
                const auto cell = grid.cells[source_row * grid.width + column];
                const auto offset = (row * grid.width + column) * 3;
                if (cell >= 50) {
                    image.data[offset + 0] = 255; // Blue in BGR.
                    image.data[offset + 1] = 0;
                    image.data[offset + 2] = 0;
                } else {
                    image.data[offset + 0] = 96;  // Gray free-space background.
                    image.data[offset + 1] = 96;
                    image.data[offset + 2] = 96;
                }
            }
        }
        image_publisher_->publish(image);
    }

    OccupancyGrid grid_;
    double minimum_dimension_ = 1.0;
    double lane_dimension_ = 0.25;
    rclcpp::Subscription<vision_msgs::msg::Detection3DArray>::SharedPtr subscription_;
    rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr grid_publisher_;
    rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr image_publisher_;
};

} // namespace

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    try {
        rclcpp::spin(std::make_shared<ObjectGridNode>());
    } catch (const std::exception& error) {
        RCLCPP_FATAL(rclcpp::get_logger("path_creation_object_grid"), "%s", error.what());
        rclcpp::shutdown();
        return 1;
    }
    rclcpp::shutdown();
    return 0;
}
