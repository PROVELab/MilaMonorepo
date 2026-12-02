#include "sensorFusion/Association.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

namespace {
bool validPoint(const ProjectedPoint& p) {
    return std::isfinite(p.u) && std::isfinite(p.v) &&
        std::isfinite(p.camera_depth) && p.camera_depth > 0 &&
        std::isfinite(p.lidar_xyz.x) && std::isfinite(p.lidar_xyz.y) &&
        std::isfinite(p.lidar_xyz.z);
}

bool inBox(const ProjectedPoint& p, const Detection2D& box) {
    return p.u >= box.xmin && p.u <= box.xmax &&
        p.v >= box.ymin && p.v <= box.ymax;
}
} // namespace

std::optional<AssociatedDetection> associateDetection(
    const Detection2D& detection, const std::vector<ProjectedPoint>& points,
    const AssociationOptions& options) {
    if (!std::isfinite(options.depth_tolerance) || options.depth_tolerance < 0 ||
        options.min_dimension_points < 3) {
        throw std::invalid_argument("association requires finite nonnegative depth tolerance and at least 3 dimension points");
    }
    if (!std::isfinite(detection.xmin) || !std::isfinite(detection.xmax) ||
        !std::isfinite(detection.ymin) || !std::isfinite(detection.ymax) ||
        detection.xmin >= detection.xmax || detection.ymin >= detection.ymax) {
        return std::nullopt;
    }
    const double cx = (double(detection.xmin) + detection.xmax) / 2.0;
    const double cy = (double(detection.ymin) + detection.ymax) / 2.0;
    double best = std::numeric_limits<double>::infinity();
    const ProjectedPoint* seed = nullptr;
    for (const auto& point : points) {
        if (!validPoint(point) || !inBox(point, detection)) continue;
        const double distance = std::hypot(point.u - cx, point.v - cy);
        if (distance < best) {
            best = distance;
            seed = &point;
        }
    }
    if (!seed) return std::nullopt;

    AssociatedDetection result{seed->lidar_xyz, std::nullopt, 0};
    Point3D low = seed->lidar_xyz, high = seed->lidar_xyz;
    for (const auto& point : points) {
        if (!validPoint(point) || !inBox(point, detection) ||
            std::abs(double(point.camera_depth) - seed->camera_depth) > options.depth_tolerance) {
            continue;
        }
        ++result.support_points;
        low.x = std::min(low.x, point.lidar_xyz.x);
        low.y = std::min(low.y, point.lidar_xyz.y);
        low.z = std::min(low.z, point.lidar_xyz.z);
        high.x = std::max(high.x, point.lidar_xyz.x);
        high.y = std::max(high.y, point.lidar_xyz.y);
        high.z = std::max(high.z, point.lidar_xyz.z);
    }
    if (result.support_points >= options.min_dimension_points) {
        const Eigen::Vector3d minimum(low.x, low.y, low.z);
        const Eigen::Vector3d maximum(high.x, high.y, high.z);
        const Eigen::Vector3d center = (minimum + maximum) / 2;
        const Eigen::Vector3d size = maximum - minimum;
        if ((size.array() <= std::numeric_limits<float>::max()).all()) {
            result.position = {float(center.x()), float(center.y()), float(center.z())};
            result.bounds = ObjectBounds{result.position,
                {float(size.x()), float(size.y()), float(size.z())}};
        }
    }
    return result;
}
