#include "sensorFusion/Association.hpp"

#include <cmath>
#include <limits>

std::optional<Point3D> associateDetection(
    const Detection2D& detection, const std::vector<ProjectedPoint>& points) {
    if (!std::isfinite(detection.xmin) || !std::isfinite(detection.xmax) ||
        !std::isfinite(detection.ymin) || !std::isfinite(detection.ymax) ||
        detection.xmin >= detection.xmax || detection.ymin >= detection.ymax) {
        return std::nullopt;
    }
    const double cx = (double(detection.xmin) + detection.xmax) / 2.0;
    const double cy = (double(detection.ymin) + detection.ymax) / 2.0;
    double best = std::numeric_limits<double>::infinity();
    std::optional<Point3D> result;
    for (const auto& point : points) {
        if (point.u < detection.xmin || point.u > detection.xmax ||
            point.v < detection.ymin || point.v > detection.ymax) {
            continue;
        }
        const double distance = std::hypot(point.u - cx, point.v - cy);
        if (distance < best) {
            best = distance;
            result = point.lidar_xyz;
        }
    }
    return result;
}
